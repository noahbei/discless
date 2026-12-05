/*
 * iebus_message_frame.c - IEBus frame state machine
 *
 * Bit-level frame logic, called once per bus symbol from the PHY's ISR.
 * The interface, ownership and locking contract are in iebus_message_frame.h.
 *
 * ISR constraints:
 *   - Constant work per call: no loops, malloc, blocking, logging or floats.
 *   - No mutable file-scope state; everything lives in frame_sm_t.
 *   - Runs from IRAM with its constants in DRAM (see ../linker.lf).
 *
 * State transitions:
 *   IDLE        --START-------------------------> FIELD_BITS (BROADCAST)
 *   IDLE        --BUS_IDLE, TX pending----------> IDLE, action SEND_START
 *   FIELD_BITS  --last bit, field has parity----> PARITY_BIT
 *   FIELD_BITS  --last bit, no parity-----------> next field
 *   PARITY_BIT  --ok, field has ACK slot--------> ACK_BIT
 *   PARITY_BIT  --ok, no ACK slot---------------> next field
 *   ACK_BIT     --ACK---------------------------> next field / next data byte
 *   any         --last field done---------------> IDLE, RX_DONE / TX_DONE (OK)
 *   any         --error-------------------------> IDLE, RX_DONE / TX_DONE (error status)
 *   TRANSMITTER --lost arbitration--------------> RECEIVER (state unchanged), TX_DONE
 *
 * Every frame that ends during on_symbol() goes through frame_sm_finish_rx() or
 * frame_sm_finish_tx(), so each frame produces exactly one event.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "iebus_message_frame.h"

typedef struct {
    uint8_t bit_count;  // data bits, sent msb first
    bool has_parity;    // a parity bit follows the data bits
    bool has_ack;       // an ack slot follows the parity bit
    bool is_arbitrated; // reading 0 after sending 1 here means another master won
} frame_sm_field_desc_t;

/* Indexed by frame_sm_field_t. The designated initializers keep each row tied
 * to its enumerator, even if the enum is ever reordered. */
static const frame_sm_field_desc_t frame_sm_field_table[FRAME_SM_FIELD_COUNT] = {
    [FRAME_SM_FIELD_BROADCAST]      = { .bit_count = 1u,  .has_parity = false, .has_ack = false, .is_arbitrated = true  },
    [FRAME_SM_FIELD_MASTER_ADDRESS] = { .bit_count = 12u, .has_parity = true,  .has_ack = false, .is_arbitrated = true  },
    [FRAME_SM_FIELD_SLAVE_ADDRESS]  = { .bit_count = 12u, .has_parity = true,  .has_ack = true,  .is_arbitrated = false },
    [FRAME_SM_FIELD_CONTROL]        = { .bit_count = 4u,  .has_parity = true,  .has_ack = true,  .is_arbitrated = false },
    [FRAME_SM_FIELD_LENGTH]         = { .bit_count = 8u,  .has_parity = true,  .has_ack = true,  .is_arbitrated = false },
    [FRAME_SM_FIELD_DATA]           = { .bit_count = 8u,  .has_parity = true,  .has_ack = true,  .is_arbitrated = false },
};

/* Outcome of comparing a read-back bit with the bit we drove. */
typedef enum {
    FRAME_SM_READBACK_MATCH = 0,        // still transmitting
    FRAME_SM_READBACK_LOST_ARBITRATION, // now a receiver
    FRAME_SM_READBACK_FRAME_ENDED,      // bus error
} frame_sm_readback_t;

/* ---------------------------------------------------------------------------
 * Internal helpers. All run in ISR context (reached from frame_sm_on_symbol())
 * unless stated otherwise, under the caller's lock, so they need no
 * synchronization of their own.
 * ------------------------------------------------------------------------- */

/* Context: any (pure). Resets an output to "listen, no event". */
static void frame_sm_clear_output(frame_sm_output_t *out)
{
    *out = (frame_sm_output_t){
        .action = FRAME_SM_ACTION_LISTEN,
        .event = FRAME_SM_EVENT_NONE,
        .rx = NULL,
        .tx = {
            .status = FRAME_SM_TX_OK,
            .failed_field = FRAME_SM_FIELD_BROADCAST,
        },
    };
}

/* Context: task (called from frame_sm_submit_tx()). Range-checks a request. */
static bool frame_sm_request_is_valid(const frame_sm_tx_request_t *request)
{
    if ((request->slave_address & FRAME_SM_ADDRESS_MASK) != request->slave_address) {
        return false;
    }
    if ((request->control & FRAME_SM_CONTROL_MASK) != request->control) {
        return false;
    }
    if (request->data_length > FRAME_SM_MAX_DATA_BYTES) {
        return false;
    }
    if (request->data_length == 0u && FRAME_SM_LENGTH_ZERO_BYTE_COUNT != 0u) {
        return false;
    }
    return true;
}

/* Context: ISR. Value of `field` that we put on the wire as transmitter. */
static uint16_t frame_sm_tx_value_for_field(const frame_sm_t *ctx, frame_sm_field_t field)
{
    switch (field) {
        case FRAME_SM_FIELD_BROADCAST:
            return (uint16_t)(ctx->tx.broadcast ? FRAME_SM_BROADCAST_BIT_VALUE : (FRAME_SM_BROADCAST_BIT_VALUE ^ 1u));
        case FRAME_SM_FIELD_MASTER_ADDRESS:
            return ctx->config.own_address;
        case FRAME_SM_FIELD_SLAVE_ADDRESS:
            return ctx->tx.slave_address;
        case FRAME_SM_FIELD_CONTROL:
            return ctx->tx.control;
        case FRAME_SM_FIELD_LENGTH:
            return ctx->tx.data_length;
        case FRAME_SM_FIELD_DATA:
            return ctx->tx.data[ctx->rx.data_length];
        case FRAME_SM_FIELD_COUNT:
            break;
    }
    return 0u;
}

/* Context: ISR. Load the walker for the first data bit of `field`. */
static void frame_sm_enter_field(frame_sm_t *ctx, frame_sm_field_t field)
{
    ctx->field = field;
    ctx->field_bits_remaining = frame_sm_field_table[field].bit_count;
    ctx->field_value = 0u;
    ctx->field_ones_odd = false;
    ctx->state = FRAME_SM_STATE_FIELD_BITS;

    if (ctx->role == FRAME_SM_ROLE_TRANSMITTER) {
        ctx->tx_field_value = frame_sm_tx_value_for_field(ctx, field);
    }
}

/* Context: ISR. A START symbol opened a new frame. */
static void frame_sm_begin_frame(frame_sm_t *ctx, frame_sm_role_t role)
{
    ctx->rx.status = FRAME_SM_RX_OK;
    ctx->rx.failed_field = FRAME_SM_FIELD_BROADCAST;
    ctx->rx.broadcast = false;
    ctx->rx.addressed_to_us = false;
    ctx->rx.we_acked = false;
    ctx->rx.master_address = 0u;
    ctx->rx.slave_address = 0u;
    ctx->rx.control = 0u;
    ctx->rx.length_field = 0u;
    ctx->rx.data_length = 0u;

    ctx->data_bytes_expected = 0u;
    ctx->ack_planned = false;
    ctx->role = role;

    frame_sm_enter_field(ctx, FRAME_SM_FIELD_BROADCAST);
}

/* Context: ISR or task (from frame_sm_reset()). The ONLY exit from a received
 * frame: publish it and return to IDLE. */
static void frame_sm_finish_rx(frame_sm_t *ctx, frame_sm_rx_status_t status, frame_sm_output_t *out)
{
    ctx->rx.status = status;
    ctx->rx.failed_field = ctx->field;

    out->event = FRAME_SM_EVENT_RX_DONE;
    out->rx = &ctx->rx;
    ctx->state = FRAME_SM_STATE_IDLE;
    ctx->role = FRAME_SM_ROLE_RECEIVER;
    ctx->ack_planned = false;
}

/* Context: ISR or task (from frame_sm_reset()). The ONLY exit from our own
 * transmission: report it, free the TX slot, return to IDLE. */
static void frame_sm_finish_tx(frame_sm_t *ctx, frame_sm_tx_status_t status, frame_sm_output_t *out)
{
    out->event = FRAME_SM_EVENT_TX_DONE;
    out->tx.status = status;
    out->tx.failed_field = (ctx->role == FRAME_SM_ROLE_TRANSMITTER) ? ctx->field
                                                                    : FRAME_SM_FIELD_BROADCAST;

    ctx->tx_pending = false;
    ctx->state = FRAME_SM_STATE_IDLE;
    ctx->role = FRAME_SM_ROLE_RECEIVER;
    ctx->ack_planned = false;
}

/* Context: ISR. End the current frame with whichever report fits our role.
 * Takes both statuses so each call site states plainly what a receiver and a
 * transmitter would report for the same failure. */
static void frame_sm_end_frame(frame_sm_t *ctx, frame_sm_rx_status_t rx_status,
                               frame_sm_tx_status_t tx_status, frame_sm_output_t *out)
{
    if (ctx->role == FRAME_SM_ROLE_TRANSMITTER) {
        frame_sm_finish_tx(ctx, tx_status, out);
    } else {
        frame_sm_finish_rx(ctx, rx_status, out);
    }
}

/* Context: ISR. Another master won arbitration. The frame keeps going, with us
 * as a receiver. */
static void frame_sm_lose_arbitration(frame_sm_t *ctx, frame_sm_output_t *out)
{
    out->event = FRAME_SM_EVENT_TX_DONE;
    out->tx.status = FRAME_SM_TX_ARBITRATION_LOST;
    out->tx.failed_field = ctx->field;

    ctx->tx_pending = false;
    ctx->role = FRAME_SM_ROLE_RECEIVER;
}

/* Context: ISR. Compare the read-back with what we drove (FIELD_BITS or
 * PARITY_BIT, transmitter only). */
static frame_sm_readback_t frame_sm_check_readback(frame_sm_t *ctx, uint8_t bit_read, frame_sm_output_t *out)
{
    const uint8_t bit_sent = (ctx->last_action == FRAME_SM_ACTION_SEND_BIT_1) ? 1u : 0u;

    // practically, matching can mean no one else is talking on the bus or
    // the same bit is sent by > 1 devices. arbitration loss is still possible later
    if (bit_read == bit_sent) {
        return FRAME_SM_READBACK_MATCH;
    }

    // bit sent == 1, bit read == 0 -> lost arbitration (if field is arbitrated)
    if (bit_sent == 1u && ctx->state == FRAME_SM_STATE_FIELD_BITS &&
        frame_sm_field_table[ctx->field].is_arbitrated) {
        frame_sm_lose_arbitration(ctx, out);
        return FRAME_SM_READBACK_LOST_ARBITRATION;
    }

    // bit sent = 0, bit read == 1 -> error
    frame_sm_finish_tx(ctx, FRAME_SM_TX_BUS_ERROR, out);
    return FRAME_SM_READBACK_FRAME_ENDED;
}

/* Context: ISR. Parity bit that makes the bits read so far match
 * FRAME_SM_PARITY_IS_EVEN. When transmitting it is also the parity bit we send:
 * every data bit has passed read-back by then, so the bits read ARE the bits sent. */
static uint8_t frame_sm_expected_parity_bit(const frame_sm_t *ctx)
{
    // even parity -> return 1 if field_ones_odd because the 1 evens the count
    const bool parity_is_one = FRAME_SM_PARITY_IS_EVEN ? ctx->field_ones_odd : !ctx->field_ones_odd;
    return parity_is_one ? 1u : 0u;
}

/* Context: ISR. Apply the meaning of a completed, parity-checked field to the
 * RX result. Returns false if the value is unacceptable. */
static bool frame_sm_store_field(frame_sm_t *ctx)
{
    switch (ctx->field) {
        case FRAME_SM_FIELD_BROADCAST:
            ctx->rx.broadcast = (ctx->field_value == FRAME_SM_BROADCAST_BIT_VALUE);
            return true;

        case FRAME_SM_FIELD_MASTER_ADDRESS:
            ctx->rx.master_address = ctx->field_value;
            return true;

        case FRAME_SM_FIELD_SLAVE_ADDRESS:
            ctx->rx.slave_address = ctx->field_value;
            ctx->rx.addressed_to_us = !ctx->rx.broadcast &&
                                      (ctx->field_value == ctx->config.own_address);
            return true;

        case FRAME_SM_FIELD_CONTROL:
            ctx->rx.control = (uint8_t)ctx->field_value;
            return true;

        case FRAME_SM_FIELD_LENGTH: {
            ctx->rx.length_field = (uint8_t)ctx->field_value;
            const uint16_t count = (ctx->field_value == 0u) ? (uint16_t)FRAME_SM_LENGTH_ZERO_BYTE_COUNT
                                                            : ctx->field_value;
            if (count > FRAME_SM_MAX_DATA_BYTES) {
                return false;
            }
            ctx->data_bytes_expected = count;
            return true;
        }

        case FRAME_SM_FIELD_DATA:
            ctx->rx.data[ctx->rx.data_length] = (uint8_t)ctx->field_value;
            ctx->rx.data_length++;
            return true;

        case FRAME_SM_FIELD_COUNT:
            break;
    }
    return false;
}

/* Context: ISR. Does the current field have an ACK slot on the wire? */
static bool frame_sm_field_has_ack_slot(const frame_sm_t *ctx)
{
    return frame_sm_field_table[ctx->field].has_ack &&
           (!ctx->rx.broadcast || FRAME_SM_BROADCAST_HAS_ACK_SLOTS);
}

/* Context: ISR. Should WE drive ACK in the coming slot? Called on the parity
 * bit, so the answer is ready before the ACK slot's leading edge. */
static bool frame_sm_decide_ack(const frame_sm_t *ctx)
{
    return ctx->role == FRAME_SM_ROLE_RECEIVER &&
           !ctx->config.listen_only &&
           !ctx->rx.broadcast &&
           ctx->rx.addressed_to_us;
}

/* Context: ISR. The current field is fully done (bits, parity, ACK). Move to
 * the next field, the next data byte, or the end of the frame. */
static void frame_sm_advance_to_next_field(frame_sm_t *ctx, frame_sm_output_t *out)
{
    if (ctx->field == FRAME_SM_FIELD_DATA) {
        if (ctx->rx.data_length < ctx->data_bytes_expected) {
            frame_sm_enter_field(ctx, FRAME_SM_FIELD_DATA);
        } else {
            frame_sm_end_frame(ctx, FRAME_SM_RX_OK, FRAME_SM_TX_OK, out);
        }
        return;
    }

    // handles fields that come before data in wire order
    const frame_sm_field_t next = (frame_sm_field_t)(ctx->field + 1);
    if (next == FRAME_SM_FIELD_DATA && ctx->data_bytes_expected == 0u) {
        frame_sm_end_frame(ctx, FRAME_SM_RX_OK, FRAME_SM_TX_OK, out);
    } else {
        frame_sm_enter_field(ctx, next);
    }
}

/* Context: ISR. A data bit of the current field (state FIELD_BITS). */
static void frame_sm_handle_field_bit(frame_sm_t *ctx, uint8_t bit, frame_sm_output_t *out)
{
    // a bus error ends the frame, so stop here. losing arbitration does not
    // end our receiving frame. this bit belongs to the winner's frame so we keep it
    if (ctx->role == FRAME_SM_ROLE_TRANSMITTER &&
        frame_sm_check_readback(ctx, bit, out) == FRAME_SM_READBACK_FRAME_ENDED) {
        return;
    }

    // field_value holds the bits of the current field read so far. fields are sent
    // msb first, so shift what we have left and add the new bit on the right
    ctx->field_value = (uint16_t)((ctx->field_value << 1) | bit);
    if (bit != 0u) {
        ctx->field_ones_odd = !ctx->field_ones_odd;
    }

    ctx->field_bits_remaining--;
    if (ctx->field_bits_remaining > 0u) {
        return;
    }

    if (frame_sm_field_table[ctx->field].has_parity) {
        ctx->state = FRAME_SM_STATE_PARITY_BIT;
    } else {
        (void)frame_sm_store_field(ctx);
        frame_sm_advance_to_next_field(ctx, out);
    }
}

/* Context: ISR. The parity bit of the current field (state PARITY_BIT). This
 * is where the ACK decision for the next bit is made. */
static void frame_sm_handle_parity_bit(frame_sm_t *ctx, uint8_t bit, frame_sm_output_t *out)
{
    // parity is never arbitrated, so any mismatch here ends the frame
    if (ctx->role == FRAME_SM_ROLE_TRANSMITTER &&
        frame_sm_check_readback(ctx, bit, out) == FRAME_SM_READBACK_FRAME_ENDED) {
        return;
    }

    if (bit != frame_sm_expected_parity_bit(ctx)) {
        frame_sm_end_frame(ctx, FRAME_SM_RX_PARITY_ERROR, FRAME_SM_TX_BUS_ERROR, out);
        return;
    }

    if (!frame_sm_store_field(ctx)) {
        frame_sm_end_frame(ctx, FRAME_SM_RX_LENGTH_INVALID, FRAME_SM_TX_BUS_ERROR, out);
        return;
    }

    if (frame_sm_field_has_ack_slot(ctx)) {
        ctx->ack_planned = frame_sm_decide_ack(ctx);
        ctx->state = FRAME_SM_STATE_ACK_BIT;
    } else {
        frame_sm_advance_to_next_field(ctx, out);
    }
}

/* Context: ISR. The ACK slot of the current field (state ACK_BIT). */
static void frame_sm_handle_ack_bit(frame_sm_t *ctx, uint8_t bit, frame_sm_output_t *out)
{
    // the first ack in the frame happens after the slave address,
    // after this, rx.we_acked stays true only if we ack every slot
    if (ctx->field == FRAME_SM_FIELD_SLAVE_ADDRESS) {
        ctx->rx.we_acked = ctx->ack_planned;
    } else {
        ctx->rx.we_acked = ctx->rx.we_acked && ctx->ack_planned;
    }

    if (!ctx->rx.broadcast && bit != FRAME_SM_ACK_BIT_VALUE) {
        frame_sm_end_frame(ctx, FRAME_SM_RX_NAKED, FRAME_SM_TX_NAKED, out);
        return;
    }

    ctx->ack_planned = false;
    frame_sm_advance_to_next_field(ctx, out);
}

/* Context: ISR. START symbol: ends any frame in progress, then begins the new one. */
static void frame_sm_handle_start(frame_sm_t *ctx, frame_sm_output_t *out)
{
    if (ctx->state != FRAME_SM_STATE_IDLE) {
        frame_sm_end_frame(ctx, FRAME_SM_RX_TRUNCATED, FRAME_SM_TX_BUS_ERROR, out);
    }

    const frame_sm_role_t role = (ctx->last_action == FRAME_SM_ACTION_SEND_START)
                                    ? FRAME_SM_ROLE_TRANSMITTER
                                    : FRAME_SM_ROLE_RECEIVER;

    frame_sm_begin_frame(ctx, role);
}

/* Context: ISR. BUS_IDLE symbol: a frame in progress was truncated; or the
 * bus is free and a pending TX may start. */
static void frame_sm_handle_bus_idle(frame_sm_t *ctx, frame_sm_output_t *out)
{
    if (ctx->state != FRAME_SM_STATE_IDLE) {
        frame_sm_end_frame(ctx, FRAME_SM_RX_TRUNCATED, FRAME_SM_TX_BUS_ERROR, out);
    }

    if (ctx->tx_pending) {
        out->action = FRAME_SM_ACTION_SEND_START;
    }
}

/* Context: ISR. INVALID symbol: the PHY saw a pulse it could not classify. */
static void frame_sm_handle_invalid(frame_sm_t *ctx, frame_sm_output_t *out)
{
    if (ctx->state != FRAME_SM_STATE_IDLE) {
        frame_sm_end_frame(ctx, FRAME_SM_RX_INVALID_SYMBOL, FRAME_SM_TX_BUS_ERROR, out);
    }
}

/* Context: ISR. Single place that turns (state, role, field position) into
 * the PHY action for the NEXT bit. Called after the state has advanced. */
static frame_sm_action_t frame_sm_choose_next_action(const frame_sm_t *ctx)
{
    if (ctx->state == FRAME_SM_STATE_IDLE) {
        return FRAME_SM_ACTION_LISTEN;
    }

    if (ctx->role == FRAME_SM_ROLE_RECEIVER) {
        return (ctx->state == FRAME_SM_STATE_ACK_BIT && ctx->ack_planned) ? FRAME_SM_ACTION_ASSERT_ACK
                                                                         : FRAME_SM_ACTION_LISTEN;
    }

    // handle transmitter
    switch (ctx->state) {
        case FRAME_SM_STATE_FIELD_BITS: {
            // tx_field_value holds the value of the current field we intend to send.
            // we send data in msb so we isolate that bit to send each time
            const uint16_t bit = (uint16_t)(ctx->tx_field_value >> (ctx->field_bits_remaining - 1u)) & 1u;
            return (bit != 0u) ? FRAME_SM_ACTION_SEND_BIT_1 : FRAME_SM_ACTION_SEND_BIT_0;
        }
        case FRAME_SM_STATE_PARITY_BIT:
            return (frame_sm_expected_parity_bit(ctx) != 0u) ? FRAME_SM_ACTION_SEND_BIT_1
                                                             : FRAME_SM_ACTION_SEND_BIT_0;
        case FRAME_SM_STATE_ACK_BIT:
            // send bit 1 so slave can pull to bit 0
            return FRAME_SM_ACTION_SEND_BIT_1;
        case FRAME_SM_STATE_IDLE:
            break;
    }
    return FRAME_SM_ACTION_LISTEN;
}

/* ---------------------------------------------------------------------------
 * Public API
 * ------------------------------------------------------------------------- */

bool frame_sm_init(frame_sm_t *ctx, const frame_sm_config_t *config)
{
    memset(ctx, 0, sizeof *ctx);
    ctx->state = FRAME_SM_STATE_IDLE;
    ctx->role = FRAME_SM_ROLE_RECEIVER;
    ctx->last_action = FRAME_SM_ACTION_LISTEN;
    ctx->tx_pending = false;

    if (config->own_address > FRAME_SM_ADDRESS_MASK) {
        ctx->config.own_address = 0u;
        ctx->config.listen_only = true;
        return false;
    }

    ctx->config = *config;

    return true;
}

void frame_sm_reset(frame_sm_t *ctx, frame_sm_output_t *out)
{
    frame_sm_clear_output(out);

    if (ctx->tx_pending) {
        frame_sm_finish_tx(ctx, FRAME_SM_TX_CANCELLED, out);
    }

    ctx->state = FRAME_SM_STATE_IDLE;
    ctx->role = FRAME_SM_ROLE_RECEIVER;
    ctx->ack_planned = false;
    ctx->last_action = FRAME_SM_ACTION_LISTEN;
}

frame_sm_submit_result_t frame_sm_submit_tx(frame_sm_t *ctx, const frame_sm_tx_request_t *request)
{
    if (ctx->config.listen_only) {
        return FRAME_SM_SUBMIT_LISTEN_ONLY;
    }

    // if tx_pending, return BUSY. we only have one slot, the link layer owns the queue.
    if (ctx->tx_pending) {
        return FRAME_SM_SUBMIT_BUSY;
    }

    if (!frame_sm_request_is_valid(request)) {
        return FRAME_SM_SUBMIT_INVALID;
    }

    // struct copy, at most around 40 bytes
    ctx->tx = *request;

    // the frame starts at the next bus_idle so it doesn't interfere with receiving frames
    ctx->tx_pending = true;

    return FRAME_SM_SUBMIT_ACCEPTED;
}

void frame_sm_on_symbol(frame_sm_t *ctx, frame_sm_symbol_t symbol, frame_sm_output_t *out)
{
    frame_sm_clear_output(out);

    if (ctx->last_action == FRAME_SM_ACTION_SEND_START && symbol != FRAME_SM_SYMBOL_START) {
        frame_sm_finish_tx(ctx, FRAME_SM_TX_BUS_ERROR, out);
    }
    switch (symbol) {
        case FRAME_SM_SYMBOL_START:
            frame_sm_handle_start(ctx, out);
            break;
        case FRAME_SM_SYMBOL_INVALID:
            frame_sm_handle_invalid(ctx, out);
            break;
        case FRAME_SM_SYMBOL_BUS_IDLE:
            frame_sm_handle_bus_idle(ctx, out);
            break;
        case FRAME_SM_SYMBOL_BIT_0:
        case FRAME_SM_SYMBOL_BIT_1: {
            uint8_t bit = (symbol == FRAME_SM_SYMBOL_BIT_0) ? (uint8_t)0u : (uint8_t)1u;
            switch (ctx->state) {
                case FRAME_SM_STATE_IDLE:
                    break;
                case FRAME_SM_STATE_FIELD_BITS:
                    frame_sm_handle_field_bit(ctx, bit, out);
                    break;
                case FRAME_SM_STATE_PARITY_BIT:
                    frame_sm_handle_parity_bit(ctx, bit, out);
                    break;
                case FRAME_SM_STATE_ACK_BIT:
                    frame_sm_handle_ack_bit(ctx, bit, out);
                    break;
            }
            break;
        }
    }

    if (out->action != FRAME_SM_ACTION_SEND_START) {
        out->action = frame_sm_choose_next_action(ctx);
    }
    ctx->last_action = out->action;
}
