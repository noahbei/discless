/*
 * iebus_message_frame.h - IEBus frame state machine (private to the iebus component)
 *
 * Bit-level frame logic: the PHY reports each bus symbol, and this module
 * assembles frames, checks parity, decides ACKs, detects arbitration loss and
 * returns the PHY's action for the next bit. It never touches hardware or
 * calls other layers; all output goes through frame_sm_output_t.
 *
 * One frame_sm_t per bus, owned by the PHY. Every call except frame_sm_init()
 * runs under the PHY's spinlock (see each function's Context/Synchronization).
 * Depends only on C standard headers, so it builds and tests on a PC.
 */
#ifndef IEBUS_MESSAGE_FRAME_H
#define IEBUS_MESSAGE_FRAME_H

#include <stdbool.h>
#include <stdint.h>

/* ---------------------------------------------------------------------------
 * Fixed protocol facts (IEBus, not vendor specific)
 * ------------------------------------------------------------------------- */

/* Unit addresses are 12 bits wide; the control field is 4 bits wide. */
#define FRAME_SM_ADDRESS_MASK 0x0FFFu
#define FRAME_SM_CONTROL_MASK 0x0Fu

/* ---------------------------------------------------------------------------
 * PROTOCOL ASSUMPTIONS - TO VERIFY AGAINST BUS CAPTURES
 *
 * If one of these is wrong, frames show up with a non-OK status rather than
 * vanishing, so a capture makes the mistake visible.
 * Run with frame_sm_config_t.listen_only = true until they are confirmed.
 * ------------------------------------------------------------------------- */

/* Parity sense: true = even (data bits + parity bit hold an even number of 1s). */
#define FRAME_SM_PARITY_IS_EVEN true

/* Value of the broadcast bit that means "broadcast" (the other value = unicast).
 * 0 is dominant, so with 0 = broadcast a broadcast frame wins arbitration
 * against a unicast frame from the same master address. */
#define FRAME_SM_BROADCAST_BIT_VALUE 0u

/* Value of an ACK slot that means "acknowledged". A slave can only *pull* the
 * bus to the dominant level, so this must be 0 if the slave is the one
 * signalling ACK; the master sends 1 in the slot and reads back. */
#define FRAME_SM_ACK_BIT_VALUE 0u

/* Most data bytes one frame can carry. Sets the size of every RX result and
 * TX request, and so of each ISR->task queue item. Placeholder: the spec
 * allows longer frames; set from captures. */
#define FRAME_SM_MAX_DATA_BYTES 32u

/* Number of data bytes announced by a length field of 0. The IEBus spec says
 * 0 means 256; some implementations treat it as "no data". Any count above
 * FRAME_SM_MAX_DATA_BYTES is rejected (FRAME_SM_RX_LENGTH_INVALID). */
#define FRAME_SM_LENGTH_ZERO_BYTE_COUNT 256u

/* Whether broadcast frames still contain ACK bit slots (nobody drives them).
 * true = the slots are present on the wire and are skipped, not driven. */
#define FRAME_SM_BROADCAST_HAS_ACK_SLOTS true

/* ---------------------------------------------------------------------------
 * Configuration
 * ------------------------------------------------------------------------- */

/* Set once by frame_sm_init(); read-only afterwards. Bit timing is NOT here:
 * timing belongs to the PHY, which classifies pulse widths into symbols. */
typedef struct {
    uint16_t own_address; /* our 12-bit unit address: unicast frames to it get ACKed,
                             and it is the master address of frames we send */
    bool listen_only;     /* true = never drive the bus: no ACKs, TX rejected.
                             For bring-up and passive bus monitoring. */
} frame_sm_config_t;

/* ---------------------------------------------------------------------------
 * Per-bit input: what the PHY saw on the bus
 * ------------------------------------------------------------------------- */

/* The PHY classifies every pulse with its own timing thresholds, then calls
 * frame_sm_on_symbol() once per symbol. While we are driving, this is the
 * READ-BACK value, not the value we tried to send. */
typedef enum {
    FRAME_SM_SYMBOL_START = 0, /* start bit (long dominant pulse) */
    FRAME_SM_SYMBOL_BIT_0,     /* logical 0 (dominant) */
    FRAME_SM_SYMBOL_BIT_1,     /* logical 1 (recessive) */
    FRAME_SM_SYMBOL_INVALID,   /* pulse width matched no symbol */
    FRAME_SM_SYMBOL_BUS_IDLE,  /* bus recessive for at least the inter-frame gap.
                                  May be reported repeatedly while idle; each report
                                  is a chance to start a pending transmission. */
} frame_sm_symbol_t;

/* ---------------------------------------------------------------------------
 * Per-bit output: what the PHY does for the next bit
 * ------------------------------------------------------------------------- */

typedef enum {
    /* Do not drive. Wait for someone else's leading edge, then classify and report. */
    FRAME_SM_ACTION_LISTEN = 0,

    /* Bus is idle and we have a frame to send: generate a start bit now. */
    FRAME_SM_ACTION_SEND_START,

    /* We clock this bit: create the leading edge at the bit boundary, hold the
     * dominant level for the 0 width or the 1 width, release, then sample and
     * report what the bus actually carried. */
    FRAME_SM_ACTION_SEND_BIT_0,
    FRAME_SM_ACTION_SEND_BIT_1,

    /* Slave ACK: do NOT create the edge. Wait for the master's leading edge of
     * the ACK slot, then hold the dominant level for the 0 width. */
    FRAME_SM_ACTION_ASSERT_ACK,
} frame_sm_action_t;

/* ---------------------------------------------------------------------------
 * Frame fields
 * ------------------------------------------------------------------------- */

/* Enumerator order IS the on-wire order (the start bit is a symbol, not a field).
 * The state machine relies on this: the next field is field + 1, until DATA. */
typedef enum {
    FRAME_SM_FIELD_BROADCAST = 0, /* 1 bit,  no parity, no ACK; arbitrated */
    FRAME_SM_FIELD_MASTER_ADDRESS, /* 12 bits + parity, no ACK; arbitrated */
    FRAME_SM_FIELD_SLAVE_ADDRESS,  /* 12 bits + parity + ACK */
    FRAME_SM_FIELD_CONTROL,        /* 4 bits + parity + ACK */
    FRAME_SM_FIELD_LENGTH,         /* 8 bits + parity + ACK */
    FRAME_SM_FIELD_DATA,           /* 8 bits + parity + ACK, repeated per byte */
    FRAME_SM_FIELD_COUNT           /* number of fields; not a field */
} frame_sm_field_t;

/* ---------------------------------------------------------------------------
 * Events and results
 * ------------------------------------------------------------------------- */

/* At most one event per call. */
typedef enum {
    FRAME_SM_EVENT_NONE = 0,
    FRAME_SM_EVENT_RX_DONE, /* a received frame ended, good or bad: see rx->status */
    FRAME_SM_EVENT_TX_DONE, /* our transmission ended, good or bad: see tx.status */
} frame_sm_event_t;

typedef enum {
    FRAME_SM_RX_OK = 0,
    FRAME_SM_RX_PARITY_ERROR,   /* parity bit wrong in failed_field */
    FRAME_SM_RX_NAKED,          /* unicast ACK slot read NAK; the master abandons the frame */
    FRAME_SM_RX_LENGTH_INVALID, /* length field announced more than FRAME_SM_MAX_DATA_BYTES */
    FRAME_SM_RX_INVALID_SYMBOL, /* the PHY reported a pulse it could not classify */
    FRAME_SM_RX_TRUNCATED,      /* START or BUS_IDLE arrived before the frame was complete */
} frame_sm_rx_status_t;

/* One received frame. Errored frames are reported too (fields decoded up to
 * the failure). The link layer delivers only status == OK. */
typedef struct {
    frame_sm_rx_status_t status;
    frame_sm_field_t failed_field; /* field where it stopped; meaningful only if status != OK */
    bool broadcast;
    bool addressed_to_us; /* unicast with slave_address == own_address */
    bool we_acked;        /* we ACKed every ACK slot this frame reached (link uses it to spot resends) */
    uint16_t master_address;
    uint16_t slave_address;
    uint8_t control;
    uint8_t length_field; /* raw value from the wire */
    uint8_t data_length;  /* data bytes actually received into data[] */
    uint8_t data[FRAME_SM_MAX_DATA_BYTES];
} frame_sm_rx_result_t;

/* One frame to send. The master address is not here: it is always
 * config.own_address, so a request cannot impersonate another unit. */
typedef struct {
    bool broadcast;
    uint16_t slave_address; /* 12 bits */
    uint8_t control;        /* 4 bits */
    uint8_t data_length;    /* 1..FRAME_SM_MAX_DATA_BYTES; 0 only if
                               FRAME_SM_LENGTH_ZERO_BYTE_COUNT == 0 */
    uint8_t data[FRAME_SM_MAX_DATA_BYTES];
} frame_sm_tx_request_t;

typedef enum {
    FRAME_SM_TX_OK = 0,
    FRAME_SM_TX_NAKED,            /* the slave NAKed failed_field */
    FRAME_SM_TX_ARBITRATION_LOST, /* another master won; the state machine keeps
                                     receiving the winner's frame */
    FRAME_SM_TX_BUS_ERROR,        /* read-back mismatch outside arbitration, bad symbol,
                                     or frame cut short; includes a failed start bit */
    FRAME_SM_TX_CANCELLED,        /* dropped by frame_sm_reset() */
} frame_sm_tx_status_t;

/* Each submitted request produces exactly one TX_DONE. There are no
 * automatic retries; retry policy belongs to the link layer. */
typedef struct {
    frame_sm_tx_status_t status;
    frame_sm_field_t failed_field; /* meaningful for NAKED / ARBITRATION_LOST / BUS_ERROR */
} frame_sm_tx_result_t;

typedef enum {
    FRAME_SM_SUBMIT_ACCEPTED = 0,
    FRAME_SM_SUBMIT_BUSY,          /* a request is already pending or on the wire */
    FRAME_SM_SUBMIT_INVALID,       /* a field is out of range */
    FRAME_SM_SUBMIT_LISTEN_ONLY,   /* config.listen_only is set */
} frame_sm_submit_result_t;

/* Filled in by every frame_sm_on_symbol() / frame_sm_reset() call. */
typedef struct {
    frame_sm_action_t action; /* what the PHY does for the next bit */
    frame_sm_event_t event;
    /* event == RX_DONE: points INTO the context. Valid only until the next
     * frame_sm_ call, so the PHY copies *rx into its queue item before leaving
     * the ISR. NULL otherwise. */
    const frame_sm_rx_result_t *rx;
    frame_sm_tx_result_t tx; /* valid when event == TX_DONE */
} frame_sm_output_t;

/* ---------------------------------------------------------------------------
 * Context (one per bus, owned by the PHY)
 *
 * The full definition is here only so the PHY can allocate the context
 * statically. Only frame_sm_ functions may read or write its members.
 * ------------------------------------------------------------------------- */

/* Where we are inside a frame. Transitions are documented in iebus_message_frame.c. */
typedef enum {
    FRAME_SM_STATE_IDLE = 0,   /* between frames, or recovering from an error */
    FRAME_SM_STATE_FIELD_BITS, /* data bits of the current field */
    FRAME_SM_STATE_PARITY_BIT, /* parity bit of the current field */
    FRAME_SM_STATE_ACK_BIT,    /* ACK slot of the current field */
} frame_sm_state_t;

/* Our part in the frame now on the wire. */
typedef enum {
    FRAME_SM_ROLE_RECEIVER = 0, /* someone else is the master (or we lost arbitration) */
    FRAME_SM_ROLE_TRANSMITTER,  /* we are the master and still driving */
} frame_sm_role_t;

typedef struct {
    /* Written by frame_sm_init() only. */
    frame_sm_config_t config;

    /* Frame progress */
    frame_sm_state_t state;
    frame_sm_role_t role;
    frame_sm_field_t field;        /* field currently on the wire */
    uint8_t field_bits_remaining;  /* data bits of `field` still to come */
    uint16_t field_value;          /* bits of `field` read so far, MSB first */
    bool field_ones_odd;           /* running parity: odd number of 1s read so far */
    uint16_t data_bytes_expected;  /* decoded from the length field */
    bool ack_planned;              /* decided on the parity bit: drive the coming ACK slot */
    frame_sm_action_t last_action; /* what the PHY was told to do for the bit it is
                                      now reporting; the read-back is compared to it */

    /* The frame being assembled. Always filled, even while transmitting: the
     * read-back IS the received frame. So after losing arbitration we already
     * hold the winner's bits and just keep going as a receiver. */
    frame_sm_rx_result_t rx;

    /* Transmit slot (holds one request) */
    bool tx_pending;              /* from accepted submit until its TX_DONE */
    frame_sm_tx_request_t tx;     /* our own copy; the caller's buffer is not kept */
    uint16_t tx_field_value;      /* value of `field` that we are sending */
} frame_sm_t;

/* ---------------------------------------------------------------------------
 * Functions
 * ------------------------------------------------------------------------- */

/**
 * Initialise a context to IDLE with no pending transmission.
 *
 * Context: task, once, BEFORE the PHY enables the interrupt that calls
 *          frame_sm_on_symbol().
 * Synchronization: none needed; the ISR cannot run yet.
 *
 * @param ctx     context to initialise (caller-owned storage, typically static)
 * @param config  copied into ctx; own_address must fit in 12 bits
 * @return false if config is invalid (ctx is then left in IDLE, listen-only)
 */
bool frame_sm_init(frame_sm_t *ctx, const frame_sm_config_t *config);

/**
 * Abort whatever is in progress and return to IDLE. A pending or in-flight
 * transmission is dropped and reported as TX_DONE / FRAME_SM_TX_CANCELLED in
 * *out. A partially received frame is discarded without an event.
 * out->action is LISTEN: the PHY must stop driving immediately.
 *
 * Use it to recover from a stuck bus or a PHY restart.
 *
 * Context: task (through a PHY API function) or the PHY's ISR.
 * Synchronization: from a task, the caller must hold the PHY spinlock that
 *          the ISR holds around frame_sm_on_symbol().
 *
 * @param out  overwritten completely
 */
void frame_sm_reset(frame_sm_t *ctx, frame_sm_output_t *out);

/**
 * Hand one frame to the state machine for transmission. The request is
 * copied, so the caller's buffer may be reused immediately. Transmission
 * starts at the next FRAME_SM_SYMBOL_BUS_IDLE. If the bus is already idle,
 * the PHY must arrange for that symbol to be delivered (for example by arming
 * its idle timer), because an idle bus produces no edges. The outcome arrives
 * later as exactly one TX_DONE event.
 *
 * Context: task (the link task, through a PHY API function).
 * Synchronization: caller must hold the PHY spinlock that the ISR holds
 *          around frame_sm_on_symbol(); the ISR may be mid-frame.
 *
 * @param request  frame to send; checked for range before it is accepted
 * @return ACCEPTED, or why it was rejected (nothing changes in that case)
 */
frame_sm_submit_result_t frame_sm_submit_tx(frame_sm_t *ctx, const frame_sm_tx_request_t *request);

/**
 * Consume one symbol from the bus and decide what happens on the next bit.
 *
 * Timing contract: the PHY must apply out->action to the bit that follows
 * the one just reported. For FRAME_SM_ACTION_ASSERT_ACK this means the call
 * that reports a parity bit must return before the master's short (1-width)
 * pulse of the ACK slot ends. The function has no loops and does a small
 * constant amount of work, so it fits comfortably inside one bit time
 * (~40 us).
 *
 * Context: ISR (the PHY's edge/timer ISR); must run from IRAM.
 * Synchronization: the ISR holds the PHY spinlock for the duration of the
 *          call (needed on dual-core: the link task may call
 *          frame_sm_submit_tx() from the other core).
 *
 * @param symbol  what the PHY classified (the read-back while we drive)
 * @param out     overwritten completely: action for the next bit plus at most one event
 */
void frame_sm_on_symbol(frame_sm_t *ctx, frame_sm_symbol_t symbol, frame_sm_output_t *out);

#endif /* IEBUS_MESSAGE_FRAME_H */
