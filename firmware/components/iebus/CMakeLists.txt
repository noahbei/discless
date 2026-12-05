idf_component_register(SRCS "src/iebus_phy.c"
                            "src/iebus_link.c"
                            "src/iebus_message_frame.c"
                    INCLUDE_DIRS "include"
                    PRIV_INCLUDE_DIRS "private_include"
                    LDFRAGMENTS "linker.lf")
