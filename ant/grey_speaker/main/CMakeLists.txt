idf_component_register(SRCS "grey_speaker.c"
                    INCLUDE_DIRS "." REQUIRES esperanto)

# Observe our own controller traffic before forwarding to Bluedroid.
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_vhci_host_register_callback")
