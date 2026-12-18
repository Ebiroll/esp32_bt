idf_component_register(SRCS "grey_speaker.c" "rx_probe.c"
                    INCLUDE_DIRS "." REQUIRES esperanto esp_timer)

# Observe our own controller traffic before forwarding to Bluedroid.
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_vhci_host_register_callback")
