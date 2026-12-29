idf_component_register(REQUIRES espressif__usb_host_cdc_acm)

# The driver checks its own calls with ESP_ERROR_CHECK(), which restarts the unit. A knob pulled out in
# the moment it is being opened would do that. Without these checks the call fails, main/RB/RB_UsbHost.c
# hears nothing more from that knob and opens it again
idf_component_get_property(cdc_lib espressif__usb_host_cdc_acm COMPONENT_LIB)
target_compile_definitions(${cdc_lib} PRIVATE NDEBUG=1)
