idf_component_register(SRCS "main.c" "battery.c" "usb_input.c" "hid_parser.c" "router.c" "ble_hid.c" "ble_flow.c" "hid_gatt.c"
                            "slots.c" "switcher.c" "ui.c" "health.c" "usb_watch.c" "usb_guard.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES usb esp_timer bt nvs_flash esp_driver_gpio esp_app_format)

# health.c notes where the firmware crashed before ESP-IDF restarts the board
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_panic_handler")

# usb_guard.c starts the USB channels away from frame boundaries
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=usb_dwc_hal_chan_activate")
if(USB_GUARD_PROVOKE)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE USB_GUARD_PROVOKE=${USB_GUARD_PROVOKE})
endif()

# ble_flow.c uses internal NimBLE headers
idf_component_get_property(bt_dir bt COMPONENT_DIR)
set_source_files_properties(ble_flow.c PROPERTIES
                            INCLUDE_DIRECTORIES "${bt_dir}/host/nimble/nimble/nimble/host/src")
