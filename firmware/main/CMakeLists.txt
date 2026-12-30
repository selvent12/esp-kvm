idf_component_register(SRCS "main.c" "battery.c" "usb_input.c" "hid_parser.c" "router.c" "ble_hid.c" "ble_flow.c" "hid_gatt.c"
                            "slots.c" "switcher.c" "ui.c" "health.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES usb esp_timer bt nvs_flash esp_driver_gpio)

# ble_flow.c uses internal NimBLE headers
idf_component_get_property(bt_dir bt COMPONENT_DIR)
set_source_files_properties(ble_flow.c PROPERTIES
                            INCLUDE_DIRECTORIES "${bt_dir}/host/nimble/nimble/nimble/host/src")
