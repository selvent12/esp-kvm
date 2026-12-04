// USB receivers -> BLE keyboard + mouse for several PCs.
#include "nvs_flash.h"
#include "ble_hid.h"
#include "router.h"
#include "slots.h"
#include "switcher.h"
#include "ui.h"
#include "usb_input.h"

void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init()); // BLE bonds
    slots_load();
    switcher_start();
    router_start();
    ble_hid_start();
    ui_start();
    usb_input_start();
}
