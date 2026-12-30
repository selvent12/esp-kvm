// USB receivers -> BLE keyboard + mouse for several PCs.
#include "nvs_flash.h"
#include "ble_hid.h"
#include "health.h"
#include "router.h"
#include "slots.h"
#include "switcher.h"
#include "ui.h"
#include "usb_input.h"

void app_main(void)
{
    esp_err_t err = nvs_flash_init(); // BLE bonds
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        // Full or written by a newer NVS format: without erasing, every boot would abort.
        // The stored PCs are lost and have to be paired again.
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    health_start();
    slots_load();
    switcher_start();
    router_start();
    ble_hid_start();
    ui_start();
    usb_input_start();
}
