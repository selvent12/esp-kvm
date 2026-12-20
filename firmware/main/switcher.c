#include <assert.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "ble_hid.h"
#include "config.h"
#include "router.h"
#include "slots.h"
#include "switcher.h"

static const char *TAG = "SW";

// After boot the PCs reconnect one by one; during that time the last chosen one has priority.
#define BOOT_GRACE_US (15 * 1000 * 1000)

static SemaphoreHandle_t s_lock;
static volatile int s_active = -1;
static int s_chosen = -1;
static bool s_manual;

static void activate(int slot)
{
    if (slot == s_active) {
        return;
    }
    s_active = slot;
    router_set_target(slot);
    if (slot >= 0) {
        ESP_LOGI(TAG, "Active: slot %d", slot + 1);
    } else {
        ESP_LOGW(TAG, "No PC connected");
    }
}

void switcher_start(void)
{
    s_lock = xSemaphoreCreateMutex();
    assert(s_lock);
    s_chosen = slots_load_chosen();
}

int switcher_active(void)
{
    return s_active;
}

void switcher_select(int slot)
{
    bool save = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    const bool ready = ble_hid_slot_ready(slot);
    if (ready) {
        s_manual = true;
        activate(slot);
        save = s_chosen != slot;
        s_chosen = slot;
    }
    xSemaphoreGive(s_lock);
    if (save) {
        slots_save_chosen(slot); // a flash write: not while the NimBLE host task may wait for s_lock
    } else if (!ready) {
        ESP_LOGW(TAG, "Slot %d is not connected", slot + 1);
    }
}

static int pick_slot(void)
{
    if (ble_hid_slot_ready(s_chosen)) {
        return s_chosen;
    }
    for (int i = 0; i < MAX_HOSTS; i++) {
        if (ble_hid_slot_ready(i)) {
            return i;
        }
    }
    return -1;
}

void switcher_hosts_changed(int ready_slot)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (ready_slot >= 0 && ready_slot == s_chosen && !s_manual && esp_timer_get_time() < BOOT_GRACE_US) {
        activate(ready_slot);
    } else if (!ble_hid_slot_ready(s_active)) {
        activate(pick_slot());
    }
    xSemaphoreGive(s_lock);
}
