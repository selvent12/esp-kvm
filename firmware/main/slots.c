#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "nvs.h"
#include "config.h"
#include "slots.h"

static const char *TAG = "SW";

typedef struct {
    uint8_t used;
    ble_addr_t addr;
} slot_t;

// Read from the NimBLE host, router_tx (every report), usb_input and ui tasks.
// s_lock guards s_slots and is held only for a copy; s_save_lock orders the NVS writes,
// which are slow and must not hold up router_tx.
static slot_t s_slots[MAX_HOSTS];
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_save_lock;
static StaticSemaphore_t s_save_lock_buf;

static bool valid(int slot)
{
    return slot >= 0 && slot < MAX_HOSTS;
}

static void save(void)
{
    xSemaphoreTake(s_save_lock, portMAX_DELAY);
    slot_t copy[MAX_HOSTS];
    portENTER_CRITICAL(&s_lock);
    memcpy(copy, s_slots, sizeof(copy)); // the latest state, taken in write order
    portEXIT_CRITICAL(&s_lock);
    nvs_handle_t nvs;
    if (nvs_open("kvm", NVS_READWRITE, &nvs) == ESP_OK) {
        if (nvs_set_blob(nvs, "slots", copy, sizeof(copy)) != ESP_OK || nvs_commit(nvs) != ESP_OK) {
            ESP_LOGE(TAG, "Could not save the slots");
        }
        nvs_close(nvs);
    }
    xSemaphoreGive(s_save_lock);
}

void slots_load(void)
{
    s_save_lock = xSemaphoreCreateMutexStatic(&s_save_lock_buf);
    nvs_handle_t nvs;
    if (nvs_open("kvm", NVS_READONLY, &nvs) != ESP_OK) {
        return; // first boot
    }
    size_t len = sizeof(s_slots);
    if (nvs_get_blob(nvs, "slots", s_slots, &len) != ESP_OK || len != sizeof(s_slots)) {
        memset(s_slots, 0, sizeof(s_slots));
    }
    nvs_close(nvs);
}

int slots_find(const ble_addr_t *addr)
{
    int found = -1;
    portENTER_CRITICAL(&s_lock);
    for (int i = 0; i < MAX_HOSTS && found < 0; i++) {
        if (s_slots[i].used && ble_addr_cmp(&s_slots[i].addr, addr) == 0) {
            found = i;
        }
    }
    portEXIT_CRITICAL(&s_lock);
    return found;
}

bool slots_get(int slot, ble_addr_t *addr)
{
    if (!valid(slot)) {
        return false;
    }
    portENTER_CRITICAL(&s_lock);
    *addr = s_slots[slot].addr;
    const bool used = s_slots[slot].used;
    portEXIT_CRITICAL(&s_lock);
    return used;
}

void slots_set(int slot, const ble_addr_t *addr)
{
    if (!valid(slot)) {
        return;
    }
    portENTER_CRITICAL(&s_lock);
    s_slots[slot] = (slot_t) {.used = 1, .addr = *addr};
    portEXIT_CRITICAL(&s_lock);
    save();
    ESP_LOGI(TAG, "PC stored in slot %d", slot + 1);
}

void slots_clear(int slot)
{
    if (!valid(slot)) {
        return;
    }
    portENTER_CRITICAL(&s_lock);
    memset(&s_slots[slot], 0, sizeof(s_slots[slot]));
    portEXIT_CRITICAL(&s_lock);
    save();
}

int slots_next_free(int after)
{
    int found = -1;
    portENTER_CRITICAL(&s_lock);
    for (int i = 1; i <= MAX_HOSTS && found < 0; i++) {
        const int slot = ((after + i) % MAX_HOSTS + MAX_HOSTS) % MAX_HOSTS;
        if (!s_slots[slot].used) {
            found = slot;
        }
    }
    portEXIT_CRITICAL(&s_lock);
    return found;
}

int slots_last_free(void)
{
    int found = -1;
    portENTER_CRITICAL(&s_lock);
    for (int i = MAX_HOSTS - 1; i >= 0 && found < 0; i--) {
        if (!s_slots[i].used) {
            found = i;
        }
    }
    portEXIT_CRITICAL(&s_lock);
    return found;
}

bool slots_is_free(int slot)
{
    ble_addr_t addr;
    return valid(slot) && !slots_get(slot, &addr);
}

int slots_load_chosen(void)
{
    nvs_handle_t nvs;
    int8_t slot = -1;
    if (nvs_open("kvm", NVS_READONLY, &nvs) == ESP_OK) {
        nvs_get_i8(nvs, "chosen", &slot);
        nvs_close(nvs);
    }
    return valid(slot) ? slot : -1;
}

void slots_save_chosen(int slot)
{
    nvs_handle_t nvs;
    if (valid(slot) && nvs_open("kvm", NVS_READWRITE, &nvs) == ESP_OK) {
        nvs_set_i8(nvs, "chosen", slot);
        nvs_commit(nvs);
        nvs_close(nvs);
    }
}
