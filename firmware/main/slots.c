#include <string.h>
#include "esp_log.h"
#include "nvs.h"
#include "config.h"
#include "slots.h"

static const char *TAG = "SW";

typedef struct {
    uint8_t used;
    ble_addr_t addr;
} slot_t;

static slot_t s_slots[MAX_HOSTS];

static void save(void)
{
    nvs_handle_t nvs;
    if (nvs_open("kvm", NVS_READWRITE, &nvs) != ESP_OK) {
        return;
    }
    if (nvs_set_blob(nvs, "slots", s_slots, sizeof(s_slots)) != ESP_OK || nvs_commit(nvs) != ESP_OK) {
        ESP_LOGE(TAG, "Could not save the slots");
    }
    nvs_close(nvs);
}

void slots_load(void)
{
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
    for (int i = 0; i < MAX_HOSTS; i++) {
        if (s_slots[i].used && ble_addr_cmp(&s_slots[i].addr, addr) == 0) {
            return i;
        }
    }
    return -1;
}

bool slots_get(int slot, ble_addr_t *addr)
{
    *addr = s_slots[slot].addr;
    return s_slots[slot].used;
}

void slots_set(int slot, const ble_addr_t *addr)
{
    s_slots[slot] = (slot_t) {.used = 1, .addr = *addr};
    save();
    ESP_LOGI(TAG, "PC stored in slot %d", slot + 1);
}

void slots_clear(int slot)
{
    memset(&s_slots[slot], 0, sizeof(s_slots[slot]));
    save();
}

int slots_next_free(int after)
{
    for (int i = 1; i <= MAX_HOSTS; i++) {
        const int slot = (after + i) % MAX_HOSTS;
        if (!s_slots[slot].used) {
            return slot;
        }
    }
    return -1;
}

int slots_last_free(void)
{
    for (int i = MAX_HOSTS - 1; i >= 0; i--) {
        if (!s_slots[i].used) {
            return i;
        }
    }
    return -1;
}

int slots_load_chosen(void)
{
    nvs_handle_t nvs;
    int8_t slot = -1;
    if (nvs_open("kvm", NVS_READONLY, &nvs) == ESP_OK) {
        nvs_get_i8(nvs, "chosen", &slot);
        nvs_close(nvs);
    }
    return slot < MAX_HOSTS ? slot : -1;
}

void slots_save_chosen(int slot)
{
    nvs_handle_t nvs;
    if (nvs_open("kvm", NVS_READWRITE, &nvs) == ESP_OK) {
        nvs_set_i8(nvs, "chosen", slot);
        nvs_commit(nvs);
        nvs_close(nvs);
    }
}
