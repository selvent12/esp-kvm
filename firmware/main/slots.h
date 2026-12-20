#pragma once
#include <stdbool.h>
#include "host/ble_hs.h"

// PC -> slot mapping and the last chosen slot, kept in NVS.
void slots_load(void);
int slots_find(const ble_addr_t *addr);      // -1 = unknown
bool slots_get(int slot, ble_addr_t *addr);  // false = free
void slots_set(int slot, const ble_addr_t *addr);
void slots_clear(int slot);
int slots_next_free(int after);              // next free one after "after" (wraps around), -1 = all taken
int slots_last_free(void);
bool slots_is_free(int slot);                // false also for an invalid slot

int slots_load_chosen(void);
void slots_save_chosen(int slot);
