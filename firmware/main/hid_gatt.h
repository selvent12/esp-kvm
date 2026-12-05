#pragma once
#include <stdint.h>
#include "ble_hid.h"

#define UUID_HID_SERVICE 0x1812

// Handles of the input reports, for notifications.
extern uint16_t gatt_h_keyboard, gatt_h_consumer, gatt_h_mouse;

int hid_gatt_register(void);
void hid_gatt_set_battery(uint8_t percent);
