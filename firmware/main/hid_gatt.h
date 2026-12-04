#pragma once
#include <stdint.h>
#include "ble_hid.h"

#define UUID_HID_SERVICE 0x1812

// Latest reports (for reads by the PC) and their handles.
extern uint8_t gatt_keyboard[8], gatt_consumer[2];
extern ble_mouse_report_t gatt_mouse;
extern uint16_t gatt_h_keyboard, gatt_h_consumer, gatt_h_mouse;

int hid_gatt_register(void);
