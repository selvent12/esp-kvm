#pragma once
#include <stdint.h>

// Battery level of the mouse behind a Logitech receiver, read over HID++.
// The ESP32-S3 has only 8 USB channels and all are in use, so this module takes over the
// receiver's unused keyboard interface (which must still be read, or the mouse stops) and
// briefly lends its channel to the HID++ interface about once an hour.
void battery_start(void);
void battery_receiver_found(uint8_t addr, uint8_t keyboard_iface); // instead of opening it with the HID driver
void battery_hidpp_found(uint8_t addr, uint8_t hidpp_iface);
void battery_device_active(void); // a report came from the mouse: it is awake now
int battery_percent(void);        // -1 = unknown
void battery_log_health(void); // one log line, every 10 s
