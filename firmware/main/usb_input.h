#pragma once
#include <stdbool.h>
#include <stdint.h>

// Starts USB Host and the HID driver. Receivers are handled in the background.
void usb_input_start(void);
// All expected receivers are connected.
bool usb_input_ok(void);
uint32_t usb_input_reports(void); // received since the start; changes while USB works
void usb_input_log_health(void); // one log line, every 10 s
