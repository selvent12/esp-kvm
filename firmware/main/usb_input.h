#pragma once
#include <stdbool.h>

// Starts USB Host and the HID driver. Receivers are handled in the background.
void usb_input_start(void);
// All expected receivers are connected.
bool usb_input_ok(void);
