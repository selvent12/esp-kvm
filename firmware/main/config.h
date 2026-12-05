#pragma once

// Name shown in the PC's Bluetooth list
#define DEVICE_NAME "ESP-KVM"

// PCs stored and connected at the same time (4 at most)
#define MAX_HOSTS 4

// Receivers expected in the hub; if one is missing the LED flashes yellow
#define EXPECTED_RECEIVERS 2

#define BUTTON_GPIO 0 // BOOT
#define BUTTON_ERASE_MS 3000  // erase the active slot
#define BUTTON_RESET_MS 10000 // erase all slots
#define PAIRING_TIMEOUT_MS 120000
#define ERASE_CONFIRM_MS 3000 // Ctrl+Alt+Shift+Backspace must be pressed again within this time

#define LED_GPIO 48
#define LED_LEVEL 30 // out of 255, ~12%

// Color of each slot {R, G, B}, in percent of LED_LEVEL
#define SLOT_COLORS {    \
    {0, 100, 0},   /* 1: green */   \
    {0, 0, 100},   /* 2: blue */    \
    {100, 0, 0},   /* 3: red */     \
    {100, 0, 100}, /* 4: magenta */ \
}
