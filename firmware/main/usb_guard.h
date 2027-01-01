#pragma once
#include <stdbool.h>
#include <stdint.h>

// Keeps USB channels from being started next to a frame boundary, and records what the USB
// controller was doing when it froze (usb_guard.c).
typedef struct {
    uint32_t port;         // HPRT
    bool counting;         // the controller still counts frames
    uint8_t enabled;       // channels waiting for the controller, one bit each
    uint8_t last_crossed;  // channels whose last start ran into a frame boundary
} usb_guard_state_t;

void usb_guard_sample(int i);             // 0: just before a request is sent
usb_guard_state_t usb_guard_capture(void); // while frozen; takes 20 ms
void usb_guard_dump(void);                // logs the samples and the last channel starts
void usb_guard_log_health(void);          // one log line, every 10 s
