#pragma once
#include <stdint.h>

// What went wrong, kept in flash: the board usually runs from a charger, with nobody reading
// the serial log. The list is printed at every start.
typedef enum {
    INCIDENT_RESET = 1,    // the previous run ended by itself; value: esp_reset_reason_t
    INCIDENT_RESTART,      // the firmware restarted the board; value: restart_why_t
    INCIDENT_BLE_LOST,     // a PC disconnected; value: slot << 16 | NimBLE reason
    INCIDENT_BLE_STALL,    // reports stopped leaving on a live connection; value: slot << 16 | last error
    INCIDENT_USB_ERROR,    // a receiver interface started failing; value: address << 8 | interface
    INCIDENT_USB_REVIVED,  // only in lists written by v1.0.2
    INCIDENT_USB_DEAD,     // the hub or a receiver stopped answering; value: address << 8 |
                           // 0x10 if the request never ended | 1 if the controller still counts frames
    INCIDENT_USB_PORT,     // follows USB_DEAD; value: the controller's port register (HPRT)
    INCIDENT_USB_EMPTY,    // nothing on the USB bus 20 s after the start
    INCIDENT_USB_CHANNELS, // follows USB_PORT; value: channels enabled << 8 | last started on a boundary
} incident_t;

typedef enum {
    RESTART_BLE_STUCK = 1, // a stalled connection could not be closed
    RESTART_BLE_AGAIN,     // stalled again soon after it was closed
    RESTART_USB,           // a receiver that worked keeps failing
    RESTART_USB_DEAD,      // the hub or a receiver stopped answering
} restart_why_t;

void health_start(void); // after nvs_flash_init
void health_record(incident_t kind, uint32_t value); // from any task, does not block
void health_save(void);  // writes what was recorded to flash (ui task)
void health_restart(restart_why_t why) __attribute__((noreturn));

// Task watchdog: a task that joined and does not call health_alive for 10 s restarts the board.
void health_watch_task(void);
struct esp_task_wdt_user_handle_s *health_watch_user(const char *name); // the caller resets it itself
void health_alive(void);
