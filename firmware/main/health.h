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
    INCIDENT_USB_REVIVED,  // an interface was silent until it was restarted; value: as above
} incident_t;

typedef enum {
    RESTART_BLE_STUCK = 1, // a stalled connection could not be closed
    RESTART_BLE_AGAIN,     // stalled again soon after it was closed
    RESTART_USB,           // a receiver that worked keeps failing
} restart_why_t;

void health_start(void); // after nvs_flash_init
void health_record(incident_t kind, uint32_t value); // from any task, does not block
void health_save(void);  // writes what was recorded to flash (ui task)
void health_restart(restart_why_t why) __attribute__((noreturn));

// Task watchdog: a task that joined and does not call health_alive for 10 s restarts the board.
void health_watch_task(void);
void health_alive(void);
