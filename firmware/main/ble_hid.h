#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct __attribute__((packed)) {
    uint8_t buttons;
    int16_t dx, dy;
    int8_t wheel, pan;
} ble_mouse_report_t;

void ble_hid_start(void);
void ble_hid_tick(void); // call periodically: timeouts and interval tuning

bool ble_hid_slot_ready(int slot); // PC connected, encrypted and subscribed to reports
uint32_t ble_hid_interval_us(int slot);
int ble_hid_outstanding(int slot); // packets waiting at the radio, -1 = disconnected

// Pairing: new PCs are only accepted in this mode.
void ble_hid_pairing_start(int slot);
void ble_hid_pairing_stop(void);
int ble_hid_pairing_slot(void); // -1 = off
void ble_hid_forget(int slot);
void ble_hid_forget_all(void);

// The PIN shown by the PC is typed on the USB keyboard.
bool ble_hid_passkey_active(void);
// Also true for a few seconds after the PIN ended (or failed): those keys stay in the device too.
bool ble_hid_passkey_recent(void);
void ble_hid_passkey_key(uint8_t usage);

// false = could not send right now (buffers full)
bool ble_hid_send_keyboard(int slot, const uint8_t report[8]);
bool ble_hid_send_consumer(int slot, uint16_t usage);
bool ble_hid_send_mouse(int slot, const ble_mouse_report_t *report);

int ble_flow_outstanding(uint16_t conn_handle);
void ble_hid_log_health(void); // one log line, every 10 s
