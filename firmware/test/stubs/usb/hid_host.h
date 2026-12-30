#pragma once
#include "stubs.h"
#define HID_STR_DESC_MAX_LENGTH 32
typedef void *hid_host_device_handle_t;
typedef enum { HID_PROTOCOL_NONE, HID_PROTOCOL_KEYBOARD, HID_PROTOCOL_MOUSE } hid_protocol_t;
typedef enum {
    HID_HOST_INTERFACE_EVENT_INPUT_REPORT,
    HID_HOST_INTERFACE_EVENT_TRANSFER_ERROR,
    HID_HOST_INTERFACE_EVENT_DISCONNECTED,
} hid_host_interface_event_t;
typedef enum { HID_HOST_DRIVER_EVENT_CONNECTED } hid_host_driver_event_t;
typedef struct { uint8_t addr, iface_num, sub_class, proto; } hid_host_dev_params_t;
typedef struct { uint16_t VID, PID; wchar_t iProduct[HID_STR_DESC_MAX_LENGTH]; } hid_host_dev_info_t;
typedef void (*iface_cb_t)(hid_host_device_handle_t, const hid_host_interface_event_t, void *);
typedef struct { iface_cb_t callback; void *callback_arg; } hid_host_device_config_t;
typedef struct {
    bool create_background_task;
    void (*callback)(hid_host_device_handle_t, const hid_host_driver_event_t, void *);
} hid_host_driver_config_t;
#define hid_host_install(c) ((void)(c), ESP_OK)
#define hid_class_request_set_idle(d, a, b) ((void)(d))
esp_err_t hid_host_device_get_params(hid_host_device_handle_t d, hid_host_dev_params_t *p);
esp_err_t hid_host_get_device_info(hid_host_device_handle_t d, hid_host_dev_info_t *i);
esp_err_t hid_host_device_open(hid_host_device_handle_t d, const hid_host_device_config_t *c);
esp_err_t hid_host_device_close(hid_host_device_handle_t d);
esp_err_t hid_host_device_start(hid_host_device_handle_t d);
esp_err_t hid_host_device_stop(hid_host_device_handle_t d);
uint8_t *hid_host_get_report_descriptor(hid_host_device_handle_t d, size_t *len);
esp_err_t hid_host_device_get_raw_input_report_data(hid_host_device_handle_t d, uint8_t *data, size_t max, size_t *len);
esp_err_t hid_host_handle_events(uint32_t ticks);
