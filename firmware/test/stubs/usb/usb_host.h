#pragma once
#include "stubs.h"
#define ESP_INTR_FLAG_LEVEL1 0
typedef struct { int intr_flags; } usb_host_config_t;
typedef struct { int num_devices; } usb_host_lib_info_t;
#define usb_host_install(c) ((void)(c), ESP_OK)
#define usb_host_lib_info(i) ((i)->num_devices = 0, ESP_OK)
#define usb_host_lib_handle_events(t, f) (*(f) = 0)

// Clients, for usb_watch.c
typedef void *usb_host_client_handle_t;
typedef void *usb_device_handle_t;
typedef int usb_host_client_event_msg_t;
typedef struct {
    bool is_synchronous;
    int max_num_event_msg;
    struct { void (*client_event_callback)(const usb_host_client_event_msg_t *, void *); } async;
} usb_host_client_config_t;
typedef enum {
    USB_TRANSFER_STATUS_COMPLETED, USB_TRANSFER_STATUS_ERROR, USB_TRANSFER_STATUS_TIMED_OUT,
    USB_TRANSFER_STATUS_CANCELED, USB_TRANSFER_STATUS_STALL, USB_TRANSFER_STATUS_OVERFLOW,
    USB_TRANSFER_STATUS_SKIPPED, USB_TRANSFER_STATUS_NO_DEVICE,
} usb_transfer_status_t;
typedef struct usb_transfer_s {
    uint8_t data_buffer[72];
    int num_bytes;
    usb_device_handle_t device_handle;
    uint8_t bEndpointAddress;
    usb_transfer_status_t status;
    void (*callback)(struct usb_transfer_s *);
} usb_transfer_t;
typedef struct { uint8_t bmRequestType, bRequest; uint16_t wValue, wIndex, wLength; } usb_setup_packet_t;
#define USB_SETUP_PACKET_SIZE 8
#define USB_BM_REQUEST_TYPE_DIR_IN 0x80
#define USB_BM_REQUEST_TYPE_TYPE_STANDARD 0
#define USB_BM_REQUEST_TYPE_RECIP_DEVICE 0
#define USB_B_REQUEST_GET_STATUS 0
#define usb_host_client_register(c, h) ((void)(c), *(h) = NULL, ESP_OK)
#define usb_host_transfer_alloc(n, i, t) (*(t) = NULL, ESP_OK)
esp_err_t usb_host_client_handle_events(usb_host_client_handle_t c, int ms);
esp_err_t usb_host_device_addr_list_fill(int max, uint8_t *list, int *n);
esp_err_t usb_host_device_open(usb_host_client_handle_t c, uint8_t addr, usb_device_handle_t *dev);
esp_err_t usb_host_device_close(usb_host_client_handle_t c, usb_device_handle_t dev);
esp_err_t usb_host_transfer_submit_control(usb_host_client_handle_t c, usb_transfer_t *xfer);
