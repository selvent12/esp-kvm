#pragma once
#include "stubs.h"
#define ESP_INTR_FLAG_LEVEL1 0
typedef struct { int intr_flags; } usb_host_config_t;
typedef struct { int num_devices; } usb_host_lib_info_t;
#define usb_host_install(c) ((void)(c), ESP_OK)
#define usb_host_lib_info(i) ((i)->num_devices = 0, ESP_OK)
#define usb_host_lib_handle_events(t, f) (*(f) = 0)
