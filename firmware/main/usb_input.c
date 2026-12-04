// USB Host: enumeration through the hub, opening HID interfaces and reading reports.
#include <assert.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "usb/hid_host.h"
#include "usb/usb_host.h"
#include "config.h"
#include "hid_parser.h"
#include "router.h"
#include "usb_input.h"

static const char *TAG_USB = "USBH";

typedef struct {
    bool used;
    hid_host_dev_params_t params;
    hid_layout_t layout;
} iface_ctx_t;

static iface_ctx_t s_ifaces[ROUTER_MAX_SOURCES];
static QueueHandle_t s_new_ifaces;

static void on_report(hid_host_device_handle_t dev, iface_ctx_t *ctx)
{
    uint8_t data[64];
    size_t len = 0;
    hid_input_t input;
    if (hid_host_device_get_raw_input_report_data(dev, data, sizeof(data), &len) == ESP_OK
            && hid_decode_report(&ctx->layout, data, len, &input)) {
        router_input(ctx - s_ifaces, &input);
    }
}

// Runs in the HID driver task.
static void iface_event_cb(hid_host_device_handle_t dev, const hid_host_interface_event_t event, void *arg)
{
    iface_ctx_t *ctx = arg;
    switch (event) {
    case HID_HOST_INTERFACE_EVENT_INPUT_REPORT:
        on_report(dev, ctx);
        break;
    case HID_HOST_INTERFACE_EVENT_DISCONNECTED:
        ESP_LOGW(TAG_USB, "Disconnected: addr %u if %u", ctx->params.addr, ctx->params.iface_num);
        hid_host_device_close(dev);
        router_source_gone(ctx - s_ifaces);
        ctx->used = false;
        break;
    case HID_HOST_INTERFACE_EVENT_TRANSFER_ERROR:
        ESP_LOGE(TAG_USB, "Transfer error: addr %u if %u", ctx->params.addr, ctx->params.iface_num);
        break;
    default:
        break;
    }
}

// Control requests block, so interfaces are opened from another task.
static void driver_event_cb(hid_host_device_handle_t dev, const hid_host_driver_event_t event, void *arg)
{
    if (event == HID_HOST_DRIVER_EVENT_CONNECTED) {
        xQueueSend(s_new_ifaces, &dev, 0);
    }
}

static void open_iface(hid_host_device_handle_t dev)
{
    hid_host_dev_params_t params;
    hid_host_dev_info_t info;
    if (hid_host_device_get_params(dev, &params) != ESP_OK || hid_host_get_device_info(dev, &info) != ESP_OK) {
        return;
    }
    char product[HID_STR_DESC_MAX_LENGTH + 1] = {0};
    for (int i = 0; i < HID_STR_DESC_MAX_LENGTH && info.iProduct[i]; i++) {
        product[i] = info.iProduct[i] < 0x80 ? (char)info.iProduct[i] : '?';
    }
    ESP_LOGI(TAG_USB, "Interface: addr %u VID %04x PID %04x \"%s\" if %u subclass %u proto %u",
             params.addr, info.VID, info.PID, product, params.iface_num, params.sub_class, params.proto);

    // The ESP32-S3 has only 8 USB channels; interfaces without a boot protocol (HID++) stay closed.
    if (params.proto == HID_PROTOCOL_NONE) {
        ESP_LOGI(TAG_USB, "  ignored (vendor)");
        return;
    }

    iface_ctx_t *ctx = NULL;
    for (int i = 0; i < ROUTER_MAX_SOURCES && !ctx; i++) {
        if (!s_ifaces[i].used) {
            ctx = &s_ifaces[i];
        }
    }
    if (!ctx) {
        ESP_LOGE(TAG_USB, "  too many interfaces");
        return;
    }
    memset(ctx, 0, sizeof(*ctx));
    ctx->params = params;
    ctx->used = true;

    const hid_host_device_config_t cfg = {.callback = iface_event_cb, .callback_arg = ctx};
    esp_err_t err = hid_host_device_open(dev, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG_USB, "  cannot open: %s", esp_err_to_name(err));
        ctx->used = false;
        return;
    }
    size_t len = 0;
    const uint8_t *desc = hid_host_get_report_descriptor(dev, &len);
    if (!desc) {
        ESP_LOGE(TAG_USB, "  report descriptor unavailable");
        hid_host_device_close(dev);
        return;
    }
    hid_parse_descriptor(desc, len, &ctx->layout);
    ESP_LOGI(TAG_USB, "  descriptor %u bytes, %u fields", (unsigned)len, ctx->layout.num_fields);
    // Report only on change. Optional in the HID spec, so an error does not matter.
    hid_class_request_set_idle(dev, 0, 0);
    err = hid_host_device_start(dev);
    ESP_LOGI(TAG_USB, "  start: %s", esp_err_to_name(err));
}

static void open_task(void *arg)
{
    hid_host_device_handle_t dev;
    int last_count = -1;
    while (true) {
        if (xQueueReceive(s_new_ifaces, &dev, pdMS_TO_TICKS(1000))) {
            open_iface(dev);
        }
        usb_host_lib_info_t info;
        if (usb_host_lib_info(&info) == ESP_OK && info.num_devices != last_count) {
            last_count = info.num_devices;
            ESP_LOGI(TAG_USB, "USB devices on the bus: %d", last_count);
        }
    }
}

static void usb_lib_task(void *arg)
{
    const usb_host_config_t cfg = {.intr_flags = ESP_INTR_FLAG_LEVEL1};
    ESP_ERROR_CHECK(usb_host_install(&cfg));
    xTaskNotifyGive((TaskHandle_t)arg);
    while (true) {
        uint32_t flags;
        usb_host_lib_handle_events(portMAX_DELAY, &flags);
    }
}

void usb_input_start(void)
{
    s_new_ifaces = xQueueCreate(16, sizeof(hid_host_device_handle_t));
    assert(s_new_ifaces);

    xTaskCreatePinnedToCore(usb_lib_task, "usb_lib", 4096, xTaskGetCurrentTaskHandle(), 10, NULL, 0);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    const hid_host_driver_config_t cfg = {
        .create_background_task = true,
        .task_priority = 9,
        .stack_size = 8192, // the pairing PIN is processed in this task
        .core_id = 0,
        .callback = driver_event_cb,
    };
    ESP_ERROR_CHECK(hid_host_install(&cfg));
    xTaskCreate(open_task, "usb_open", 4096, NULL, 5, NULL);
    ESP_LOGI(TAG_USB, "USB Host started, waiting for the hub and receivers");
}

bool usb_input_ok(void)
{
    int receivers = 0;
    for (int i = 0; i < ROUTER_MAX_SOURCES; i++) {
        bool first = s_ifaces[i].used;
        for (int j = 0; j < i; j++) {
            first = first && !(s_ifaces[j].used && s_ifaces[j].params.addr == s_ifaces[i].params.addr);
        }
        receivers += first;
    }
    return receivers >= EXPECTED_RECEIVERS;
}
