// USB Host: enumeration through the hub, opening HID interfaces and reading reports.
#include <assert.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "usb/hid_host.h"
#include "usb/usb_host.h"
#include "battery.h"
#include "config.h"
#include "hid_parser.h"
#include "router.h"
#include "usb_input.h"

static const char *TAG_USB = "USBH";

typedef struct {
    bool used;
    // open_iface still works on the device. A disconnect meanwhile only sets gone, and
    // open_iface closes the device once it is done (s_ctx_lock).
    bool opening, gone;
    hid_host_dev_params_t params;
    hid_layout_t layout;
    int errors; // transfer errors since the last good report
    bool battery_rx; // an input interface of the receiver whose battery is read
} iface_ctx_t;

// What the HID driver task hands over to input_task.
typedef enum {
    MSG_REPORT,
    MSG_RELEASE, // forget what this interface holds down
    MSG_GONE,    // interface closed
} msg_kind_t;

typedef struct {
    uint8_t src;
    uint8_t kind;
    uint8_t len;
    uint8_t data[64];
} usb_msg_t;

#define MAX_TRANSFER_ERRORS 5

static iface_ctx_t s_ifaces[ROUTER_MAX_SOURCES];
static portMUX_TYPE s_ctx_lock = portMUX_INITIALIZER_UNLOCKED;
static QueueHandle_t s_new_ifaces;
static QueueHandle_t s_msgs;
static volatile uint32_t s_dropped;
static volatile uint32_t s_reports[ROUTER_MAX_SOURCES]; // for the health log

static void post(iface_ctx_t *ctx, msg_kind_t kind)
{
    const usb_msg_t msg = {.src = ctx - s_ifaces, .kind = kind};
    xQueueSend(s_msgs, &msg, portMAX_DELAY); // must not be lost: it releases keys
}

// In the HID driver task: the device is closed here, unless open_iface still uses it.
static void close_from_driver(hid_host_device_handle_t dev, iface_ctx_t *ctx)
{
    portENTER_CRITICAL(&s_ctx_lock);
    const bool opening = ctx->opening, closed = ctx->gone;
    ctx->gone = true;
    portEXIT_CRITICAL(&s_ctx_lock);
    if (!opening && !closed) {
        hid_host_device_close(dev);
        post(ctx, MSG_GONE);
    }
}

// The HID driver stops reading after a transfer error, so the receiver would go silent.
static void restart(hid_host_device_handle_t dev, iface_ctx_t *ctx)
{
    post(ctx, MSG_RELEASE);
    if (++ctx->errors > MAX_TRANSFER_ERRORS) {
        // Closed, so the LED shows the receiver as missing.
        ESP_LOGE(TAG_USB, "  giving up on addr %u if %u; replug the receiver", ctx->params.addr, ctx->params.iface_num);
        close_from_driver(dev, ctx);
        return;
    }
    hid_host_device_stop(dev);
    const esp_err_t err = hid_host_device_start(dev);
    ESP_LOGW(TAG_USB, "  restarted: %s", esp_err_to_name(err));
}

// Runs in the HID driver task, which asks for the next report only after this returns.
// Kept short (see esp-idf issue #14996): reports are copied and decoded in input_task.
static void iface_event_cb(hid_host_device_handle_t dev, const hid_host_interface_event_t event, void *arg)
{
    iface_ctx_t *ctx = arg;
    switch (event) {
    case HID_HOST_INTERFACE_EVENT_INPUT_REPORT: {
        s_reports[ctx - s_ifaces]++;
        usb_msg_t msg = {.src = ctx - s_ifaces, .kind = MSG_REPORT};
        size_t len = 0;
        if (hid_host_device_get_raw_input_report_data(dev, msg.data, sizeof(msg.data), &len) == ESP_OK) {
            msg.len = len;
            ctx->errors = 0;
            if (xQueueSend(s_msgs, &msg, 0) != pdTRUE) {
                s_dropped++;
            }
        }
        break;
    }
    case HID_HOST_INTERFACE_EVENT_DISCONNECTED:
        ESP_LOGW(TAG_USB, "Disconnected: addr %u if %u", ctx->params.addr, ctx->params.iface_num);
        close_from_driver(dev, ctx);
        break;
    case HID_HOST_INTERFACE_EVENT_TRANSFER_ERROR:
        ESP_LOGE(TAG_USB, "Transfer error: addr %u if %u", ctx->params.addr, ctx->params.iface_num);
        restart(dev, ctx);
        break;
    default:
        break;
    }
}

// Decodes reports and feeds the router, in arrival order, outside the USB driver.
static void input_task(void *arg)
{
    usb_msg_t msg;
    while (true) {
        xQueueReceive(s_msgs, &msg, portMAX_DELAY);
        iface_ctx_t *ctx = &s_ifaces[msg.src];
        hid_input_t input;
        switch (msg.kind) {
        case MSG_REPORT:
            if (hid_decode_report(&ctx->layout, msg.data, msg.len, &input)) {
                if (ctx->battery_rx) {
                    battery_device_active();
                }
                router_input(msg.src, &input);
            }
            break;
        case MSG_RELEASE:
            router_source_gone(msg.src);
            break;
        case MSG_GONE:
            router_source_gone(msg.src);
            ctx->used = false; // only now may open_task reuse it
            break;
        }
        if (s_dropped) {
            ESP_LOGW(TAG_USB, "%u USB reports dropped (queue full)", (unsigned)s_dropped);
            s_dropped = 0;
        }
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

    // The ESP32-S3 has only 8 USB channels, so vendor interfaces (HID++) stay closed. The mouse
    // receiver's keyboard interface and its HID++ interface go to the battery module, which
    // shares one channel between them.
    const bool battery_rx = info.VID == LOGITECH_VID && info.PID == BATTERY_RECEIVER_PID;
    if (battery_rx && params.proto == HID_PROTOCOL_KEYBOARD) {
        ESP_LOGI(TAG_USB, "  read by the battery module");
        battery_receiver_found(params.addr, params.iface_num);
        return;
    }
    if (params.proto == HID_PROTOCOL_NONE) {
        if (battery_rx) {
            battery_hidpp_found(params.addr, params.iface_num);
        }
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
    ctx->battery_rx = battery_rx;
    ctx->opening = true;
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
    if (desc) {
        hid_parse_descriptor(desc, len, &ctx->layout);
        ESP_LOGI(TAG_USB, "  descriptor %u bytes, %u fields", (unsigned)len, ctx->layout.num_fields);
        // Report only on change. Optional in the HID spec, so an error does not matter.
        hid_class_request_set_idle(dev, 0, 0);
        err = hid_host_device_start(dev);
        ESP_LOGI(TAG_USB, "  start: %s", esp_err_to_name(err));
    } else {
        ESP_LOGE(TAG_USB, "  report descriptor unavailable");
        err = ESP_FAIL;
    }

    portENTER_CRITICAL(&s_ctx_lock);
    ctx->opening = false;
    const bool gone = ctx->gone;
    ctx->gone = gone || err != ESP_OK; // from now on the driver task does not close it
    portEXIT_CRITICAL(&s_ctx_lock);
    if (gone || err != ESP_OK) {
        // Not reading (for example no USB channel left), or unplugged meanwhile. The slot is
        // freed by input_task, after any report already queued for it.
        if (gone) {
            ESP_LOGW(TAG_USB, "  unplugged while opening");
        }
        hid_host_device_close(dev);
        post(ctx, MSG_GONE);
    }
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
    s_msgs = xQueueCreate(128, sizeof(usb_msg_t));
    assert(s_new_ifaces && s_msgs);
    // Same priority as the HID driver task; the pairing PIN is processed here.
    xTaskCreate(input_task, "usb_input", 8192, NULL, 9, NULL);

    xTaskCreatePinnedToCore(usb_lib_task, "usb_lib", 4096, xTaskGetCurrentTaskHandle(), 10, NULL, 0);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    battery_start(); // a USB Host client: needs the library installed

    const hid_host_driver_config_t cfg = {
        .create_background_task = true,
        .task_priority = 9,
        .stack_size = 4096,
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

void usb_input_log_health(void)
{
    static uint32_t last[ROUTER_MAX_SOURCES];
    char line[200];
    size_t n = 0;
    for (int i = 0; i < ROUTER_MAX_SOURCES; i++) {
        const uint32_t now = s_reports[i];
        if (s_ifaces[i].used) {
            // snprintf returns the length it wanted: once the line is full, n stays at its end.
            const int w = snprintf(line + n, sizeof(line) - n, " a%u.if%u=%u", s_ifaces[i].params.addr,
                                   s_ifaces[i].params.iface_num, (unsigned)(now - last[i]));
            if (w >= 0) {
                n = n + w < sizeof(line) ? n + w : sizeof(line) - 1;
            }
        }
        last[i] = now;
    }
    ESP_LOGI(TAG_USB, "health: reports/10s%s, queue %u", n ? line : " none",
             (unsigned)uxQueueMessagesWaiting(s_msgs));
}
