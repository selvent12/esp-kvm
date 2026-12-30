// USB Host: enumeration through the hub, opening HID interfaces and reading reports.
#include <assert.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "usb/hid_host.h"
#include "usb/usb_host.h"
#include "battery.h"
#include "config.h"
#include "health.h"
#include "hid_parser.h"
#include "router.h"
#include "usb_input.h"

static const char *TAG_USB = "USBH";

typedef struct {
    volatile bool used;
    // open_iface still works on the device. A disconnect meanwhile only sets gone, and
    // open_iface closes the device once it is done (s_ctx_lock).
    volatile bool opening, gone;
    hid_host_dev_params_t params;
    hid_layout_t layout;
    bool battery_rx; // an input interface of the receiver whose battery is read
    volatile bool lost; // a keyboard report was dropped: what it holds down is unknown

    // Used in hid_task, after open_iface has set them.
    hid_host_device_handle_t dev;
    bool stopped;          // between stopping and starting the reading again
    bool failed;           // the transfer ended with an error
    bool worked;           // has sent reports
    volatile int errors;   // since it last worked
    int64_t failing_since;
    int64_t last_us;       // last report, or last start
    int64_t retry_at;
    int64_t refreshed_at;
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

// A silent interface is started again this often. With nothing typed or moved, a transfer that
// will never finish (esp-idf issue #14996) looks the same as an idle one.
#define REFRESH_US (5 * 1000 * 1000)
#define REVIVED_US (30 * 1000)            // a report this soon after that: it had been stuck
#define RETRY_MAX_MS 1000
#define FAILING_RESTART_US (15 * 1000 * 1000)
#define ERRORS_SHOWN 3 // from here on the LED shows the receiver as missing

static iface_ctx_t s_ifaces[ROUTER_MAX_SOURCES];
static portMUX_TYPE s_ctx_lock = portMUX_INITIALIZER_UNLOCKED;
static QueueHandle_t s_new_ifaces;
static QueueHandle_t s_msgs;
static volatile uint32_t s_dropped;
static volatile uint32_t s_reports[ROUTER_MAX_SOURCES]; // for the health log
static volatile uint32_t s_errors, s_revived;            // for the health log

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

static uint32_t iface_id(const iface_ctx_t *ctx)
{
    return ctx->params.addr << 8 | ctx->params.iface_num;
}

static void on_error(iface_ctx_t *ctx, int64_t now)
{
    s_errors++;
    if (ctx->errors++ == 0) {
        ctx->failing_since = now;
        post(ctx, MSG_RELEASE);
        health_record(INCIDENT_USB_ERROR, iface_id(ctx));
    }
}

static void stop_reading(iface_ctx_t *ctx, int64_t start_at)
{
    hid_host_device_stop(ctx->dev);
    ctx->stopped = true;
    ctx->retry_at = start_at;
}

static int64_t retry_delay_us(const iface_ctx_t *ctx)
{
    const int ms = ctx->errors < 7 ? 10 << ctx->errors : RETRY_MAX_MS;
    return (ms < RETRY_MAX_MS ? ms : RETRY_MAX_MS) * 1000;
}

// Keeps one interface reading: after an error, after the driver could not ask for the next
// report (it does not say so), and after a transfer got stuck in the USB controller. Stopping
// and starting take two steps, because the driver must see the cancelled transfer in between.
static void service_iface(iface_ctx_t *ctx, int64_t now)
{
    if (ctx->stopped) {
        if (now < ctx->retry_at) {
            return;
        }
        const esp_err_t err = hid_host_device_start(ctx->dev);
        if (err != ESP_OK) {
            on_error(ctx, now);
            stop_reading(ctx, now + retry_delay_us(ctx));
            return;
        }
        ctx->refreshed_at = ctx->failed || ctx->errors ? 0 : now;
        ctx->stopped = ctx->failed = false;
        ctx->last_us = now;
    } else if (ctx->failed) {
        stop_reading(ctx, now + retry_delay_us(ctx));
    } else if (now - ctx->last_us > REFRESH_US) {
        ctx->errors = 0; // silent, but without errors
        stop_reading(ctx, now);
    }
    if (ctx->errors && ctx->worked && now - ctx->failing_since > FAILING_RESTART_US) {
        health_restart(RESTART_USB); // only once: after it, worked is false until a report comes
    }
}

// Runs the HID driver, so its callbacks and service_iface never overlap.
static void hid_task(void *arg)
{
    health_watch_task();
    while (true) {
        health_alive();
        hid_host_handle_events(pdMS_TO_TICKS(20));
        const int64_t now = esp_timer_get_time();
        for (int i = 0; i < ROUTER_MAX_SOURCES; i++) {
            iface_ctx_t *ctx = &s_ifaces[i];
            if (ctx->used && !ctx->opening && !ctx->gone) {
                service_iface(ctx, now);
            }
        }
    }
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
            const int64_t now = esp_timer_get_time();
            if (ctx->refreshed_at && now - ctx->refreshed_at < REVIVED_US) {
                s_revived++;
                health_record(INCIDENT_USB_REVIVED, iface_id(ctx));
            }
            ctx->refreshed_at = 0;
            ctx->last_us = now;
            ctx->worked = true;
            msg.len = len;
            ctx->errors = 0;
            if (xQueueSend(s_msgs, &msg, 0) != pdTRUE) {
                s_dropped++;
                ctx->lost = ctx->params.proto == HID_PROTOCOL_KEYBOARD;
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
        ctx->failed = true; // hid_task starts it again
        on_error(ctx, esp_timer_get_time());
        break;
    default:
        break;
    }
}

// Decodes reports and feeds the router, in arrival order, outside the USB driver.
static void input_task(void *arg)
{
    usb_msg_t msg;
    health_watch_task();
    while (true) {
        health_alive();
        if (!xQueueReceive(s_msgs, &msg, pdMS_TO_TICKS(1000))) {
            continue;
        }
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
        for (int i = 0; i < ROUTER_MAX_SOURCES && uxQueueMessagesWaiting(s_msgs) == 0; i++) {
            if (s_ifaces[i].lost) { // it may have been a release: better no key than a stuck one
                s_ifaces[i].lost = false;
                router_source_gone(i);
            }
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
    ctx->dev = dev;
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
    for (int i = 0; i < 3 && !desc && !ctx->gone; i++) { // giving up means dead until replugged
        vTaskDelay(pdMS_TO_TICKS(100));
        desc = hid_host_get_report_descriptor(dev, &len);
    }
    if (desc) {
        hid_parse_descriptor(desc, len, &ctx->layout);
        ESP_LOGI(TAG_USB, "  descriptor %u bytes, %u fields", (unsigned)len, ctx->layout.num_fields);
        // Report only on change. Optional in the HID spec, so an error does not matter.
        hid_class_request_set_idle(dev, 0, 0);
        err = hid_host_device_start(dev);
        ctx->last_us = esp_timer_get_time();
        ESP_LOGI(TAG_USB, "  start: %s", esp_err_to_name(err));
        if (err != ESP_OK) {
            ctx->failed = true; // hid_task tries again
            err = ESP_OK;
        }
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
    health_watch_task();
    while (true) {
        health_alive();
        uint32_t flags;
        usb_host_lib_handle_events(pdMS_TO_TICKS(1000), &flags);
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
        .create_background_task = false, // hid_task
        .callback = driver_event_cb,
    };
    ESP_ERROR_CHECK(hid_host_install(&cfg));
    // Same core as hid_task and above it: when a receiver leaves while open_iface waits for its
    // reply, open_iface must be done with the driver's device before hid_task frees it.
    xTaskCreatePinnedToCore(open_task, "usb_open", 4096, NULL, 10, NULL, 0);
    xTaskCreatePinnedToCore(hid_task, "usb_hid", 5120, NULL, 9, NULL, 0);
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
        if (s_ifaces[i].used && s_ifaces[i].errors >= ERRORS_SHOWN) {
            return false;
        }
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
    ESP_LOGI(TAG_USB, "health: reports/10s%s, queue %u, errors %u, revived %u", n ? line : " none",
             (unsigned)uxQueueMessagesWaiting(s_msgs), (unsigned)s_errors, (unsigned)s_revived);
}
