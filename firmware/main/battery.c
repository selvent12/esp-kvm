// Battery level of the mouse, asked over Logitech HID++ 2.0 through its receiver.
//
// The hub and both receivers use all 8 USB channels of the ESP32-S3. The mouse receiver's
// keyboard interface carries nothing, but it must be read or the mouse stops (measured), so
// this module reads it with its own USB Host client. Once an hour, while the mouse is awake,
// it releases that interface for a moment, claims the HID++ interface with the freed
// channel, asks for the battery level, then goes back to reading the keyboard interface.
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "usb/usb_helpers.h"
#include "usb/usb_host.h"
#include "battery.h"
#include "health.h"
#include "hid_gatt.h"

static const char *TAG = "BATT";

#define REPORT_SHORT 0x10 // 7 bytes; replies may also come as long reports (0x11, 20 bytes)
#define DEVICE_INDEX 1    // the first (only) device paired with the receiver
#define SW_ID 0x0B        // tags our requests; notifications carry 0
#define ERR_HIDPP20 0xFF
#define ERR_HIDPP10 0x8F

#define FEATURE_ROOT_INDEX 0
#define FEAT_BATTERY_STATUS 0x1000
#define FEAT_BATTERY_VOLTAGE 0x1001
#define FEAT_UNIFIED_BATTERY 0x1004

#define MS 1000LL
#define REPLY_TIMEOUT_MS 200 // the mouse answers within about 10 ms
#define FIRST_QUERY_US (10 * 1000 * MS)
#define QUERY_EVERY_US (60 * 60 * 1000 * MS)
#define RETRY_US (5 * 1000 * MS)    // the mouse was asleep: try again at its next movement
#define RETRY_MAX_US (5 * 60 * 1000 * MS) // doubles up to this: each try stops reading the keyboard interface
#define REFRESH_US (5 * 1000 * MS)  // see refresh()
#define ACTIVE_US (2 * 1000 * MS)   // the mouse counts as awake this long after a report
#define REOPEN_US (1000 * MS)
#define OPEN_GIVE_UP_US (10 * 1000 * MS) // the receiver left before it could be opened
#define REREAD_US (100 * MS)             // retry reading the keyboard interface after an error
#define XFER_SIZE 64                     // bytes allocated for each transfer

typedef struct {
    uint8_t len;
    uint8_t d[20];
} hidpp_msg_t;

typedef struct {
    uint8_t iface, ep;
    uint16_t mps;
    usb_transfer_t *xfer;
    volatile bool busy;       // a transfer is in flight
    volatile bool need_clear; // the last transfer failed: the endpoint is halted
    bool claimed, on;         // on: keep reading
    int64_t retry_at;
} pipe_t;

// Sent by the usb_open task; only battery_task opens and closes the receiver.
typedef struct {
    bool hidpp; // false: the receiver and its keyboard interface; true: its HID++ interface
    uint8_t addr, iface;
} found_t;

static usb_host_client_handle_t s_client;
static usb_device_handle_t s_dev;
static uint8_t s_addr, s_kb_iface = 0xFF, s_pp_iface = 0xFF; // receiver waiting to be opened
static uint8_t s_early_addr, s_early_pp_iface = 0xFF;          // HID++ found before the keyboard interface
static int64_t s_open_until;
static volatile bool s_gone; // the receiver left, or closing it has not finished yet
static pipe_t s_kb, s_pp;
static usb_transfer_t *s_ctrl;
static volatile bool s_ctrl_busy; // cleared only by ctrl_done: the buffer is the controller's until then
static QueueHandle_t s_msgs, s_found;

static volatile int s_percent = -1;
static volatile uint32_t s_active_ms; // 32 bits: written by another task in one step
static volatile bool s_active_seen;
static int64_t s_next_query, s_retry_us = RETRY_US, s_refresh_at;
static uint8_t s_feat_index; // index of the battery feature in the mouse, 0 = not found yet
static uint16_t s_feat_id;
static bool s_unsupported;

// ---------------------------------------------------------------- battery level

typedef struct {
    uint16_t mv;
    uint8_t percent;
} curve_t;

// Approximate discharge curves, for mice that only report a voltage.
static const curve_t LI_ION[] = {{4100, 100}, {3900, 75}, {3750, 50}, {3650, 25}, {3500, 5}, {3400, 0}};
static const curve_t AA[] = {{1500, 100}, {1400, 75}, {1300, 50}, {1200, 25}, {1100, 5}, {1000, 0}};

static int from_voltage(uint16_t mv)
{
    const curve_t *c = mv > 2500 ? LI_ION : AA;
    if (mv >= c[0].mv) {
        return 100;
    }
    for (int i = 1; i < 6; i++) {
        if (mv >= c[i].mv) {
            return c[i].percent + (mv - c[i].mv) * (c[i - 1].percent - c[i].percent) / (c[i - 1].mv - c[i].mv);
        }
    }
    return 0;
}

static void set_percent(int percent)
{
    percent = percent < 0 ? 0 : percent > 100 ? 100 : percent;
    if (percent != s_percent) {
        ESP_LOGI(TAG, "Mouse battery: %d%%", percent);
    }
    s_percent = percent;
    hid_gatt_set_battery(percent);
}

static void parse_battery(const uint8_t *p)
{
    switch (s_feat_id) {
    case FEAT_UNIFIED_BATTERY: {
        int percent = p[0];
        if (percent == 0 && p[1]) { // no exact percentage: level flags full/good/low/critical
            percent = p[1] & 8 ? 90 : p[1] & 4 ? 50 : p[1] & 2 ? 20 : 5;
        }
        set_percent(percent);
        break;
    }
    case FEAT_BATTERY_STATUS:
        set_percent(p[0]);
        break;
    case FEAT_BATTERY_VOLTAGE: {
        const uint16_t mv = p[0] << 8 | p[1];
        ESP_LOGI(TAG, "Mouse battery voltage: %u mV", mv);
        set_percent(from_voltage(mv));
        break;
    }
    }
}

// ---------------------------------------------------------------- USB plumbing
// Everything below runs in battery_task; transfer callbacks run inside pump().

static void pump(int ms)
{
    usb_host_client_handle_events(s_client, pdMS_TO_TICKS(ms));
}

static void in_done(usb_transfer_t *xfer)
{
    pipe_t *p = xfer->context;
    if (xfer->status != USB_TRANSFER_STATUS_COMPLETED && xfer->status != USB_TRANSFER_STATUS_CANCELED
            && xfer->status != USB_TRANSFER_STATUS_NO_DEVICE) {
        p->need_clear = true; // error, stall or overflow: the pipe is halted until cleared
    }
    if (xfer->status == USB_TRANSFER_STATUS_COMPLETED) {
        if (p == &s_pp && xfer->actual_num_bytes >= 7) {
            hidpp_msg_t m = {.len = xfer->actual_num_bytes > sizeof(m.d) ? sizeof(m.d) : xfer->actual_num_bytes};
            memcpy(m.d, xfer->data_buffer, m.len);
            xQueueSend(s_msgs, &m, 0);
        }
        if (p->on && usb_host_transfer_submit(xfer) == ESP_OK) {
            return;
        }
    }
    p->busy = false;
}

static bool start_reading(pipe_t *p)
{
    if (p->busy) {
        p->on = true; // still in flight: in_done goes on, or battery_task starts it again
        return true;
    }
    if (p->need_clear) {
        usb_host_endpoint_halt(s_dev, p->ep); // no effect if the error halted it already
        usb_host_endpoint_flush(s_dev, p->ep);
        if (usb_host_endpoint_clear(s_dev, p->ep) != ESP_OK) {
            return false; // tried again later
        }
        p->need_clear = false;
    }
    p->xfer->device_handle = s_dev;
    p->xfer->bEndpointAddress = p->ep;
    p->xfer->callback = in_done;
    p->xfer->context = p;
    p->xfer->num_bytes = p->mps;
    p->xfer->timeout_ms = 0;
    p->on = true;
    p->busy = true; // before submitting: in_done clears it
    if (usb_host_transfer_submit(p->xfer) != ESP_OK) {
        p->busy = false;
        p->need_clear = true;
    }
    return p->busy;
}

static void stop_reading(pipe_t *p)
{
    p->on = false;
    if (p->busy) {
        usb_host_endpoint_halt(s_dev, p->ep);
        usb_host_endpoint_flush(s_dev, p->ep);
        for (int i = 0; i < 50 && p->busy; i++) {
            pump(2); // delivers the cancelled transfer
        }
        usb_host_endpoint_clear(s_dev, p->ep);
    }
}

static bool claim(pipe_t *p)
{
    if (!p->claimed) {
        p->claimed = usb_host_interface_claim(s_client, s_dev, p->iface, 0) == ESP_OK;
    }
    return p->claimed && start_reading(p);
}

// false: still claimed (a transfer did not finish in time)
static bool release(pipe_t *p)
{
    stop_reading(p);
    for (int i = 0; i < 10 && p->claimed; i++) {
        if (usb_host_interface_release(s_client, s_dev, p->iface) == ESP_OK) {
            p->claimed = false;
        } else {
            pump(5);
        }
    }
    return !p->claimed;
}

static bool find_in_endpoint(const usb_config_desc_t *cfg, pipe_t *p)
{
    int offset = 0;
    const usb_intf_desc_t *intf = usb_parse_interface_descriptor(cfg, p->iface, 0, &offset);
    for (int i = 0; intf && i < intf->bNumEndpoints; i++) {
        int ep_offset = offset;
        const usb_ep_desc_t *ep = usb_parse_endpoint_descriptor_by_index(intf, i, cfg->wTotalLength, &ep_offset);
        if (ep && (ep->bEndpointAddress & 0x80) && (ep->bmAttributes & 0x03) == USB_BM_ATTRIBUTES_XFER_INT) {
            p->ep = ep->bEndpointAddress;
            p->mps = ep->wMaxPacketSize & 0x7FF;
            return p->mps > 0 && p->mps <= XFER_SIZE; // one packet must fit in the transfer buffer
        }
    }
    return false;
}

static void reset_pipe(pipe_t *p)
{
    p->claimed = p->on = p->busy = p->need_clear = false;
    p->retry_at = 0;
}

// false: not closed yet (a transfer or a claim is still pending). s_dev stays, so the handle
// is not lost, and s_gone makes battery_task try again.
static bool close_device(void)
{
    if (s_dev) {
        for (int i = 0; i < 100 && s_ctrl_busy; i++) {
            pump(10); // a HID++ request ends within REPLY_TIMEOUT_MS, even with the device gone
        }
        release(&s_pp);
        release(&s_kb);
        esp_err_t err = s_ctrl_busy ? ESP_ERR_INVALID_STATE : ESP_FAIL;
        for (int i = 0; i < 10 && err != ESP_OK && !s_ctrl_busy; i++) {
            if ((err = usb_host_device_close(s_client, s_dev)) != ESP_OK) {
                pump(10);
            }
        }
        ESP_LOGI(TAG, "Receiver closed: %s", esp_err_to_name(err));
        if (err != ESP_OK) {
            s_gone = true;
            return false;
        }
        s_dev = NULL;
        reset_pipe(&s_kb); // a closed device has nothing claimed or in flight
        reset_pipe(&s_pp);
    }
    s_gone = false;
    s_percent = -1;
    return true;
}

static bool open_device(void)
{
    const usb_config_desc_t *cfg;
    if (usb_host_device_open(s_client, s_addr, &s_dev) != ESP_OK) {
        s_dev = NULL;
        return false;
    }
    s_kb.iface = s_kb_iface;
    s_pp.iface = s_pp_iface;
    if (usb_host_get_active_config_descriptor(s_dev, &cfg) != ESP_OK
            || !find_in_endpoint(cfg, &s_kb) || !find_in_endpoint(cfg, &s_pp) || !claim(&s_kb)) {
        ESP_LOGE(TAG, "Cannot read the receiver's keyboard interface");
        close_device();
        return false;
    }
    s_feat_index = 0;
    s_unsupported = false;
    s_next_query = esp_timer_get_time() + FIRST_QUERY_US;
    s_retry_us = RETRY_US;
    ESP_LOGI(TAG, "Receiver at addr %u: reading if %u, HID++ on if %u", s_addr, s_kb.iface, s_pp.iface);
    return true;
}

static void ctrl_done(usb_transfer_t *xfer)
{
    s_ctrl_busy = false;
}

// ---------------------------------------------------------------- HID++ requests

static void handle_unsolicited(const hidpp_msg_t *m)
{
    if (s_feat_index && m->d[2] == s_feat_index && (m->d[3] & 0x0F) == 0) {
        parse_battery(&m->d[4]); // the mouse reported a change by itself
    }
}

// Sends one request and waits for its reply. params: 3 bytes in, up to 16 bytes out.
static bool request(uint8_t feat_index, uint8_t func, uint8_t *params)
{
    if (s_ctrl_busy) {
        return false; // the previous request has not finished
    }
    const uint8_t tag = func << 4 | SW_ID;
    const uint8_t out[7] = {REPORT_SHORT, DEVICE_INDEX, feat_index, tag, params[0], params[1], params[2]};
    usb_setup_packet_t *setup = (usb_setup_packet_t *)s_ctrl->data_buffer;
    setup->bmRequestType = USB_BM_REQUEST_TYPE_DIR_OUT | USB_BM_REQUEST_TYPE_TYPE_CLASS | USB_BM_REQUEST_TYPE_RECIP_INTERFACE;
    setup->bRequest = 0x09; // SET_REPORT
    setup->wValue = 0x0200 | REPORT_SHORT; // output report
    setup->wIndex = s_pp.iface;
    setup->wLength = sizeof(out);
    memcpy(s_ctrl->data_buffer + USB_SETUP_PACKET_SIZE, out, sizeof(out));
    s_ctrl->num_bytes = USB_SETUP_PACKET_SIZE + sizeof(out);
    s_ctrl->device_handle = s_dev;
    s_ctrl->bEndpointAddress = 0;
    s_ctrl->callback = ctrl_done;
    s_ctrl->timeout_ms = REPLY_TIMEOUT_MS;
    s_ctrl_busy = true;
    if (usb_host_transfer_submit_control(s_client, s_ctrl) != ESP_OK) {
        s_ctrl_busy = false;
        return false;
    }
    const int64_t until = esp_timer_get_time() + REPLY_TIMEOUT_MS * MS;
    while (s_ctrl_busy && esp_timer_get_time() < until) {
        pump(2);
    }
    if (s_ctrl_busy || s_ctrl->status != USB_TRANSFER_STATUS_COMPLETED) {
        return false;
    }
    hidpp_msg_t m;
    while (esp_timer_get_time() < until) {
        pump(2);
        while (xQueueReceive(s_msgs, &m, 0)) {
            if (m.d[1] != DEVICE_INDEX) {
                continue;
            }
            if (m.d[2] == feat_index && m.d[3] == tag) {
                memcpy(params, &m.d[4], m.len - 4);
                return true;
            }
            if ((m.d[2] == ERR_HIDPP20 || m.d[2] == ERR_HIDPP10) && m.d[3] == feat_index && m.d[4] == tag) {
                return false; // usually: the mouse is asleep
            }
            handle_unsolicited(&m);
        }
    }
    return false;
}

static bool find_feature(void)
{
    static const uint16_t wanted[] = {FEAT_UNIFIED_BATTERY, FEAT_BATTERY_STATUS, FEAT_BATTERY_VOLTAGE};
    for (int i = 0; i < 3; i++) {
        uint8_t p[16] = {wanted[i] >> 8, wanted[i] & 0xFF, 0};
        if (!request(FEATURE_ROOT_INDEX, 0, p)) {
            return false; // no answer: try again later
        }
        if (p[0]) {
            s_feat_index = p[0];
            s_feat_id = wanted[i];
            ESP_LOGI(TAG, "Mouse battery feature 0x%04x", s_feat_id);
            return true;
        }
    }
    ESP_LOGW(TAG, "The mouse does not report its battery");
    s_unsupported = true;
    return false;
}

static bool query(void)
{
    if (!s_feat_index && !find_feature()) {
        return false;
    }
    uint8_t p[16] = {0};
    if (!request(s_feat_index, s_feat_id == FEAT_UNIFIED_BATTERY ? 1 : 0, p)) {
        return false;
    }
    parse_battery(p);
    return true;
}

// The keyboard interface lends its USB channel to HID++ for a moment.
static uint32_t s_sessions, s_sessions_ok;

static bool session(void)
{
    s_sessions++;
    const int64_t start = esp_timer_get_time();
    if (s_ctrl_busy) {
        return false;
    }
    bool ok = false;
    if (release(&s_kb) && claim(&s_pp)) {
        xQueueReset(s_msgs);
        ok = query();
    }
    release(&s_pp);
    // If this fails (another USB device took the channel), battery_task keeps trying.
    if (!claim(&s_kb)) {
        ESP_LOGE(TAG, "Cannot read the receiver's keyboard interface again");
    }
    s_sessions_ok += ok;
    ESP_LOGI(TAG, "Battery check: %s, %lld ms", ok ? "ok" : "no answer", (esp_timer_get_time() - start) / MS);
    return ok;
}

// This interface is always silent, so a transfer that will never finish looks like a normal one.
// Starting it again now and then keeps the mouse going; if the USB controller does not react
// at all, this never returns and the watchdog restarts the board.
static void refresh(void)
{
    stop_reading(&s_kb);
    start_reading(&s_kb);
}

// ---------------------------------------------------------------- task

static void client_event(const usb_host_client_event_msg_t *msg, void *arg)
{
    if (msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE && msg->dev_gone.dev_hdl == s_dev) {
        s_gone = true;
    }
}

static void handle_found(const found_t *f)
{
    if (!f->hidpp) {
        if (s_dev) {
            close_device(); // a new receiver, or the same one replugged; retried if it fails
        }
        s_addr = f->addr;
        s_kb_iface = f->iface;
        s_pp_iface = s_early_pp_iface != 0xFF && s_early_addr == f->addr ? s_early_pp_iface : 0xFF;
        s_early_pp_iface = 0xFF;
        s_open_until = esp_timer_get_time() + OPEN_GIVE_UP_US;
    } else if (f->addr == s_addr && s_kb_iface != 0xFF && s_pp_iface == 0xFF) {
        s_pp_iface = f->iface;
    } else { // the interfaces may come in any order
        s_early_addr = f->addr;
        s_early_pp_iface = f->iface;
    }
}

static void battery_task(void *arg)
{
    int64_t open_at = 0;
    found_t f;
    health_watch_task();
    while (true) {
        health_alive();
        pump(20);
        while (xQueueReceive(s_found, &f, 0)) {
            handle_found(&f);
        }
        const int64_t now = esp_timer_get_time();
        if (s_gone && !close_device()) {
            continue; // still open: nothing else until it is closed
        }
        const bool waiting = s_kb_iface != 0xFF && s_pp_iface != 0xFF;
        if (!s_dev && waiting && now >= open_at) {
            if (open_device() || now > s_open_until) {
                s_kb_iface = s_pp_iface = 0xFF; // opened, or the receiver is gone: stop trying
            } else {
                open_at = now + REOPEN_US;
            }
        }
        if (!s_dev) {
            continue;
        }
        const uint32_t now_ms = now / MS;
        if (!s_unsupported && now >= s_next_query && s_active_seen && now_ms - s_active_ms < ACTIVE_US / MS) {
            const bool ok = session();
            s_next_query = now + (ok ? QUERY_EVERY_US : s_retry_us);
            s_retry_us = ok ? RETRY_US : s_retry_us * 2 > RETRY_MAX_US ? RETRY_MAX_US : s_retry_us * 2;
        }
        if (s_kb.busy && now >= s_refresh_at) {
            s_refresh_at = now + REFRESH_US;
            refresh();
        }
        // The keyboard interface must always be read, or the mouse stops.
        if (!s_kb.busy && now >= s_kb.retry_at) {
            if (!claim(&s_kb)) {
                s_kb.retry_at = now + REREAD_US;
            }
        }
    }
}

void battery_receiver_found(uint8_t addr, uint8_t keyboard_iface)
{
    const found_t f = {.hidpp = false, .addr = addr, .iface = keyboard_iface};
    xQueueSend(s_found, &f, portMAX_DELAY);
}

void battery_hidpp_found(uint8_t addr, uint8_t hidpp_iface)
{
    const found_t f = {.hidpp = true, .addr = addr, .iface = hidpp_iface};
    xQueueSend(s_found, &f, portMAX_DELAY);
}

void battery_device_active(void)
{
    s_active_ms = esp_timer_get_time() / MS;
    s_active_seen = true;
}

int battery_percent(void)
{
    return s_percent;
}

void battery_start(void)
{
    const usb_host_client_config_t cfg = {
        .is_synchronous = false,
        .max_num_event_msg = 5,
        .async = {.client_event_callback = client_event},
    };
    s_msgs = xQueueCreate(8, sizeof(hidpp_msg_t));
    s_found = xQueueCreate(8, sizeof(found_t));
    ESP_ERROR_CHECK(usb_host_client_register(&cfg, &s_client));
    ESP_ERROR_CHECK(usb_host_transfer_alloc(XFER_SIZE, 0, &s_kb.xfer));
    ESP_ERROR_CHECK(usb_host_transfer_alloc(XFER_SIZE, 0, &s_pp.xfer));
    ESP_ERROR_CHECK(usb_host_transfer_alloc(XFER_SIZE, 0, &s_ctrl));
    xTaskCreate(battery_task, "battery", 4096, NULL, 8, NULL);
}

void battery_log_health(void)
{
    ESP_LOGI(TAG, "health: receiver %s, keyboard if %s%s%s, checks %u ok %u, %d%%", s_dev ? "open" : "closed",
             s_kb.claimed ? "claimed" : "released", s_kb.busy ? " reading" : " idle", s_kb.need_clear ? " halted" : "",
             (unsigned)s_sessions, (unsigned)s_sessions_ok, s_percent);
}
