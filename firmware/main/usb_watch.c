// Notices when the USB side is frozen. Seen on the board: no reports, no errors, and even
// unplugging the receivers goes unnoticed, while everything else works. Silence alone proves
// nothing (nobody may be typing), so while it is silent, the hub and the receivers are asked
// for their status in turn. Any reply will do. This needs no extra USB channel.
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "usb/usb_host.h"
#include "health.h"
#include "usb_guard.h"
#include "config.h"
#include "usb_input.h"
#include "usb_watch.h"

static const char *TAG = "WATCH";

#define SEC 1000000LL
#define QUIET_US (2 * SEC)           // reports this recent prove that USB works
#define ASK_EVERY_US (SEC / 2)
#define NO_REPLY_US (3 * SEC)        // a working controller ends a request within milliseconds
#define MAX_FAILURES 4               // failed requests in a row to the same device
#define RESTART_ALLOWED_US (600 * SEC) // if nothing was typed since the start: no restart loop
#define EMPTY_CHECK_US (20 * SEC)
#define MAX_DEVICES 8
#define REPLY_SIZE 64 // a whole packet

static usb_host_client_handle_t s_client;
static usb_transfer_t *s_xfer;
static usb_device_handle_t s_dev;  // open only during a request
static volatile bool s_busy;       // the request is in flight: the buffer is the controller's
static uint8_t s_addr;             // the device being asked
static int s_failures;             // in a row, of s_addr
static uint8_t s_answered[128 / 8]; // addresses that have answered: only these can go silent
static int64_t s_sent, s_next, s_quiet_since;
static uint32_t s_last_reports;
static bool s_worked, s_recorded, s_empty_checked;
static uint32_t s_asked, s_replies; // for the health log

static void xfer_done(usb_transfer_t *xfer)
{
    s_busy = false;
}

static void client_event(const usb_host_client_event_msg_t *msg, void *arg)
{
    // A device that leaves ends the request with NO_DEVICE, and step closes it.
}

static bool has_answered(uint8_t addr)
{
    return s_answered[addr / 8] & 1 << addr % 8;
}

static void record_dead(bool no_reply)
{
    const usb_guard_state_t state = usb_guard_capture();
    ESP_LOGE(TAG, "USB address %u %s; port 0x%08x, frames %s, channels waiting 0x%02x", s_addr,
             no_reply ? "does not reply" : "fails", (unsigned)state.port, state.counting ? "counting" : "stopped",
             state.enabled);
    health_record(INCIDENT_USB_DEAD, s_addr << 8 | no_reply << 4 | state.counting);
    health_record(INCIDENT_USB_PORT, state.port);
    health_record(INCIDENT_USB_CHANNELS, state.enabled << 8 | state.last_crossed);
    usb_guard_dump();
}

static void dead(int64_t now, bool no_reply)
{
    // A device that does not support the request refuses it, which is a reply. A request that
    // never ends is the USB side's fault, even if it is the first one.
    if (!has_answered(s_addr) && !no_reply) {
        return;
    }
    if (!s_recorded) {
        s_recorded = true;
        record_dead(no_reply);
    }
    if (s_worked || now > RESTART_ALLOWED_US) {
        health_restart(RESTART_USB_DEAD);
    }
}

// The next address after the last one asked, or the same one after a failure. 0: none
static uint8_t pick(void)
{
    uint8_t list[MAX_DEVICES];
    int n = 0;
    if (usb_host_device_addr_list_fill(MAX_DEVICES, list, &n) != ESP_OK) {
        return 0;
    }
    uint8_t lowest = 0, next = 0;
    for (int i = 0; i < n; i++) {
        if (s_failures && list[i] == s_addr) {
            return s_addr;
        }
        lowest = !lowest || list[i] < lowest ? list[i] : lowest;
        if (list[i] > s_addr && (!next || list[i] < next)) {
            next = list[i];
        }
    }
    return next ? next : lowest;
}

static void failed(int64_t now)
{
    if (++s_failures >= MAX_FAILURES) {
        dead(now, false);
        s_failures = 0; // no restart: go on with the next device
    }
}

static void ask(int64_t now)
{
    const uint8_t addr = pick();
    if (!addr) {
        return;
    }
    if (addr != s_addr) {
        s_failures = 0;
    }
    s_addr = addr;
    if (usb_host_device_open(s_client, addr, &s_dev) != ESP_OK) {
        s_dev = NULL; // just left
        s_failures = 0;
        return;
    }
    usb_setup_packet_t *setup = (usb_setup_packet_t *)s_xfer->data_buffer;
    memset(setup, 0, sizeof(*setup));
    setup->bmRequestType = USB_BM_REQUEST_TYPE_DIR_IN | USB_BM_REQUEST_TYPE_TYPE_STANDARD | USB_BM_REQUEST_TYPE_RECIP_DEVICE;
    setup->bRequest = USB_B_REQUEST_GET_STATUS;
    setup->wLength = 2;
    s_xfer->num_bytes = USB_SETUP_PACKET_SIZE + REPLY_SIZE;
    s_xfer->device_handle = s_dev;
    s_xfer->bEndpointAddress = 0;
    s_xfer->callback = xfer_done;
    s_xfer->status = USB_TRANSFER_STATUS_ERROR; // stays if it cannot be sent
    s_sent = now;
    s_asked++;
    s_busy = true; // before submitting: xfer_done clears it
    usb_guard_sample(0);
    if (usb_host_transfer_submit_control(s_client, s_xfer) != ESP_OK) {
        s_busy = false;
    }
}

static void finish(int64_t now)
{
    if (usb_host_device_close(s_client, s_dev) != ESP_OK) {
        return; // tried again at the next step
    }
    s_dev = NULL;
    switch (s_xfer->status) {
    case USB_TRANSFER_STATUS_COMPLETED:
    case USB_TRANSFER_STATUS_STALL: // a refusal is a reply too
        s_answered[s_addr / 8] |= 1 << s_addr % 8;
        s_replies++;
        s_failures = 0;
        break;
    case USB_TRANSFER_STATUS_NO_DEVICE: // unplugged: the address may go to another device
        s_answered[s_addr / 8] &= ~(1 << s_addr % 8);
        s_failures = 0;
        break;
    case USB_TRANSFER_STATUS_CANCELED:
        s_failures = 0;
        break;
    default:
        failed(now);
        break;
    }
}

static void step(int64_t now)
{
    const uint32_t reports = usb_input_reports();
    if (reports != s_last_reports) {
        s_last_reports = reports;
        s_quiet_since = now;
        s_worked = true;
        s_failures = 0;
    }
    if (!s_empty_checked && now > EMPTY_CHECK_US) { // shows whether a restart brought the hub back
        s_empty_checked = true;
        if (!pick()) {
            health_record(INCIDENT_USB_EMPTY, 0);
        }
    }
    if (s_dev) {
        if (!s_busy) {
            finish(now);
        } else if (now - s_sent > NO_REPLY_US && now - s_quiet_since > NO_REPLY_US) {
            dead(now, true);
        }
        return;
    }
    if (now >= s_next && now - s_quiet_since > QUIET_US) {
        s_next = now + ASK_EVERY_US;
        ask(now);
    }
}

static void watch_task(void *arg)
{
    health_watch_task();
    while (true) {
        health_alive();
        usb_host_client_handle_events(s_client, pdMS_TO_TICKS(100));
        step(esp_timer_get_time());
    }
}

void usb_watch_start(void)
{
    const usb_host_client_config_t cfg = {
        .is_synchronous = false,
        .max_num_event_msg = 5,
        .async = {.client_event_callback = client_event},
    };
    ESP_ERROR_CHECK(usb_host_client_register(&cfg, &s_client));
    ESP_ERROR_CHECK(usb_host_transfer_alloc(USB_SETUP_PACKET_SIZE + REPLY_SIZE, 0, &s_xfer));
    // Same core as usb_lib and below it: usb_lib still counts the request as in flight when it
    // delivers it, and closing the device before it is done would trip an assert.
    xTaskCreatePinnedToCore(watch_task, "usb_watch", 4096, NULL, 3, NULL, USB_CORE);
}

void usb_watch_log_health(void)
{
    ESP_LOGI(TAG, "health: asked %u, replies %u, addr %u%s", (unsigned)s_asked, (unsigned)s_replies, s_addr,
             s_busy ? " waiting" : "");
}
