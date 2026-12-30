// usb_input.c on a PC, with a simulated HID driver that behaves like usb_host_hid 1.2.1.
#include <setjmp.h>
#include "stubs.h"
#include "../main/usb_input.c"

int64_t clock_us;
bool notified;
static int64_t until;
static jmp_buf stopped;
static enum { READY, ACTIVE } state;
static bool in_flight, cancelled, stuck, closed;
static int report_waiting, submit_failures, transfer_errors, descriptor_failures;
static bool forget_resubmit;
static int decoded, released, restarts, starts;
static iface_cb_t cb;
static void *cb_arg;
static int device;

void vTaskDelay(int ms) { clock_us += ms * 1000; }
int ulTaskNotifyTake(int clear, int ms) { (void)clear; (void)ms; return 0; }
void health_watch_task(void) {}
void health_alive(void) {}
void health_record(incident_t kind, uint32_t value) { (void)kind; (void)value; }
void health_restart(restart_why_t why) { (void)why; restarts++; longjmp(stopped, 1); }
void battery_start(void) {}
void battery_receiver_found(uint8_t a, uint8_t i) { (void)a; (void)i; }
void battery_hidpp_found(uint8_t a, uint8_t i) { (void)a; (void)i; }
void battery_device_active(void) {}
void router_input(int src, const hid_input_t *in) { (void)src; (void)in; decoded++; }
void router_source_gone(int src) { (void)src; released++; }
void hid_parse_descriptor(const uint8_t *d, size_t n, hid_layout_t *out) { (void)d; (void)n; (void)out; }
bool hid_decode_report(const hid_layout_t *l, const uint8_t *d, size_t n, hid_input_t *o) { (void)l; (void)d; (void)n; (void)o; return true; }

esp_err_t hid_host_device_get_params(hid_host_device_handle_t d, hid_host_dev_params_t *p)
{ (void)d; *p = (hid_host_dev_params_t) {.addr = 3, .proto = HID_PROTOCOL_KEYBOARD}; return ESP_OK; }
esp_err_t hid_host_get_device_info(hid_host_device_handle_t d, hid_host_dev_info_t *i) { (void)d; memset(i, 0, sizeof(*i)); return ESP_OK; }
esp_err_t hid_host_device_open(hid_host_device_handle_t d, const hid_host_device_config_t *c) { (void)d; cb = c->callback; cb_arg = c->callback_arg; return ESP_OK; }
esp_err_t hid_host_device_close(hid_host_device_handle_t d) { (void)d; closed = true; return ESP_OK; }
uint8_t *hid_host_get_report_descriptor(hid_host_device_handle_t d, size_t *len)
{ static uint8_t desc[1]; (void)d; *len = 1; return descriptor_failures-- > 0 ? NULL : desc; }
esp_err_t hid_host_device_get_raw_input_report_data(hid_host_device_handle_t d, uint8_t *data, size_t max, size_t *len)
{ (void)d; (void)max; data[0] = 1; *len = 1; return ESP_OK; }
esp_err_t hid_host_device_stop(hid_host_device_handle_t d)
{
    (void)d;
    if (state != ACTIVE) return ESP_ERR_INVALID_STATE;
    cancelled = in_flight; // still in flight until the next hid_host_handle_events
    stuck = false;
    state = READY;
    return ESP_OK;
}
esp_err_t hid_host_device_start(hid_host_device_handle_t d)
{
    (void)d;
    starts++;
    if (state != READY) return ESP_ERR_INVALID_STATE;
    state = ACTIVE;
    if (in_flight) return ESP_ERR_NOT_FINISHED;
    if (submit_failures > 0) { submit_failures--; return ESP_FAIL; }
    in_flight = true;
    return ESP_OK;
}
esp_err_t hid_host_handle_events(uint32_t ticks)
{
    clock_us += in_flight && !stuck && (report_waiting || transfer_errors) ? 1000 : ticks * 1000;
    if (clock_us >= until) longjmp(stopped, 1);
    if (cancelled) {
        in_flight = cancelled = false;
    } else if (in_flight && !stuck && transfer_errors > 0) {
        transfer_errors--;
        in_flight = false;
        cb(&device, HID_HOST_INTERFACE_EVENT_TRANSFER_ERROR, cb_arg);
    } else if (in_flight && !stuck && report_waiting) {
        report_waiting--;
        cb(&device, HID_HOST_INTERFACE_EVENT_INPUT_REPORT, cb_arg);
        in_flight = !forget_resubmit; // the driver ignores a failed resubmit
        forget_resubmit = false;
    }
    return ESP_OK;
}

static void run(int ms)
{
    until = clock_us + ms * 1000LL;
    if (!setjmp(stopped)) {
        hid_task(NULL);
    }
    usb_msg_t msg; // what input_task does with the queue
    while (xQueueReceive(s_msgs, &msg, 0)) {
        decoded += msg.kind == MSG_REPORT;
        released += msg.kind == MSG_RELEASE;
    }
}

#define CHECK(x) do { if (!(x)) { printf("FAILED line %d: %s\n", __LINE__, #x); return 1; } } while (0)

int main(void)
{
    clock_us = 10000000;
    s_msgs = xQueueCreate(128, sizeof(usb_msg_t));

    descriptor_failures = 2; // a passing failure must not cost the receiver
    open_iface(&device);
    CHECK(!closed && s_ifaces[0].used);
    report_waiting = 3; run(100);
    CHECK(decoded == 3);

    // Silent for a minute: started again every 5 s, nothing else happens.
    starts = 0; run(60000);
    CHECK(starts >= 10 && starts <= 12 && !released && !restarts && in_flight && s_errors == 0);

    // A transfer that never finishes: back within about 5 s, and counted.
    stuck = true; report_waiting = 2; decoded = 0; run(5200);
    CHECK(decoded == 2 && s_revived == 1);

    // The driver could not ask for the next report and did not say so.
    forget_resubmit = true; report_waiting = 1; run(100);
    CHECK(!in_flight);
    decoded = 0; report_waiting = 1; run(5200);
    CHECK(decoded == 1);

    // 20 errors in a row used to close the receiver for good.
    const uint32_t revived = s_revived; // coming back after an error is not counted as that
    transfer_errors = 20; decoded = 0; run(14000);
    CHECK(released == 1 && !closed && !usb_input_ok());
    transfer_errors = 0; report_waiting = 1; run(1200);
    CHECK(decoded == 1 && !restarts && s_ifaces[0].errors == 0 && s_revived == revived);

    // Submitting fails a few times.
    submit_failures = 3; run(8000);
    CHECK(in_flight && !restarts);

    // Failing for good: one restart; after it, a receiver that never worked does not cause more.
    transfer_errors = 1000000; run(30000);
    CHECK(restarts == 1);
    s_ifaces[0].worked = false; s_ifaces[0].stopped = true; run(60000);
    CHECK(restarts == 1);
    puts("usb_input: ok");
    return 0;
}
