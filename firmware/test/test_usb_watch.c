// usb_watch.c on a PC: a hub (address 1) and two receivers that answer, fail or freeze.
#include <setjmp.h>
#include "stubs.h"
#include "../main/usb_watch.c"

int64_t clock_us;
bool notified;
static enum { OK, FROZEN, ERRORS, STALLS, REFUSED } bus;
static uint32_t reports;
static int devices, opened, restarts, dead_records, empty_records;
static usb_transfer_t xfer, *pending;
static int64_t until;
static jmp_buf stopped;

void vTaskDelay(int ms) { clock_us += ms * 1000; }
int ulTaskNotifyTake(int clear, int ms) { (void)clear; (void)ms; return 0; }
void health_watch_task(void) {}
void health_alive(void) {}
void health_record(incident_t kind, uint32_t value)
{ (void)value; dead_records += kind == INCIDENT_USB_DEAD; empty_records += kind == INCIDENT_USB_EMPTY; }
void health_restart(restart_why_t why) { (void)why; restarts++; longjmp(stopped, 1); }
static int dumps;
void usb_guard_sample(int i) { (void)i; }
void usb_guard_dump(void) { dumps++; }
usb_guard_state_t usb_guard_capture(void) { usb_guard_state_t s = {0}; return s; }
uint32_t usb_input_reports(void) { return reports; }

esp_err_t usb_host_device_addr_list_fill(int max, uint8_t *list, int *n)
{ for (*n = 0; *n < devices && *n < max; ++*n) list[*n] = devices - *n; return ESP_OK; }
esp_err_t usb_host_device_open(usb_host_client_handle_t c, uint8_t addr, usb_device_handle_t *dev)
{ (void)c; if (addr > devices) return ESP_FAIL; assert(!opened); opened++; *dev = &xfer; return ESP_OK; }
esp_err_t usb_host_device_close(usb_host_client_handle_t c, usb_device_handle_t dev)
{ (void)c; (void)dev; assert(opened == 1 && !pending); opened--; return ESP_OK; }
esp_err_t usb_host_transfer_submit_control(usb_host_client_handle_t c, usb_transfer_t *x)
{ (void)c; assert(!pending); if (bus == REFUSED) return ESP_FAIL; pending = x; return ESP_OK; }
esp_err_t usb_host_client_handle_events(usb_host_client_handle_t c, int ms)
{
    (void)c;
    clock_us += ms * 1000;
    if (clock_us >= until) longjmp(stopped, 1);
    if (pending && (bus != FROZEN || !devices)) {
        usb_transfer_t *x = pending;
        pending = NULL;
        x->status = !devices ? USB_TRANSFER_STATUS_NO_DEVICE : bus == OK ? USB_TRANSFER_STATUS_COMPLETED
                    : bus == STALLS ? USB_TRANSFER_STATUS_STALL : USB_TRANSFER_STATUS_ERROR;
        x->callback(x);
    }
    return ESP_OK;
}

static void run(int ms)
{
    until = clock_us + ms * 1000LL;
    if (!setjmp(stopped)) {
        watch_task(NULL);
    }
}

static void boot(int n)
{
    s_xfer = &xfer;
    pending = NULL;
    s_dev = NULL;
    s_busy = s_worked = s_recorded = s_empty_checked = false;
    s_addr = s_failures = 0;
    s_asked = s_replies = 0;
    memset(s_answered, 0, sizeof(s_answered));
    s_sent = s_next = s_quiet_since = clock_us = 0;
    s_last_reports = reports = 0;
    opened = restarts = dead_records = empty_records = 0;
    bus = OK;
    devices = n;
}

#define CHECK(x) do { if (!(x)) { printf("FAILED line %d: %s\n", __LINE__, #x); return 1; } } while (0)

int main(void)
{
    // A silent, healthy night: everybody is asked and answers, nothing happens.
    boot(3); reports = 1; run(8 * 3600 * 1000);
    CHECK(s_asked > 10000 && s_asked - s_replies <= 1 && !restarts && !dead_records && !empty_records);
    CHECK(has_answered(1) && has_answered(2) && has_answered(3));

    // Frozen like on the board: restart within a few seconds.
    bus = FROZEN; int64_t at = clock_us; run(60000);
    CHECK(restarts == 1 && dead_records == 1 && clock_us - at < 5 * SEC);

    // Every request fails, or cannot even be sent.
    boot(3); reports = 1; run(10000); bus = ERRORS; at = clock_us; run(60000);
    CHECK(restarts == 1 && clock_us - at < 5 * SEC);
    boot(3); reports = 1; run(10000); bus = REFUSED; run(60000);
    CHECK(restarts == 1);

    // Refusing the request is a reply. A device that never answered causes no restart.
    boot(3); reports = 1; bus = STALLS; run(3600000);
    CHECK(!restarts && s_replies > 1000);
    boot(3); reports = 1; bus = ERRORS; run(3600000);
    CHECK(!restarts && !dead_records);

    // Frozen from the first request on, nothing typed yet: recorded at once, restarted after 10 minutes.
    boot(3); bus = FROZEN; run(60000);
    CHECK(!restarts && dead_records == 1);
    run(600 * 1000);
    CHECK(restarts == 1);

    // Frozen while the mouse was in use all the time, so nobody had been asked yet: restart.
    boot(3); run(10);
    for (int i = 0; i < 100; i++) { reports++; run(500); }
    bus = FROZEN; run(10000);
    CHECK(restarts == 1 && dead_records == 1);

    // A few failed requests, then fine.
    boot(3); reports = 1; run(10000); bus = ERRORS; run(1000); bus = OK; run(60000);
    CHECK(!restarts);

    // While reports come, nothing is asked, and a request without a reply is no proof.
    boot(3); run(10000); bus = FROZEN; run(700);
    for (int i = 0; i < 100; i++) { reports++; run(500); }
    CHECK(!restarts);
    boot(3); reports = 1; run(10);
    for (int i = 0; i < 100; i++) { reports++; run(500); }
    CHECK(!s_asked);

    // Frozen again after a restart with nothing typed: at most one restart every 10 minutes.
    boot(3); run(10000); bus = FROZEN; run(500 * 1000);
    CHECK(!restarts && dead_records == 1);
    run(200 * 1000);
    CHECK(restarts == 1 && clock_us >= RESTART_ALLOWED_US);

    // Unplugged while asking, and no hub at all: no restart. A missing hub is noted once.
    boot(3); reports = 1; run(10000); bus = FROZEN; run(1000); devices = 0; run(3600000);
    CHECK(!restarts && !opened && !dead_records);
    boot(0); run(3600000);
    CHECK(!restarts && empty_records == 1);
    puts("usb_watch: ok");
    return 0;
}
