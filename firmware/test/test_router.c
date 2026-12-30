// router.c on a PC, with a simulated BLE link: what the PC ends up seeing when sending fails.
#include <setjmp.h>
#include "stubs.h"
#include "../main/router.c"

int64_t clock_us;
bool notified;
static int64_t until, fail_from, fail_to, attempt_us;
static jmp_buf stopped;
static int pc_key, pc_buttons, pc_dx, attempts, longest_wait_ms;
static int64_t alive_at;

static void advance(int64_t us)
{
    clock_us += us;
    if (clock_us >= until) {
        longjmp(stopped, 1);
    }
}
void vTaskDelay(int ms) { advance(ms * 1000); }
int ulTaskNotifyTake(int clear, int ms)
{
    (void)clear;
    advance(notified ? 0 : ms * 1000LL);
    notified = false;
    return 0;
}
void health_watch_task(void) { alive_at = clock_us; }
void health_alive(void)
{
    const int ms = (clock_us - alive_at) / 1000;
    longest_wait_ms = ms > longest_wait_ms ? ms : longest_wait_ms;
    alive_at = clock_us;
}
static bool link_ok(void)
{
    attempts++;
    if (clock_us >= fail_from && clock_us < fail_to) {
        advance(attempt_us);
        return false;
    }
    return true;
}
bool ble_hid_passkey_recent(void) { return false; }
bool ble_hid_passkey_active(void) { return false; }
void ble_hid_passkey_key(uint8_t usage) { (void)usage; }
void ui_pairing_key(void) {}
void ui_erase_key(void) {}
void switcher_select(int slot) { (void)slot; }
bool ble_hid_slot_ready(int slot) { return slot == 0; }
uint32_t ble_hid_interval_us(int slot) { (void)slot; return 7500; }
int ble_hid_outstanding(int slot) { (void)slot; return 0; }
bool ble_hid_send_keyboard(int slot, const uint8_t r[8]) { (void)slot; if (!link_ok()) return false; pc_key = r[2]; return true; }
bool ble_hid_send_consumer(int slot, uint16_t usage) { (void)slot; (void)usage; return link_ok(); }
bool ble_hid_send_mouse(int slot, const ble_mouse_report_t *r)
{
    (void)slot;
    if (!link_ok()) return false;
    pc_buttons = r->buttons;
    pc_dx += r->dx;
    return true;
}

static void run(int ms)
{
    until = clock_us + ms * 1000LL;
    if (!setjmp(stopped)) {
        tx_task(NULL);
    }
}
static void fail_for(int ms) { fail_from = clock_us; fail_to = clock_us + ms * 1000LL; }

#define CHECK(x) do { if (!(x)) { printf("FAILED line %d: %s\n", __LINE__, #x); return 1; } } while (0)

int main(void)
{
    const hid_input_t key = {.has_keyboard = true, .keys = {4}, .num_keys = 1}, no_key = {.has_keyboard = true};
    const hid_input_t drag = {.has_mouse = true, .buttons = 1, .dx = 20}, drop = {.has_mouse = true};
    clock_us = 10000000;
    router_start();
    router_set_target(0);
    run(10); // what is held during a switch is hidden from the new PC

    router_input(0, &key); router_input(1, &drag); run(100);
    CHECK(pc_key == 4 && pc_buttons == 1 && pc_dx == 20);

    // Both releases happen while nothing can be sent for 3 s: the PC must learn of them after.
    fail_for(3000);
    router_input(0, &no_key); router_input(1, &drop); run(2900);
    CHECK(pc_key == 4 && pc_buttons == 1);
    run(1500);
    CHECK(pc_key == 0 && pc_buttons == 0);

    // An attempt that blocks for 2 s each time must not hold the task for minutes, nor look
    // like a stuck task to the 10 s watchdog.
    attempt_us = 2000000;
    fail_for(30000);
    router_input(0, &key); router_input(1, &drag); attempts = 0; run(30000);
    CHECK(attempts <= 16 && longest_wait_ms < 5000);
    router_input(0, &no_key); router_input(1, &drop); run(3000);
    CHECK(pc_key == 0 && pc_buttons == 0);
    puts("router: ok");
    return 0;
}
