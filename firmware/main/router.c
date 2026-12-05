// Merges the USB sources and sends reports to the PC at the pace of the BLE connection.
#include <assert.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "ble_hid.h"
#include "config.h"
#include "router.h"
#include "switcher.h"
#include "ui.h"

typedef struct {
    bool is_consumer;
    uint8_t keyboard[8];
    uint16_t consumer;
} key_event_t;

typedef struct {
    uint16_t buttons;
    int32_t dx, dy, wheel, pan;
} mouse_event_t;

#define MOUSE_RING 16

static struct {
    uint8_t mods;
    uint8_t keys[HID_MAX_KEYS];
    uint8_t num_keys;
    uint16_t consumer;
    uint16_t buttons;
} s_src[ROUTER_MAX_SOURCES];

static uint8_t s_keyboard[8];
static uint16_t s_consumer;
static uint16_t s_buttons, s_raw_buttons;

static volatile int s_want = -1;    // requested slot
static int s_target = -1;           // slot tx_task is sending to
// After a switch, anything already held down stays hidden from the new PC until released.
static volatile bool s_ignore_keys;
static volatile uint16_t s_ignore_buttons;

static QueueHandle_t s_keys;
static TaskHandle_t s_tx_task;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
// The state the PC should end up with. If the key queue overflows (BLE stalled),
// tx_task sends this once it can, so a dropped release cannot leave a key held.
static uint8_t s_wanted_keyboard[8];
static uint16_t s_wanted_consumer;
static volatile bool s_resync;
static volatile bool s_release_request; // PIN entry started
static mouse_event_t s_ring[MOUSE_RING];
static int s_head;
static volatile int s_count;

static bool contains(const uint8_t *keys, int n, uint8_t key)
{
    return memchr(keys, key, n) != NULL;
}

#define KEY_P 0x13
#define KEY_BACKSPACE 0x2A
#define HOTKEY_PAIRING MAX_HOSTS
#define HOTKEY_ERASE (MAX_HOSTS + 1)

static bool pressed_now(const uint8_t *report, uint8_t key)
{
    return contains(report + 2, 6, key) && !contains(s_keyboard + 2, 6, key);
}

// Ctrl+Alt+Shift + 1..4 -> slot, + P -> HOTKEY_PAIRING, + Backspace -> HOTKEY_ERASE, otherwise -1
static int find_hotkey(const uint8_t *report)
{
    const uint8_t m = report[0];
    if (!(m & 0x11) || !(m & 0x22) || !(m & 0x44)) {
        return -1;
    }
    for (int slot = 0; slot < MAX_HOSTS; slot++) {
        if (pressed_now(report, 0x1E + slot)) {
            return slot;
        }
    }
    return pressed_now(report, KEY_P) ? HOTKEY_PAIRING : pressed_now(report, KEY_BACKSPACE) ? HOTKEY_ERASE : -1;
}

static void queue_event(const key_event_t *ev)
{
    portENTER_CRITICAL(&s_lock);
    if (ev->is_consumer) {
        s_wanted_consumer = ev->consumer;
    } else {
        memcpy(s_wanted_keyboard, ev->keyboard, sizeof(s_wanted_keyboard));
    }
    portEXIT_CRITICAL(&s_lock);
    if (xQueueSend(s_keys, ev, pdMS_TO_TICKS(10)) != pdTRUE) {
        s_resync = true;
    }
}

static void queue_keyboard(const uint8_t *report)
{
    key_event_t ev = {.is_consumer = false};
    memcpy(ev.keyboard, report, sizeof(ev.keyboard));
    queue_event(&ev);
}

static void update_keyboard(void)
{
    uint8_t merged[8] = {0};
    int n = 0;
    for (int s = 0; s < ROUTER_MAX_SOURCES; s++) {
        merged[0] |= s_src[s].mods;
        for (int k = 0; k < s_src[s].num_keys && n < 6; k++) {
            if (!contains(merged + 2, n, s_src[s].keys[k])) {
                merged[2 + n++] = s_src[s].keys[k];
            }
        }
    }
    if (memcmp(merged, s_keyboard, sizeof(merged)) == 0) {
        return;
    }
    if (ble_hid_passkey_recent()) {
        // The pairing PIN stays in the device and never reaches a PC, nor do keys typed
        // just after it (a failed pairing, or Enter rolled over the last digit).
        if (ble_hid_passkey_active()) {
            for (int k = 2; k < 8; k++) {
                if (merged[k] && !contains(s_keyboard + 2, 6, merged[k])) {
                    ble_hid_passkey_key(merged[k]);
                }
            }
        }
        s_ignore_keys = true; // afterwards, anything still held stays hidden until released
    } else if (s_ignore_keys) {
        static const uint8_t none[8];
        s_ignore_keys = memcmp(merged, none, sizeof(none)) != 0;
    } else {
        const int hotkey = find_hotkey(merged);
        if (hotkey >= 0) { // the hotkey never reaches the PC; modifiers already sent are released
            s_ignore_keys = true;
            queue_keyboard((const uint8_t[8]) {0});
            memcpy(s_keyboard, merged, sizeof(merged));
            if (hotkey == HOTKEY_PAIRING) {
                ui_pairing_key();
            } else if (hotkey == HOTKEY_ERASE) {
                ui_erase_key();
            } else {
                switcher_select(hotkey);
            }
            return;
        }
        queue_keyboard(merged);
    }
    memcpy(s_keyboard, merged, sizeof(merged));
}

static void update_consumer(void)
{
    uint16_t merged = 0;
    for (int s = 0; s < ROUTER_MAX_SOURCES && !merged; s++) {
        merged = s_src[s].consumer;
    }
    if (merged != s_consumer) {
        s_consumer = merged;
        const key_event_t ev = {.is_consumer = true, .consumer = merged};
        queue_event(&ev);
    }
}

static void update_mouse(const hid_input_t *in)
{
    uint16_t merged = 0;
    for (int s = 0; s < ROUTER_MAX_SOURCES; s++) {
        merged |= s_src[s].buttons;
    }
    s_raw_buttons = merged;
    s_ignore_buttons &= merged;
    merged &= ~s_ignore_buttons;
    const bool moved = in && (in->dx || in->dy || in->wheel || in->pan);
    if (merged == s_buttons && !moved) {
        return;
    }
    s_buttons = merged;

    portENTER_CRITICAL(&s_lock);
    mouse_event_t *tail = s_count ? &s_ring[(s_head + s_count - 1) % MOUSE_RING] : NULL;
    // Movement accumulates; a button change gets its own report so no click is lost.
    if (!tail || (tail->buttons != merged && s_count < MOUSE_RING)) {
        tail = &s_ring[(s_head + s_count) % MOUSE_RING];
        s_count = s_count + 1;
        memset(tail, 0, sizeof(*tail));
    }
    tail->buttons = merged;
    if (in) {
        tail->dx += in->dx;
        tail->dy += in->dy;
        tail->wheel += in->wheel;
        tail->pan += in->pan;
    }
    portEXIT_CRITICAL(&s_lock);
}

void router_input(int src, const hid_input_t *in)
{
    if (in->has_keyboard) {
        s_src[src].mods = in->mods;
        s_src[src].num_keys = in->num_keys;
        memcpy(s_src[src].keys, in->keys, sizeof(in->keys));
        update_keyboard();
    }
    if (in->has_consumer) {
        s_src[src].consumer = in->consumer;
        update_consumer();
    }
    if (in->has_mouse) {
        s_src[src].buttons = in->buttons;
        update_mouse(in);
    }
    xTaskNotifyGive(s_tx_task);
}

void router_source_gone(int src)
{
    memset(&s_src[src], 0, sizeof(s_src[src]));
    update_keyboard();
    update_consumer();
    update_mouse(NULL);
    xTaskNotifyGive(s_tx_task);
}

static int32_t take(int32_t *value, int32_t limit)
{
    const int32_t v = *value > limit ? limit : *value < -limit ? -limit : *value;
    *value -= v;
    return v;
}

// Takes one mouse report; whatever exceeds the report range is left for the next one.
static bool pop_mouse(ble_mouse_report_t *r)
{
    bool found = false;
    portENTER_CRITICAL(&s_lock);
    if (s_count) {
        mouse_event_t *e = &s_ring[s_head];
        r->buttons = e->buttons;
        r->dx = take(&e->dx, 32767);
        r->dy = take(&e->dy, 32767);
        r->wheel = take(&e->wheel, 127);
        r->pan = take(&e->pan, 127);
        if (!e->dx && !e->dy && !e->wheel && !e->pan) {
            s_head = (s_head + 1) % MOUSE_RING;
            s_count = s_count - 1;
        }
        found = true;
    }
    portEXIT_CRITICAL(&s_lock);
    return found;
}

static void discard_all(void)
{
    xQueueReset(s_keys);
    s_resync = false;
    portENTER_CRITICAL(&s_lock);
    s_count = 0;
    memset(s_wanted_keyboard, 0, sizeof(s_wanted_keyboard));
    s_wanted_consumer = 0;
    portEXIT_CRITICAL(&s_lock);
}

static void send_keyboard(int slot, const uint8_t *report)
{
    while (!ble_hid_send_keyboard(slot, report) && ble_hid_slot_ready(slot)) {
        vTaskDelay(pdMS_TO_TICKS(2)); // BLE buffers full
    }
}

static void send_consumer(int slot, uint16_t usage)
{
    while (!ble_hid_send_consumer(slot, usage) && ble_hid_slot_ready(slot)) {
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

// Sends the state the PC should have now (after dropped events, or to release everything).
static void send_wanted(int slot)
{
    uint8_t keyboard[8];
    portENTER_CRITICAL(&s_lock);
    memcpy(keyboard, s_wanted_keyboard, sizeof(keyboard));
    const uint16_t consumer = s_wanted_consumer;
    portEXIT_CRITICAL(&s_lock);
    send_keyboard(slot, keyboard);
    send_consumer(slot, consumer);
}

static void release_all(int slot)
{
    static const uint8_t no_keys[8];
    const ble_mouse_report_t no_buttons = {0};
    for (int tries = 0; tries < 20 && ble_hid_slot_ready(slot) && !ble_hid_send_keyboard(slot, no_keys); tries++) {
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    for (int tries = 0; tries < 20 && ble_hid_slot_ready(slot) && !ble_hid_send_mouse(slot, &no_buttons); tries++) {
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    for (int tries = 0; tries < 20 && ble_hid_slot_ready(slot) && !ble_hid_send_consumer(slot, 0); tries++) {
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

static void switch_target(int slot)
{
    static const uint8_t none[8];
    s_ignore_keys = memcmp(s_keyboard, none, sizeof(none)) != 0;
    s_ignore_buttons = s_raw_buttons;
    discard_all();
    release_all(s_target);
    s_target = slot;
}

// Only one mouse report waits at the radio. The next one leaves just before the PC listens,
// so it carries the latest movement and no latency builds up.
#define SEND_AHEAD_US 5000

static int s_radio_busy; // packets waiting at the radio at the last check

static bool mouse_time(int slot)
{
    static int64_t done, checked;
    const int64_t now = esp_timer_get_time(), interval = ble_hid_interval_us(slot);
    const int n = ble_hid_outstanding(slot);
    if (n == 0 && s_radio_busy > 0) {
        done = now - checked > 2 * interval ? 0 : now; // after a pause, send right away
    }
    s_radio_busy = n;
    checked = now;
    return n == 0 && now - done >= interval - SEND_AHEAD_US;
}

static volatile uint32_t s_tx_loops, s_sent_keys, s_sent_mouse; // for the health log

static void tx_task(void *arg)
{
    while (true) {
        s_tx_loops++;
        ulTaskNotifyTake(pdTRUE, s_count ? 1 : portMAX_DELAY);
        if (s_want != s_target) {
            switch_target(s_want);
        }
        const int slot = s_target;
        if (!ble_hid_slot_ready(slot)) {
            discard_all();
            continue;
        }
        if (s_release_request) {
            s_release_request = false;
            discard_all(); // also clears the wanted state, so it sends "nothing held"
            send_wanted(slot);
        }
        key_event_t ev;
        while (xQueueReceive(s_keys, &ev, 0)) {
            if (ev.is_consumer) {
                send_consumer(slot, ev.consumer);
            } else {
                send_keyboard(slot, ev.keyboard);
                s_sent_keys++;
            }
        }
        if (s_resync) {
            s_resync = false;
            send_wanted(slot);
        }
        ble_mouse_report_t report;
        if (s_count && mouse_time(slot) && pop_mouse(&report)) {
            s_sent_mouse++;
            while (!ble_hid_send_mouse(slot, &report) && ble_hid_slot_ready(slot)) {
                vTaskDelay(pdMS_TO_TICKS(2));
            }
            s_radio_busy = 1;
        }
    }
}

void router_passkey_started(void)
{
    s_release_request = true;
    xTaskNotifyGive(s_tx_task);
}

void router_set_target(int slot)
{
    s_want = slot;
    xTaskNotifyGive(s_tx_task);
}

void router_start(void)
{
    s_keys = xQueueCreate(64, sizeof(key_event_t));
    assert(s_keys);
    xTaskCreate(tx_task, "router_tx", 4096, NULL, 11, &s_tx_task);
}

void router_log_health(void)
{
    static uint32_t loops, keys, mouse;
    ESP_LOGI("ROUTER", "health: target %d, tx loops %u, keys %u, mouse %u, mouse queue %d",
             s_target + 1, (unsigned)(s_tx_loops - loops), (unsigned)(s_sent_keys - keys),
             (unsigned)(s_sent_mouse - mouse), s_count);
    loops = s_tx_loops;
    keys = s_sent_keys;
    mouse = s_sent_mouse;
}
