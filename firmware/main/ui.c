// BOOT button and RGB LED.
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "led_strip.h"
#include "battery.h"
#include "ble_hid.h"
#include "health.h"
#include "router.h"
#include "config.h"
#include "slots.h"
#include "switcher.h"
#include "ui.h"
#include "usb_guard.h"
#include "usb_input.h"
#include "usb_watch.h"

static const char *TAG = "UI";

#define TICK_MS 20
#define NOTICE_MS 2000

typedef struct {
    uint8_t r, g, b; // percent of LED_LEVEL
} color_t;

static const color_t SLOT_COLOR[MAX_HOSTS] = SLOT_COLORS;
static const color_t OFF = {0, 0, 0}, WHITE = {50, 50, 50}, YELLOW = {100, 70, 0}, RED = {100, 0, 0};
static const color_t ORANGE = {100, 25, 0};

// Set from the USB input task and read in ui_task. 64-bit values are not written in one step
// on this 32-bit CPU, so they go through s_lock.
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static int64_t s_full_until;        // pairing requested, but all slots are taken
static int64_t s_erase_armed_until; // keyboard erase waiting for its confirmation
static int s_erase_slot = -1;
static volatile int s_erase_request = -1; // carried out in ui_task
static int64_t s_erased_until; // confirmation after erasing (ui_task only)

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000;
}

static int64_t read_time(const int64_t *t)
{
    portENTER_CRITICAL(&s_lock);
    const int64_t v = *t;
    portEXIT_CRITICAL(&s_lock);
    return v;
}

void ui_erase_key(void)
{
    const int64_t now = now_ms();
    const int active = switcher_active();
    bool erase = false, armed = false;
    portENTER_CRITICAL(&s_lock);
    if (active >= 0 && now < s_erase_armed_until && s_erase_slot == active) {
        s_erase_armed_until = 0;
        erase = true;
    } else if (active >= 0) {
        s_erase_slot = active;
        s_erase_armed_until = now + ERASE_CONFIRM_MS;
        armed = true;
    }
    portEXIT_CRITICAL(&s_lock);
    if (erase) {
        s_erase_request = active;
    } else if (armed) {
        ESP_LOGW(TAG, "Press Ctrl+Alt+Shift+Backspace again to erase slot %d", active + 1);
    }
}

void ui_pairing_key(void)
{
    const int pairing = ble_hid_pairing_slot();
    const int slot = slots_next_free(pairing >= 0 ? pairing : MAX_HOSTS - 1);
    if (slot >= 0) {
        ble_hid_pairing_start(slot);
    } else {
        const int64_t until = now_ms() + NOTICE_MS;
        portENTER_CRITICAL(&s_lock);
        s_full_until = until;
        portEXIT_CRITICAL(&s_lock);
        ESP_LOGW(TAG, "All slots are taken; erase one first");
    }
}

// Returns how long the button has been held (ms), 0 = released.
static int poll_button(void)
{
    static int held;
    if (gpio_get_level(BUTTON_GPIO) == 0) {
        if (held == 0) {
            ESP_LOGI(TAG, "Button pressed");
        }
        held += TICK_MS;
        return held;
    }
    const int released = held;
    held = 0;
    if (released >= BUTTON_RESET_MS) {
        ESP_LOGW(TAG, "Erasing all stored PCs");
        ble_hid_forget_all();
        s_erased_until = now_ms() + NOTICE_MS;
    } else if (released >= BUTTON_ERASE_MS) {
        // One read: the PC may disconnect (NimBLE runs at a higher priority) between two.
        const int active = switcher_active();
        if (active >= 0) {
            ble_hid_forget(active);
            s_erased_until = now_ms() + NOTICE_MS;
        }
    }
    return 0;
}

static color_t pick_color(int held, int64_t now)
{
    static int last_active = -1;
    static int64_t switched_at = -10000;
    const bool fast = now / 100 % 2;
    const int active = switcher_active();
    if (active != last_active) {
        last_active = active;
        switched_at = now;
    }

    if (held >= BUTTON_RESET_MS || now < s_erased_until) {
        return fast ? RED : WHITE;
    }
    if (held >= BUTTON_ERASE_MS) {
        return WHITE;
    }
    if (now < read_time(&s_erase_armed_until)) {
        return fast ? RED : OFF;
    }
    const int pairing = ble_hid_pairing_slot();
    if (pairing >= 0) {
        return fast ? SLOT_COLOR[pairing] : OFF;
    }
    if (now < read_time(&s_full_until)) {
        return fast ? YELLOW : OFF;
    }
    const bool receiver_missing = !usb_input_ok() && now % 2000 < 100;
    if (active < 0) {
        return receiver_missing ? YELLOW : now / 1000 % 2 ? WHITE : OFF;
    }
    if (now - switched_at < 400) { // confirmation: blink twice after a switch
        return (now - switched_at) / 100 % 2 ? SLOT_COLOR[active] : OFF;
    }
    if (receiver_missing) {
        return YELLOW;
    }
    const int battery = battery_percent(), phase = now % 10000;
    if (battery >= 0 && battery < BATTERY_LOW_PERCENT && (phase < 100 || (phase >= 250 && phase < 350))) {
        return ORANGE; // mouse battery low: two short flashes every 10 s
    }
    return SLOT_COLOR[active];
}

// Every 10 s, so that a freeze can be traced in the serial log: if these lines stop, a task
// is stuck; if they go on, the counters show which part stopped.
static void log_health(void)
{
    ESP_LOGI(TAG, "health: up %lld s, free heap %u (min %u)", esp_timer_get_time() / 1000000,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
    usb_input_log_health();
    usb_watch_log_health();
    usb_guard_log_health();
    router_log_health();
    ble_hid_log_health();
    battery_log_health();
    health_save();
}

static void ui_task(void *arg)
{
    led_strip_handle_t led = arg;
    color_t shown = {255, 255, 255};
    health_watch_task();
    for (uint32_t tick = 0;; tick++) {
        health_alive();
        const int held = poll_button();
        const int erase = s_erase_request;
        if (erase >= 0) {
            s_erase_request = -1;
            ESP_LOGW(TAG, "Erasing slot %d from the keyboard", erase + 1);
            ble_hid_forget(erase);
            s_erased_until = now_ms() + NOTICE_MS;
        }
        const color_t c = pick_color(held, now_ms());
        if (memcmp(&c, &shown, sizeof(c)) != 0) {
            shown = c;
            led_strip_set_pixel(led, 0, c.r * LED_LEVEL / 100, c.g * LED_LEVEL / 100, c.b * LED_LEVEL / 100);
            led_strip_refresh(led);
        }
        if (tick % 10 == 0) {
            ble_hid_tick();
        }
        if (tick % 500 == 499) { // not at once: usb_input starts after this task
            log_health();
        }
        vTaskDelay(pdMS_TO_TICKS(TICK_MS));
    }
}

void ui_start(void)
{
    const gpio_config_t button = {
        .pin_bit_mask = 1ULL << BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&button));

    led_strip_handle_t led;
    const led_strip_config_t strip = {
        .strip_gpio_num = LED_GPIO,
        .max_leds = 1,
        .led_model = LED_MODEL_WS2812,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
    };
    const led_strip_rmt_config_t rmt = {.resolution_hz = 10 * 1000 * 1000};
    ESP_ERROR_CHECK(led_strip_new_rmt_device(&strip, &rmt, &led));
    xTaskCreate(ui_task, "ui", 6144, led, 2, NULL);
}
