// Incident history in flash, controlled restart and the task watchdog.
#include <assert.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "nvs.h"
#include "health.h"

static const char *TAG = "HEALTH";

#define HISTORY 24

typedef struct {
    uint32_t boot;   // which start of the board
    uint32_t uptime; // seconds
    uint32_t kind;
    uint32_t value;
} entry_t;

typedef struct {
    uint32_t boots;
    uint32_t next; // total recorded; the entry goes to next % HISTORY
    entry_t entries[HISTORY];
} history_t;

static history_t s_history;
static bool s_changed;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_save_lock;

static const char *kind_name(uint32_t kind)
{
    static const char *const names[] = {"?", "unexpected reset", "restarted by the firmware", "PC disconnected",
                                        "BLE stalled", "USB errors", "USB revived"};
    return names[kind < sizeof(names) / sizeof(names[0]) ? kind : 0];
}

void health_record(incident_t kind, uint32_t value)
{
    const uint32_t uptime = esp_timer_get_time() / 1000000;
    portENTER_CRITICAL(&s_lock);
    s_history.entries[s_history.next++ % HISTORY] = (entry_t) {s_history.boots, uptime, kind, value};
    s_changed = true;
    portEXIT_CRITICAL(&s_lock);
}

void health_save(void)
{
    static history_t copy; // too big for the stack; guarded by s_save_lock
    if (xSemaphoreTake(s_save_lock, pdMS_TO_TICKS(1000)) != pdTRUE) {
        return;
    }
    portENTER_CRITICAL(&s_lock);
    const bool changed = s_changed;
    s_changed = false;
    copy = s_history;
    portEXIT_CRITICAL(&s_lock);
    nvs_handle_t nvs;
    if (changed && nvs_open("health", NVS_READWRITE, &nvs) == ESP_OK) {
        if (nvs_set_blob(nvs, "history", &copy, sizeof(copy)) != ESP_OK || nvs_commit(nvs) != ESP_OK) {
            ESP_LOGE(TAG, "Could not save the history");
        }
        nvs_close(nvs);
    }
    xSemaphoreGive(s_save_lock);
}

void health_start(void)
{
    s_save_lock = xSemaphoreCreateMutex();
    assert(s_save_lock);
    nvs_handle_t nvs;
    if (nvs_open("health", NVS_READONLY, &nvs) == ESP_OK) {
        size_t len = sizeof(s_history);
        if (nvs_get_blob(nvs, "history", &s_history, &len) != ESP_OK || len != sizeof(s_history)) {
            memset(&s_history, 0, sizeof(s_history));
        }
        nvs_close(nvs);
    }
    for (uint32_t i = s_history.next > HISTORY ? s_history.next - HISTORY : 0; i < s_history.next; i++) {
        const entry_t *e = &s_history.entries[i % HISTORY];
        ESP_LOGW(TAG, "history: start %u, after %u s: %s, 0x%x", (unsigned)e->boot, (unsigned)e->uptime,
                 kind_name(e->kind), (unsigned)e->value);
    }
    const esp_reset_reason_t reason = esp_reset_reason();
    s_history.boots++;
    s_changed = true;
    ESP_LOGW(TAG, "start %u, reset reason %d", (unsigned)s_history.boots, reason);
    // ESP_RST_SW is recorded by health_restart, before it restarts.
    if (reason != ESP_RST_POWERON && reason != ESP_RST_EXT && reason != ESP_RST_SW && reason != ESP_RST_USB) {
        health_record(INCIDENT_RESET, reason);
    }
}

void health_restart(restart_why_t why)
{
    ESP_LOGE(TAG, "Restarting the board, reason %d", why);
    health_record(INCIDENT_RESTART, why);
    health_save();
    esp_restart();
}

void health_watch_task(void)
{
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
}

void health_alive(void)
{
    esp_task_wdt_reset();
}
