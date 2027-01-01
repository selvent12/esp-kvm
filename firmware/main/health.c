// Incident history in flash, controlled restart and the task watchdog.
#include <assert.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_app_desc.h"
#include "esp_attr.h"
#include "esp_cpu_utils.h"
#include "esp_debug_helpers.h"
#include "esp_log.h"
#include "esp_private/freertos_debug.h"
#include "esp_private/panic_internal.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "nvs.h"
#include "xtensa_context.h"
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
                                        "BLE stalled", "USB errors", "USB revived", "USB does not answer",
                                        "USB port state", "no USB devices", "USB channels"};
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

// ---------------------------------------------------------------- where it crashed
// Only code addresses, a task name and the error text: no memory contents, which could hold
// typed keys. Written while crashing to memory that survives the restart, then moved to flash.

#define CRASHES 4
#define CRASH_DEPTH 20
#define CRASH_MAGIC 0x4B564D43

typedef struct {
    uint32_t magic;
    uint32_t boot, uptime;
    char version[32]; // the .elf the addresses belong to
    char task[16];
    char text[120];
    uint32_t pc[CRASH_DEPTH];
} crash_t;

static RTC_NOINIT_ATTR crash_t s_crash;
static crash_t s_crashes[CRASHES]; // newest first
static bool s_crash_noted;

#define MAX_WATCHED 12
static struct {
    const char *name;
    TaskHandle_t task;
} s_watched[MAX_WATCHED];
static volatile int s_num_watched;

static void begin_crash(const char *task, const char *text)
{
    s_crash_noted = true;
    memset(&s_crash, 0, sizeof(s_crash));
    s_crash.boot = s_history.boots;
    s_crash.uptime = esp_timer_get_time() / 1000000;
    strlcpy(s_crash.version, esp_app_get_description()->version, sizeof(s_crash.version));
    strlcpy(s_crash.task, task ? task : "?", sizeof(s_crash.task));
    strlcpy(s_crash.text, text ? text : "", sizeof(s_crash.text));
    s_crash.magic = CRASH_MAGIC;
}

static void note_backtrace(esp_backtrace_frame_t frame)
{
    s_crash.pc[0] = esp_cpu_process_stack_pc(frame.pc);
    for (int i = 1; i < CRASH_DEPTH && frame.next_pc != 0 && esp_backtrace_get_next_frame(&frame); i++) {
        s_crash.pc[i] = esp_cpu_process_stack_pc(frame.pc);
    }
}

// The watchdog names what did not report in: "\n - ", name, " (CPU n)". The first name counts.
static void on_stuck_name(void *opaque, const char *msg)
{
    const char **state = opaque; // [0]: previous message, [1]: the name
    if (state[0] && !state[1] && strcmp(state[0], "\n - ") == 0) {
        state[1] = msg;
    }
    state[0] = msg;
}

// Called by the task watchdog, in its interrupt, before it restarts the board. The crash itself
// would only show what was running, not the task that is stuck.
void esp_task_wdt_isr_user_handler(void)
{
    const char *state[2] = {NULL, NULL};
    esp_task_wdt_print_triggered_tasks(on_stuck_name, state, NULL);
    begin_crash(state[1], "stuck for 10 s");
    for (int i = 0; i < s_num_watched && state[1]; i++) {
        const TaskHandle_t task = s_watched[i].task;
        TaskSnapshot_t snapshot;
        if (strcmp(s_watched[i].name, state[1]) != 0 || task == xTaskGetCurrentTaskHandleForCore(0)
                || task == xTaskGetCurrentTaskHandleForCore(1) || vTaskGetSnapshot(task, &snapshot) != pdTRUE) {
            continue; // a running task has no saved registers
        }
        esp_backtrace_frame_t frame = {0};
        const XtExcFrame *exc = (const XtExcFrame *)snapshot.pxTopOfStack;
        if (exc->exit != 0) { // interrupted
            frame.pc = exc->pc;
            frame.sp = exc->a1;
            frame.next_pc = exc->a0;
        } else {              // waiting
            const XtSolFrame *sol = (const XtSolFrame *)snapshot.pxTopOfStack;
            frame.pc = sol->pc;
            frame.sp = sol->a1;
            frame.next_pc = sol->a0;
        }
        note_backtrace(frame);
        break;
    }
}

void __real_esp_panic_handler(panic_info_t *info);

void __wrap_esp_panic_handler(panic_info_t *info)
{
    if (!s_crash_noted) { // not for the watchdog, nor again if this code itself crashes
        begin_crash(pcTaskGetName(xTaskGetCurrentTaskHandleForCore(info->core)),
                    g_panic_abort ? g_panic_abort_details : info->reason);
        const XtExcFrame *exc = info->frame;
        note_backtrace((esp_backtrace_frame_t) {.pc = exc->pc, .sp = exc->a1, .next_pc = exc->a0});
    }
    __real_esp_panic_handler(info);
}

static void print_crash(const crash_t *c)
{
    char line[CRASH_DEPTH * 11 + 1] = "";
    for (int i = 0, n = 0; i < CRASH_DEPTH && c->pc[i]; i++) {
        n += snprintf(line + n, sizeof(line) - n, " 0x%08x", (unsigned)c->pc[i]);
    }
    ESP_LOGW(TAG, "crash: start %u, after %u s, version %.32s, task %.16s: %.120s", (unsigned)c->boot,
             (unsigned)c->uptime, c->version, c->task, c->text);
    ESP_LOGW(TAG, "crash:  at%s", line);
}

// After health_start has read the history.
static void load_crashes(bool crashed)
{
    nvs_handle_t nvs;
    if (nvs_open("health", NVS_READWRITE, &nvs) != ESP_OK) {
        return;
    }
    size_t len = sizeof(s_crashes);
    if (nvs_get_blob(nvs, "crashes", s_crashes, &len) != ESP_OK || len != sizeof(s_crashes)) {
        memset(s_crashes, 0, sizeof(s_crashes));
    }
    if (crashed && s_crash.magic == CRASH_MAGIC) {
        memmove(&s_crashes[1], &s_crashes[0], sizeof(s_crashes) - sizeof(s_crashes[0]));
        s_crashes[0] = s_crash;
        if (nvs_set_blob(nvs, "crashes", s_crashes, sizeof(s_crashes)) != ESP_OK || nvs_commit(nvs) != ESP_OK) {
            ESP_LOGE(TAG, "Could not save the crash");
        }
    }
    nvs_close(nvs);
    s_crash.magic = 0;
    for (int i = CRASHES - 1; i >= 0; i--) {
        if (s_crashes[i].magic == CRASH_MAGIC) {
            print_crash(&s_crashes[i]);
        }
    }
}

// ----------------------------------------------------------------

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
        load_crashes(true);
    } else {
        load_crashes(false);
    }
}

void health_restart(restart_why_t why)
{
    ESP_LOGE(TAG, "Restarting the board, reason %d", why);
    health_record(INCIDENT_RESTART, why);
    health_save();
    esp_restart();
}

static void remember_task(const char *name)
{
    portENTER_CRITICAL(&s_lock);
    if (s_num_watched < MAX_WATCHED) {
        s_watched[s_num_watched].name = name;
        s_watched[s_num_watched].task = xTaskGetCurrentTaskHandle();
        s_num_watched = s_num_watched + 1;
    }
    portEXIT_CRITICAL(&s_lock);
}

void health_watch_task(void)
{
    remember_task(pcTaskGetName(NULL));
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
}

esp_task_wdt_user_handle_t health_watch_user(const char *name)
{
    esp_task_wdt_user_handle_t user;
    remember_task(name);
    ESP_ERROR_CHECK(esp_task_wdt_add_user(name, &user));
    return user;
}

void health_alive(void)
{
    esp_task_wdt_reset();
}
