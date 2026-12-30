// Just enough of ESP-IDF and FreeRTOS to run firmware files on a PC, with a virtual clock.
#pragma once
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_INVALID_STATE 0x103
#define ESP_ERR_NOT_FINISHED 0x10C
#define ESP_ERROR_CHECK(x) assert((x) == ESP_OK)
#define ESP_LOGE(...) ((void)0)
#define ESP_LOGW(...) ((void)0)
#define ESP_LOGI(...) ((void)0)
#define esp_err_to_name(e) ((void)(e), "")

typedef void *TaskHandle_t;
typedef struct { int size, max, n; unsigned char data[128][80]; } queue_t;
typedef queue_t *QueueHandle_t;
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(l) ((void)(l))
#define portEXIT_CRITICAL(l) ((void)(l))
#define pdMS_TO_TICKS(t) (t)
#define portMAX_DELAY 0x7FFFFFFF
#define pdTRUE 1
#define xTaskCreate(...) 1
#define xTaskCreatePinnedToCore(...) 1
extern bool notified;
#define xTaskNotifyGive(t) ((void)(t), notified = true)
#define xTaskGetCurrentTaskHandle() NULL

extern int64_t clock_us;
void vTaskDelay(int ms);
int ulTaskNotifyTake(int clear, int ms);
static inline int64_t esp_timer_get_time(void) { return clock_us; }

static queue_t queues[4];
static int num_queues;
static inline QueueHandle_t xQueueCreate(int max, int size)
{
    assert(max <= 128 && size <= 80 && num_queues < 4);
    queue_t *q = &queues[num_queues++];
    q->max = max;
    q->size = size;
    return q;
}
static inline int xQueueSend(QueueHandle_t q, const void *item, int wait)
{
    (void)wait;
    if (q->n == q->max) {
        return 0;
    }
    memcpy(q->data[q->n++], item, q->size);
    return pdTRUE;
}
static inline int xQueueReceive(QueueHandle_t q, void *item, int wait)
{
    (void)wait;
    if (!q->n) {
        return 0;
    }
    memcpy(item, q->data[0], q->size);
    memmove(q->data[0], q->data[1], --q->n * sizeof(q->data[0]));
    return pdTRUE;
}
static inline void xQueueReset(QueueHandle_t q) { q->n = 0; }
static inline int uxQueueMessagesWaiting(QueueHandle_t q) { return q->n; }
