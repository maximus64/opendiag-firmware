/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file idf_stub.c
 * @brief Host implementations behind the ESP-IDF stub headers.
 */

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/ringbuf.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_app_desc.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "fake_clock.h"

/* ------------------------------------------------------------------ *
 * Failure reporting
 * ------------------------------------------------------------------ */

void idf_stub_abort(const char *file, int line, const char *fmt, ...) {
    va_list ap;

    fprintf(stderr, "\nIDF STUB FATAL %s:%d: ", file, line);
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fprintf(stderr, "\n");
    fflush(stderr);

    abort();
}

const char *esp_err_to_name(esp_err_t code) {
    switch (code) {
    case ESP_OK:
        return "ESP_OK";
    case ESP_FAIL:
        return "ESP_FAIL";
    case ESP_ERR_NO_MEM:
        return "ESP_ERR_NO_MEM";
    case ESP_ERR_INVALID_ARG:
        return "ESP_ERR_INVALID_ARG";
    case ESP_ERR_INVALID_STATE:
        return "ESP_ERR_INVALID_STATE";
    case ESP_ERR_INVALID_SIZE:
        return "ESP_ERR_INVALID_SIZE";
    case ESP_ERR_NOT_FOUND:
        return "ESP_ERR_NOT_FOUND";
    case ESP_ERR_NOT_SUPPORTED:
        return "ESP_ERR_NOT_SUPPORTED";
    case ESP_ERR_TIMEOUT:
        return "ESP_ERR_TIMEOUT";
    default:
        return "ESP_ERR_UNKNOWN";
    }
}

/* ------------------------------------------------------------------ *
 * Application descriptor
 * ------------------------------------------------------------------ */

const esp_app_desc_t *esp_app_get_description(void) {
    static const esp_app_desc_t desc = {.version = "host-test"};

    return &desc;
}

int idf_stub_log_enabled(void) {
    static int cached = -1;

    if (cached < 0) {
        const char *v = getenv("TD_VERBOSE");
        cached = (v && *v && strcmp(v, "0") != 0) ? 1 : 0;
    }

    return cached;
}

#define LOG_CAPTURE_SIZE 8192
static char log_capture[LOG_CAPTURE_SIZE];
static size_t log_capture_used;
static bool log_capturing;

void idf_stub_log_capture_start(void) {
    log_capture[0] = '\0';
    log_capture_used = 0;
    log_capturing = true;
}

const char *idf_stub_log_capture_stop(void) {
    log_capturing = false;
    return log_capture;
}

void idf_stub_log_write(char level, const char *tag, const char *fmt, ...) {
    char text[256];
    va_list ap;

    va_start(ap, fmt);
    vsnprintf(text, sizeof(text), fmt, ap);
    va_end(ap);
    if (log_capturing) {
        size_t room = LOG_CAPTURE_SIZE - log_capture_used;
        int n = snprintf(log_capture + log_capture_used, room, "%c (%s) %s\n",
                         level, tag, text);

        if (n > 0)
            log_capture_used += (size_t)n < room ? (size_t)n : room - 1;
    }
    if (idf_stub_log_enabled())
        fprintf(stderr, "%c (%s) %s\n", level, tag, text);
}

/* ------------------------------------------------------------------ *
 * Fake clock
 * ------------------------------------------------------------------ */

static uint32_t g_now_ms;
static uint32_t g_now_sub_us;

uint32_t fake_clock_ms(void) { return g_now_ms; }

void fake_clock_advance_ms(uint32_t ms) { g_now_ms += ms; }

static void timers_disarm(void);

void fake_clock_reset(void) {
    g_now_ms = 0;
    g_now_sub_us = 0;
    timers_disarm();
}

int64_t esp_timer_get_time(void) {
    /* delay_us() busy-waits on this, so every read has to move forward or the
     * caller never leaves the loop. One microsecond per read is enough, and it
     * keeps the microsecond clock consistent with the millisecond one. */
    g_now_sub_us++;
    return (int64_t)g_now_ms * 1000 + g_now_sub_us;
}

/** Move the clock forward to @p target_us, carrying whole milliseconds. */
static void clock_advance_to_us(uint64_t target_us) {
    uint64_t now = (uint64_t)g_now_ms * 1000 + g_now_sub_us;

    if (target_us <= now)
        return;
    g_now_sub_us += (uint32_t)(target_us - now);
    g_now_ms += g_now_sub_us / 1000;
    g_now_sub_us %= 1000;
}

/* ------------------------------------------------------------------ *
 * One-shot timers
 * ------------------------------------------------------------------ */

struct esp_timer {
    esp_timer_create_args_t args;
    bool armed;
    uint64_t due_us;
};

static struct esp_timer g_timers[4];
static unsigned g_timer_count;

esp_err_t esp_timer_create(const esp_timer_create_args_t *args,
                           esp_timer_handle_t *out) {
    if (!args || !args->callback || !out)
        return ESP_ERR_INVALID_ARG;
    if (g_timer_count == sizeof(g_timers) / sizeof(g_timers[0]))
        return ESP_ERR_NO_MEM;
    struct esp_timer *timer = &g_timers[g_timer_count++];
    timer->args = *args;
    timer->armed = false;
    *out = timer;
    return ESP_OK;
}

esp_err_t esp_timer_start_once(esp_timer_handle_t timer, uint64_t timeout_us) {
    if (!timer)
        return ESP_ERR_INVALID_ARG;
    if (timer->armed)
        return ESP_ERR_INVALID_STATE;
    timer->armed = true;
    timer->due_us = (uint64_t)esp_timer_get_time() + timeout_us;
    return ESP_OK;
}

esp_err_t esp_timer_stop(esp_timer_handle_t timer) {
    if (!timer)
        return ESP_ERR_INVALID_ARG;
    if (!timer->armed)
        return ESP_ERR_INVALID_STATE;
    timer->armed = false;
    return ESP_OK;
}

bool fake_esp_timer_armed(esp_timer_handle_t timer, uint64_t *due_us) {
    if (!timer || !timer->armed)
        return false;
    if (due_us)
        *due_us = timer->due_us;
    return true;
}

/* Expiries are on the old clock, which a reset has taken away. */
static void timers_disarm(void) {
    for (unsigned i = 0; i < g_timer_count; i++)
        g_timers[i].armed = false;
}

/** The armed timer that expires first, or NULL. */
static struct esp_timer *earliest_timer(void) {
    struct esp_timer *first = NULL;
    for (unsigned i = 0; i < g_timer_count; i++)
        if (g_timers[i].armed && (!first || g_timers[i].due_us < first->due_us))
            first = &g_timers[i];
    return first;
}

/* ------------------------------------------------------------------ *
 * Tasks
 * ------------------------------------------------------------------ */

static int g_task_starts;
static TaskHandle_t g_current_task;
static TaskHandle_t g_created_task;

void idf_stub_set_current_task(TaskHandle_t task) { g_current_task = task; }
void idf_stub_set_created_task(TaskHandle_t task) { g_created_task = task; }

BaseType_t xTaskCreate(TaskFunction_t fn, const char *name,
                       uint32_t stack_depth, void *param, UBaseType_t priority,
                       TaskHandle_t *created) {
    (void)fn;
    (void)name;
    (void)param;
    (void)stack_depth;
    (void)priority;

    if (created) {
        *created = g_created_task;
    }

    g_task_starts++;

    /* Not started. Tests drive the code a task would run. */
    return pdPASS;
}

int idf_stub_task_starts(void) { return g_task_starts; }

TaskHandle_t xTaskGetCurrentTaskHandle(void) {
    static int the_one_thread;

    return g_current_task ? g_current_task : &the_one_thread;
}

void idf_stub_reset_task_starts(void) { g_task_starts = 0; }

TickType_t xTaskGetTickCount(void) { return (TickType_t)g_now_ms; }

void vTaskDelay(TickType_t ticks) { fake_clock_advance_ms((uint32_t)ticks); }

void vTaskDelete(TaskHandle_t task) {
    /* xTaskCreate() never started anything, so a task deleting itself at the
     * end of its loop has nothing to unwind here. */
    (void)task;
}

void vPortYield(void) {}

/* ------------------------------------------------------------------ *
 * Task notifications
 * ------------------------------------------------------------------ */

static bool g_notify_pending;
static TaskHandle_t g_notified_task;

void vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t *woken) {
    g_notified_task = task;
    g_notify_pending = true;
    if (woken) {
        *woken = pdFALSE;
    }
}

BaseType_t xTaskNotifyGive(TaskHandle_t task) {
    g_notified_task = task;
    g_notify_pending = true;
    return pdPASS;
}

bool idf_stub_notify_pending(void) { return g_notify_pending; }

TaskHandle_t idf_stub_notified_task(void) { return g_notified_task; }

void idf_stub_notify_reset(void) {
    g_notify_pending = false;
    g_notified_task = NULL;
}

uint32_t ulTaskNotifyTake(BaseType_t clear_on_exit, TickType_t ticks_to_wait) {
    if (!g_notify_pending) {
        /* Nothing pending: this is where a real task would have blocked,
         * until the first armed timer fired or the wait ran out. */
        struct esp_timer *timer = earliest_timer();
        uint64_t now = (uint64_t)g_now_ms * 1000 + g_now_sub_us;
        if (timer && (ticks_to_wait == portMAX_DELAY ||
                      timer->due_us <= now + (uint64_t)ticks_to_wait * 1000)) {
            clock_advance_to_us(timer->due_us);
            timer->armed = false;
            timer->args.callback(timer->args.arg);
        } else if (ticks_to_wait == portMAX_DELAY) {
            idf_stub_abort(__FILE__, __LINE__,
                           "blocking wait with portMAX_DELAY and no "
                           "notification pending would never return under "
                           "test");
        } else {
            fake_clock_advance_ms((uint32_t)ticks_to_wait);
        }
    }
    if (!g_notify_pending)
        return 0;
    if (clear_on_exit)
        g_notify_pending = false;
    return 1;
}

/* ------------------------------------------------------------------ *
 * Mutexes
 * ------------------------------------------------------------------ */

static int g_lock_balance;
static int g_mutex_token;

SemaphoreHandle_t xSemaphoreCreateMutex(void) {
    /* Any distinct non-NULL pointer will do; nothing dereferences it. */
    return (SemaphoreHandle_t)&g_mutex_token;
}

void vSemaphoreDelete(SemaphoreHandle_t sem) { (void)sem; }

BaseType_t xSemaphoreTake(SemaphoreHandle_t sem, TickType_t timeout) {
    (void)timeout;

    if (!sem) {
        idf_stub_abort(__FILE__, __LINE__, "take on a NULL semaphore");
    }

    g_lock_balance++;
    return pdTRUE;
}

BaseType_t xSemaphoreGive(SemaphoreHandle_t sem) {
    if (!sem) {
        idf_stub_abort(__FILE__, __LINE__, "give on a NULL semaphore");
    }

    g_lock_balance--;
    return pdTRUE;
}

int idf_stub_lock_balance(void) { return g_lock_balance; }

/* ------------------------------------------------------------------ *
 * Byte-mode ring buffer
 * ------------------------------------------------------------------ */

struct ringbuf_stub {
    uint8_t *buf;
    size_t cap;
    size_t head;  /* Write cursor */
    size_t tail;  /* Read cursor */
    size_t count; /* Bytes held */
    size_t lent;  /* Bytes handed out and not yet returned */
};

RingbufHandle_t xRingbufferCreateWithCaps(size_t size, RingbufferType_t type,
                                          uint32_t caps) {
    struct ringbuf_stub *rb;

    (void)caps;

    if (type != RINGBUF_TYPE_BYTEBUF) {
        idf_stub_abort(__FILE__, __LINE__,
                       "only RINGBUF_TYPE_BYTEBUF is stubbed (got %d)", type);
    }
    if (size == 0) {
        return NULL;
    }

    rb = calloc(1, sizeof(*rb));
    if (!rb) {
        return NULL;
    }

    rb->buf = calloc(1, size);
    if (!rb->buf) {
        free(rb);
        return NULL;
    }

    rb->cap = size;
    return rb;
}

void vRingbufferDeleteWithCaps(RingbufHandle_t rb) {
    if (!rb) {
        return;
    }
    free(rb->buf);
    free(rb);
}

BaseType_t xRingbufferSend(RingbufHandle_t rb, const void *data, size_t size,
                           TickType_t timeout) {
    const uint8_t *src = data;

    (void)timeout;

    if (!rb || !data || size == 0) {
        return pdFALSE;
    }

    if (rb->count + size > rb->cap) {
        /* A blocking send into a full buffer is a deadlock on target unless
         * some *other* task drains it. Tests are single threaded, so if the
         * caller is also the drainer it would wait on itself forever. Say so
         * loudly rather than quietly dropping the data, which would hide a
         * target hang behind a merely truncated host result. */
        if (timeout == portMAX_DELAY) {
            idf_stub_abort(__FILE__, __LINE__,
                           "blocking send of %zu bytes into a full %zu byte "
                           "ring buffer: this deadlocks on target",
                           size, rb->cap);
        }
        return pdFALSE;
    }

    for (size_t i = 0; i < size; i++) {
        rb->buf[rb->head] = src[i];
        rb->head = (rb->head + 1) % rb->cap;
    }
    rb->count += size;

    return pdTRUE;
}

void *xRingbufferReceiveUpTo(RingbufHandle_t rb, size_t *item_size,
                             TickType_t timeout, size_t wanted) {
    size_t n;

    if (item_size) {
        *item_size = 0;
    }

    if (!rb || wanted == 0) {
        return NULL;
    }

    if (rb->lent) {
        idf_stub_abort(__FILE__, __LINE__,
                       "receive while %zu bytes are still lent out; the "
                       "previous item was never returned",
                       rb->lent);
    }

    if (rb->count == 0) {
        /* This is where a real task would have blocked. Charge the wait to the
         * fake clock so the caller's timeout loop makes progress. */
        if (timeout == portMAX_DELAY) {
            idf_stub_abort(__FILE__, __LINE__,
                           "blocking receive with portMAX_DELAY on an empty "
                           "buffer would never return under test");
        }
        fake_clock_advance_ms((uint32_t)timeout);
        return NULL;
    }

    n = rb->count < wanted ? rb->count : wanted;

    /* Return a contiguous run, as the real byte buffer does. A caller that
     * assumes one receive drains everything breaks here too. */
    if (rb->tail + n > rb->cap) {
        n = rb->cap - rb->tail;
    }

    rb->lent = n;
    if (item_size) {
        *item_size = n;
    }

    return &rb->buf[rb->tail];
}

void vRingbufferReturnItem(RingbufHandle_t rb, void *item) {
    (void)item;

    if (!rb || rb->lent == 0) {
        return;
    }

    rb->tail = (rb->tail + rb->lent) % rb->cap;
    rb->count -= rb->lent;
    rb->lent = 0;
}

/* ------------------------------------------------------------------ *
 * Capability-aware allocator
 * ------------------------------------------------------------------ */

size_t idf_stub_heap_limit = (size_t)-1;
size_t idf_stub_heap_used;
int idf_stub_heap_live;

/* The size sits in front of the block so a free can give it back. */
#define HEAP_HEADER 16u
uint32_t idf_stub_heap_last_caps;

void *heap_caps_malloc(size_t size, uint32_t caps) {
    idf_stub_heap_last_caps = caps;
    if (size > idf_stub_heap_limit)
        return NULL;
    unsigned char *block = malloc(HEAP_HEADER + (size ? size : 1));

    if (!block)
        return NULL;
    memcpy(block, &size, sizeof(size));
    idf_stub_heap_live++;
    idf_stub_heap_used += size;
    return block + HEAP_HEADER;
}

void heap_caps_free(void *ptr) {
    if (!ptr)
        return;
    unsigned char *block = (unsigned char *)ptr - HEAP_HEADER;
    size_t size;

    memcpy(&size, block, sizeof(size));
    idf_stub_heap_live--;
    idf_stub_heap_used -= size;
    free(block);
}

void idf_stub_heap_reset(void) {
    idf_stub_heap_limit = (size_t)-1;
    idf_stub_heap_used = 0;
    idf_stub_heap_live = 0;
    idf_stub_heap_last_caps = 0;
}
