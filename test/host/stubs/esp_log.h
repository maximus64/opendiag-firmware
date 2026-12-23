/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file esp_log.h
 * @brief Host stand-in for the ESP-IDF logging macros.
 *
 * Logs are suppressed by default so a passing run is quiet. Set TD_VERBOSE=1
 * in the environment to see them, which is usually the fastest way to find out
 * what a failing firmware path decided to do.
 */

#pragma once

#include <stdio.h>

/** True when TD_VERBOSE is set in the environment. */
int idf_stub_log_enabled(void);

/** Records one log line for a capture in progress, and prints it when
 *  TD_VERBOSE is set. The attribute has the compiler check each log call's
 *  arguments against its format string, as ESP-IDF's own macros do. */
void idf_stub_log_write(char level, const char *tag, const char *fmt, ...)
    __attribute__((format(printf, 3, 4)));

/** Starts recording log lines, discarding any recorded before. */
void idf_stub_log_capture_start(void);

/** Stops recording. Returns the lines recorded, one per log call, as
 *  "<level> (<tag>) <text>\n". Lines past the end of the buffer are dropped. */
const char *idf_stub_log_capture_stop(void);

#define IDF_STUB_LOG(level, tag, fmt, ...)                                     \
    idf_stub_log_write(level, tag, fmt, ##__VA_ARGS__)

#define ESP_LOGE(tag, fmt, ...) IDF_STUB_LOG('E', tag, fmt, ##__VA_ARGS__)
#define ESP_LOGW(tag, fmt, ...) IDF_STUB_LOG('W', tag, fmt, ##__VA_ARGS__)
#define ESP_LOGI(tag, fmt, ...) IDF_STUB_LOG('I', tag, fmt, ##__VA_ARGS__)
#define ESP_LOGD(tag, fmt, ...) IDF_STUB_LOG('D', tag, fmt, ##__VA_ARGS__)
#define ESP_LOGV(tag, fmt, ...) IDF_STUB_LOG('V', tag, fmt, ##__VA_ARGS__)
