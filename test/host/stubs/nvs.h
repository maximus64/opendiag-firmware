/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file nvs.h
 * @brief Host stand-in for the ESP-IDF NVS key-value API.
 *
 * Only the calls the firmware makes, with the ESP-IDF signatures. The store
 * behind them is fakes/fake_nvs.c, which a test can clear.
 */

#pragma once

#include <stdint.h>

#include "esp_err.h"

#define ESP_ERR_NVS_NOT_FOUND 0x1102

typedef uint32_t nvs_handle_t;

typedef enum {
    NVS_READONLY,
    NVS_READWRITE,
} nvs_open_mode_t;

esp_err_t nvs_open(const char *name, nvs_open_mode_t mode,
                   nvs_handle_t *out_handle);
void nvs_close(nvs_handle_t handle);
esp_err_t nvs_get_u8(nvs_handle_t handle, const char *key, uint8_t *out_value);
esp_err_t nvs_set_u8(nvs_handle_t handle, const char *key, uint8_t value);
esp_err_t nvs_commit(nvs_handle_t handle);
