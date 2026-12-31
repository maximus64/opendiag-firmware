/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file elm327_pp.c
 * @brief PP 28 and the two-step AT PP write of ELM327DSL p.71.
 */

#include "elm327_pp.h"
#include <stdbool.h>
#include <string.h>
#include "esp_log.h"
#include "nvs.h"
#include "utility.h"

#define TAG "ELM327_PP"

#define NVS_NAMESPACE "elm327"
#define NVS_KEY_PP28 "pp28"
#define NVS_KEY_PP28_ON "pp28on"

/*
 * Two copies, because p.71 says a change "does not yet enable" the parameter.
 * The pending value is what SV writes and ON copies; the stored value and the
 * enable flag are what survived the last ON or OFF; the active value is what
 * the search reads, and it only moves when the defaults are restored.
 */
static struct {
    uint8_t pending;
    uint8_t stored;
    bool enabled;
    uint8_t active;
} pp28 = {
    ELM327_PP28_DEFAULT,
    ELM327_PP28_DEFAULT,
    false,
    ELM327_PP28_DEFAULT,
};

/** The value a restore makes active: the stored one when ON, else the default.
 */
static uint8_t pp28_effective(void) {
    return pp28.enabled ? pp28.stored : ELM327_PP28_DEFAULT;
}

/** Write the value and its enable flag to NVS, and only then to RAM. */
static int pp28_write(uint8_t value, bool enabled) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);

    if (err == ESP_OK) {
        err = nvs_set_u8(handle, NVS_KEY_PP28, value);
        if (err == ESP_OK) {
            err = nvs_set_u8(handle, NVS_KEY_PP28_ON, enabled ? 1 : 0);
        }
        if (err == ESP_OK) {
            err = nvs_commit(handle);
        }
        nvs_close(handle);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PP 28 not stored: %s", esp_err_to_name(err));
        return -1;
    }

    pp28.stored = value;
    pp28.enabled = enabled;
    return 0;
}

void elm327_pp_load(void) {
    nvs_handle_t handle;
    uint8_t value = ELM327_PP28_DEFAULT;
    uint8_t on = 0;

    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) == ESP_OK) {
        if (nvs_get_u8(handle, NVS_KEY_PP28, &value) != ESP_OK) {
            value = ELM327_PP28_DEFAULT;
        }
        if (nvs_get_u8(handle, NVS_KEY_PP28_ON, &on) != ESP_OK) {
            on = 0;
        }
        nvs_close(handle);
    }

    pp28.stored = value;
    pp28.pending = value;
    pp28.enabled = on != 0;
    elm327_pp_restore_defaults();
}

void elm327_pp_restore_defaults(void) { pp28.active = pp28_effective(); }

uint8_t elm327_pp28_active(void) { return pp28.active; }

int elm327_pp_command(const char *arg) {
    if (strcmp(arg, "28ON") == 0) {
        return pp28_write(pp28.pending, true);
    }
    if (strcmp(arg, "28OFF") == 0) {
        return pp28_write(pp28.stored, false);
    }
    if (strcmp(arg, "FFOFF") == 0) {
        if (pp28_write(ELM327_PP28_DEFAULT, false) != 0) {
            return -1;
        }
        pp28.pending = ELM327_PP28_DEFAULT;
        return 0;
    }

    if (strlen(arg) == 6 && strncmp(arg, "28SV", 4) == 0) {
        uint8_t value;

        if (hex_string_to_u8_array(&arg[4], 2, &value, 1) != 1) {
            return -1;
        }
        pp28.pending = value;
        return 0;
    }

    return -1;
}
