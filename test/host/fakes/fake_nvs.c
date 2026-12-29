/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file fake_nvs.c
 * @brief In-memory NVS, implementing the calls in stubs/nvs.h.
 */

#include "fake_nvs.h"

#include <stdbool.h>
#include <string.h>

#include "nvs.h"

#define MAX_ENTRIES 16
#define MAX_OPEN 4
#define NAME_CAP 16

typedef struct {
    char ns[NAME_CAP];
    char key[NAME_CAP];
    uint8_t value;
} entry_t;

static struct {
    entry_t entries[MAX_ENTRIES];
    int count;
    char open_ns[MAX_OPEN][NAME_CAP];
    bool open[MAX_OPEN];
    bool fail_writes;
} g;

void fake_nvs_reset(void) { memset(&g, 0, sizeof(g)); }

void fake_nvs_fail_writes(bool fail) { g.fail_writes = fail; }

static entry_t *find(const char *ns, const char *key) {
    for (int i = 0; i < g.count; i++) {
        if (strcmp(g.entries[i].ns, ns) == 0 &&
            strcmp(g.entries[i].key, key) == 0) {
            return &g.entries[i];
        }
    }
    return NULL;
}

bool fake_nvs_has(const char *ns, const char *key) {
    return find(ns, key) != NULL;
}

esp_err_t nvs_open(const char *name, nvs_open_mode_t mode,
                   nvs_handle_t *out_handle) {
    (void)mode;
    for (int i = 0; i < MAX_OPEN; i++) {
        if (!g.open[i]) {
            g.open[i] = true;
            strncpy(g.open_ns[i], name, NAME_CAP - 1);
            g.open_ns[i][NAME_CAP - 1] = '\0';
            *out_handle = (nvs_handle_t)(i + 1);
            return ESP_OK;
        }
    }
    return ESP_ERR_NO_MEM;
}

void nvs_close(nvs_handle_t handle) {
    if (handle >= 1 && handle <= MAX_OPEN) {
        g.open[handle - 1] = false;
    }
}

esp_err_t nvs_get_u8(nvs_handle_t handle, const char *key, uint8_t *out_value) {
    entry_t *entry;

    if (handle < 1 || handle > MAX_OPEN || !g.open[handle - 1]) {
        return ESP_ERR_INVALID_ARG;
    }
    entry = find(g.open_ns[handle - 1], key);
    if (!entry) {
        return ESP_ERR_NVS_NOT_FOUND;
    }
    *out_value = entry->value;
    return ESP_OK;
}

esp_err_t nvs_set_u8(nvs_handle_t handle, const char *key, uint8_t value) {
    entry_t *entry;

    if (handle < 1 || handle > MAX_OPEN || !g.open[handle - 1]) {
        return ESP_ERR_INVALID_ARG;
    }
    if (g.fail_writes) {
        return ESP_FAIL;
    }

    entry = find(g.open_ns[handle - 1], key);
    if (!entry) {
        if (g.count >= MAX_ENTRIES) {
            return ESP_ERR_NO_MEM;
        }
        entry = &g.entries[g.count++];
        strncpy(entry->ns, g.open_ns[handle - 1], NAME_CAP - 1);
        strncpy(entry->key, key, NAME_CAP - 1);
    }
    entry->value = value;
    return ESP_OK;
}

esp_err_t nvs_commit(nvs_handle_t handle) {
    if (handle < 1 || handle > MAX_OPEN || !g.open[handle - 1]) {
        return ESP_ERR_INVALID_ARG;
    }
    return g.fail_writes ? ESP_FAIL : ESP_OK;
}
