/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file fake_nvs.h
 * @brief In-memory stand-in for the NVS key-value store behind nvs.h.
 *
 * Values persist across calls for the life of the test binary, which is what
 * lets a test write a parameter, "power cycle" the front-end, and read it
 * back. fake_nvs_reset() clears the store between cases.
 */

#pragma once

#include <stdbool.h>

/** Forget every stored value. */
void fake_nvs_reset(void);

/** Makes every write (set and commit) fail, to exercise a full or read-only
 * store. */
void fake_nvs_fail_writes(bool fail);

/** Whether a value is stored under @p ns / @p key. */
bool fake_nvs_has(const char *ns, const char *key);
