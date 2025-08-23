/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#pragma once

#include "esp_twai.h"
#include "esp_twai_onchip.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Frame buffer size based on TWAI-FD configuration */
#if CONFIG_EXAMPLE_ENABLE_TWAI_FD
#define TWAI_FRAME_BUFFER_SIZE      TWAIFD_FRAME_MAX_LEN
#else
#define TWAI_FRAME_BUFFER_SIZE      TWAI_FRAME_MAX_LEN
#endif

/**
 * @brief Maximum filename length for TWAI logging
 */
#define TWAI_MAX_FILENAME_LEN       128

/**
 * @brief Line buffer size for TWAI frame formatting
 */
#define TWAI_LINE_BUFFER_SIZE       256

/**
 * @brief Maximum path length for file system operations
 */
#define FS_MAX_PATH_LEN             128

#ifdef __cplusplus
}
#endif
