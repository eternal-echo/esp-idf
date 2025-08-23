/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#pragma once

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "twai_utils_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief LittleFS mount point path
 */
#define LITTLEFS_MOUNT_POINT "/storage"
#define FS_MOUNT_POINT LITTLEFS_MOUNT_POINT

/**
 * @brief Maximum path length for LittleFS files
 */
#define FS_MAX_PATH_LEN 128

/**
 * @brief Initialize file system (global, call once)
 *
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t fs_init(void);

/**
 * @brief Check if file system is mounted
 *
 * @return true if mounted, false otherwise
 */
bool fs_is_mounted(void);

/**
 * @brief Deinitialize file system (global, call once)
 *
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t fs_deinit(void);

/**
 * @brief Open file with automatic path resolution
 *
 * @param filename Filename to open (relative paths are resolved to mount point)
 * @param mode File open mode ("a" for append/write, "r" for read)
 * @return FILE* handle on success, NULL on failure
 */
FILE* fs_open(const char* filename, const char* mode);

/**
 * @brief Save a TWAI frame to file
 *
 * @param file File handle
 * @param timestamp_us Timestamp in microseconds
 * @param controller_id TWAI controller ID
 * @param frame TWAI frame to save
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t fs_save_frame(FILE* file, uint64_t timestamp_us,
                        int controller_id, const twai_frame_t* frame);

/**
 * @brief Read a TWAI frame from file
 *
 * @param file File handle
 * @param timestamp_us Pointer to store parsed timestamp (can be NULL)
 * @param controller_id Pointer to store controller ID (can be NULL)
 * @param frame Pointer to store parsed TWAI frame (must have buffer set)
 * @return ESP_OK on success, ESP_ERR_NOT_FOUND at EOF, other error codes on parse error
 */
esp_err_t fs_read_frame(FILE* file, uint64_t* timestamp_us,
                        int* controller_id, twai_frame_t* frame);

/**
 * @brief List files in the file system
 *
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t fs_list_files(void);

#ifdef __cplusplus
}
#endif
