/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#include "fs_utils.h"
#include "cmd_twai_internal.h"
#include "twai_utils_parser.h"
#include <string.h>
#include <dirent.h>
#include "esp_littlefs.h"
#include "esp_log.h"
#include "esp_check.h"

static const char *TAG = "fs_utils";
static bool g_fs_mounted = false; // Global filesystem state - exactly one

esp_err_t fs_init(void)
{
    if (g_fs_mounted) {
        ESP_LOGW(TAG, "File system already mounted");
        return ESP_OK;
    }

    // Find the partition with the label "storage"
    const esp_partition_t* partition = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_LITTLEFS, "storage");
    if (partition != NULL) {
        ESP_LOGI(TAG, "Partition found");
    } else {
        ESP_LOGW(TAG, "Partition with label 'storage' not found");
        // List all partitions
        esp_partition_iterator_t it = esp_partition_find(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, NULL);
        while (it != NULL) {
            const esp_partition_t* part = esp_partition_get(it);
            ESP_LOGI(TAG, "Partition: %s, type: %d, subtype: %d, offset: 0x%06X, size: 0x%X (%u KB)", part->label, part->type, part->subtype, part->address, part->size, part->size / 1024);
            it = esp_partition_next(it);
        }

        return ESP_ERR_NOT_FOUND;
    }

    // Get the size of the partition
    size_t partition_size = partition->size;
    ESP_LOGI(TAG, "Partition size: %d", partition_size);

    esp_vfs_littlefs_conf_t conf = {
        .base_path = LITTLEFS_MOUNT_POINT,
        .partition_label = "storage",
        .format_if_mount_failed = true,
        .dont_mount = false,
    };

    esp_err_t ret = esp_vfs_littlefs_register(&conf);
    ESP_RETURN_ON_ERROR(ret, TAG, "Failed to initialize filesystem (%s)", esp_err_to_name(ret));

    g_fs_mounted = true;
    ESP_LOGI(TAG, "File system mounted");
    return ESP_OK;
}

esp_err_t fs_deinit(void)
{
    if (!g_fs_mounted) {
        return ESP_OK;
    }

    esp_err_t ret = esp_vfs_littlefs_unregister("storage");
    if (ret == ESP_OK) {
        g_fs_mounted = false;
        ESP_LOGI(TAG, "File system unmounted");
    }
    return ret;
}

bool fs_is_mounted(void)
{
    return g_fs_mounted;
}

FILE* fs_open(const char* filename, const char* mode)
{
    if (!filename || !mode) {
        return NULL;
    }

    if (!g_fs_mounted) {
        ESP_LOGE(TAG, "File system not mounted");
        return NULL;
    }

    // Build full path
    char full_path[FS_MAX_PATH_LEN];
    if (strncmp(filename, FS_MOUNT_POINT, strlen(FS_MOUNT_POINT)) != 0) {
        snprintf(full_path, sizeof(full_path), "%s/%s", FS_MOUNT_POINT, filename);
    } else {
        strncpy(full_path, filename, sizeof(full_path) - 1);
        full_path[sizeof(full_path) - 1] = '\0';
    }

    // Open file with specified mode
    FILE* file = fopen(full_path, mode);
    if (!file) {
        ESP_LOGE(TAG, "Failed to open file: %s", full_path);
        return NULL;
    }

    ESP_LOGI(TAG, "File opened: %s (mode: %s)", full_path, mode);
    return file;
}

esp_err_t fs_save_frame(FILE* file, uint64_t timestamp_us,
                        int controller_id, const twai_frame_t* frame)
{
    if (!file || !frame) {
        return ESP_ERR_INVALID_ARG;
    }

    // Format frame using local buffer
    char line_buffer[TWAI_LINE_BUFFER_SIZE];
    format_dump_frame(frame, timestamp_us, controller_id,
                      line_buffer, sizeof(line_buffer));

    // Write to file
    fputs(line_buffer, file);
    fflush(file);

    return ESP_OK;
}

esp_err_t fs_read_frame(FILE* file, uint64_t* timestamp_us,
                        int* controller_id, twai_frame_t* frame)
{
    if (!file || !frame) {
        return ESP_ERR_INVALID_ARG;
    }

    // Read line using local buffer
    char line_buffer[TWAI_LINE_BUFFER_SIZE];
    if (fgets(line_buffer, sizeof(line_buffer), file) == NULL) {
        return ESP_ERR_NOT_FOUND;
    }

    // Parse
    uint64_t parsed_timestamp;
    int parsed_controller_id;
    int parse_result = parse_dump_frame(line_buffer, &parsed_timestamp, &parsed_controller_id, frame);
    if (parse_result != PARSE_OK) {
        return ESP_ERR_INVALID_ARG;
    }

    if (timestamp_us) {
        *timestamp_us = parsed_timestamp;
    }
    if (controller_id) {
        *controller_id = parsed_controller_id;
    }
    return ESP_OK;
}

esp_err_t fs_list_files(void)
{
    if (!g_fs_mounted) {
        ESP_LOGE(TAG, "File system not mounted");
        return ESP_ERR_INVALID_STATE;
    }

    DIR* dir = opendir(FS_MOUNT_POINT);
    if (!dir) {
        ESP_LOGE(TAG, "Failed to open directory: %s", FS_MOUNT_POINT);
        return ESP_FAIL;
    }

    printf("Files in storage:\n");
    printf("%-20s %8s\n", "Name", "Size");
    printf("%-20s %8s\n", "----", "----");

    struct dirent* entry;
    int file_count = 0;
    long total_size = 0;

    while ((entry = readdir(dir)) != NULL) {
        if (entry->d_type == DT_REG) {  // Regular file
            // Use fs_open which handles path construction safely
            FILE* file = fs_open(entry->d_name, "r");
            long file_size = 0;
            if (file) {
                fseek(file, 0, SEEK_END);
                file_size = ftell(file);
                fclose(file);
                total_size += file_size;
            }

            printf("%-20s %8ld\n", entry->d_name, file_size);
            file_count++;
        }
    }
    closedir(dir);

    if (file_count == 0) {
        printf("No files found. Use 'twai_dump -l <filename>' to create log files.\n");
    } else {
        printf("\nTotal: %d files, %ld bytes\n", file_count, total_size);
    }

    return ESP_OK;
}
