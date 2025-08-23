/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "argtable3/argtable3.h"
#include "esp_log.h"
#include "esp_console.h"
#include "esp_err.h"
#include "cmd_twai_internal.h"
#include "fs_utils.h"
#include "twai_utils_parser.h"
#include "twai_utils_defs.h"

/** @brief Command line arguments structure */
static struct {
    struct arg_str *filename;       /**< Log file to play: <filename> */
    struct arg_lit *verbose;        /**< Verbose option: -v */
    struct arg_lit *list;           /**< List files option: -l, --list */
    struct arg_end *end;
} twai_player_args;

static const char *TAG = "cmd_twai_player";

/**
 * @brief Command handler for twai_player command
 *
 * @param[in] argc Argument count
 * @param[in] argv Argument vector
 *
 * @return @c ESP_OK on success, error code on failure
 */
static int twai_player_handler(int argc, char **argv)
{
    int nerrors = arg_parse(argc, argv, (void **)&twai_player_args);
    if (nerrors != 0) {
        arg_print_errors(stderr, twai_player_args.end, argv[0]);
        return ESP_ERR_INVALID_ARG;
    }

    /* Check if list option is provided */
    if (twai_player_args.list->count > 0) {
        /* Check if file system is mounted */
        ESP_RETURN_ON_FALSE(fs_is_mounted(), ESP_ERR_INVALID_STATE, TAG,
                            "File system not mounted. Please initialize file system first.");

        /* List files and return */
        esp_err_t ret = fs_list_files();
        ESP_RETURN_ON_ERROR(ret, TAG, "Failed to list files");
        return ESP_OK;
    }

    /* Check if filename is provided for play mode */
    ESP_RETURN_ON_FALSE(twai_player_args.filename->count > 0, ESP_ERR_INVALID_ARG, TAG, "Log filename is required (use --list to see available files)");

    const char *filename = twai_player_args.filename->sval[0];
    bool verbose = (twai_player_args.verbose->count > 0);

    ESP_LOGI(TAG, "TWAI Player");
    ESP_LOGI(TAG, "File: %s", filename);
    if (verbose) {
        ESP_LOGI(TAG, "Verbose mode enabled");
    }

    /* Check if file system is mounted */
    ESP_RETURN_ON_FALSE(fs_is_mounted(), ESP_ERR_INVALID_STATE, TAG,
                        "File system not mounted. Please initialize file system first.");

    /* Open log file for reading */
    FILE* log_file = fs_open(filename, "r");
    ESP_RETURN_ON_FALSE(log_file != NULL, ESP_FAIL, TAG, "Failed to open log file: %s. Make sure the file exists and was created with 'twai_dump -l' command", filename);

    ESP_LOGI(TAG, "Reading TWAI log file...");

    uint32_t frame_count = 0;
    uint64_t first_timestamp = 0;
    uint64_t last_timestamp = 0;

    /* Read and display frames from log file */
    while (true) {
        twai_frame_t frame = {0};
        uint8_t frame_buffer[TWAI_FRAME_BUFFER_SIZE];
        frame.buffer = frame_buffer;
        frame.buffer_len = sizeof(frame_buffer);

        uint64_t timestamp_us;
        int controller_id;

        esp_err_t read_ret = fs_read_frame(log_file, &timestamp_us, &controller_id, &frame);
        if (read_ret == ESP_ERR_NOT_FOUND) {
            break;  /* End of file */
        } else if (read_ret != ESP_OK) {
            ESP_LOGW(TAG, "Skipped malformed frame at line %d", frame_count + 1);
            continue;
        }

        frame_count++;
        if (frame_count == 1) {
            first_timestamp = timestamp_us;
        }
        last_timestamp = timestamp_us;

        /* Format and display frame using local buffer */
        char line_buffer[TWAI_LINE_BUFFER_SIZE];
        format_dump_frame(&frame, timestamp_us, controller_id, line_buffer, sizeof(line_buffer));
        printf("%s", line_buffer);
    }

    /* Close log file */
    fclose(log_file);

    /* Display summary */
    ESP_LOGI(TAG, "Played %" PRIu32 " frames from %s", frame_count, filename);
    if (frame_count > 1) {
        uint64_t duration_us = last_timestamp - first_timestamp;
        ESP_LOGI(TAG, "Duration: %.3f seconds, Rate: %.1f frames/sec",
                 duration_us / 1000000.0,
                 frame_count * 1000000.0 / duration_us);
    }

    return ESP_OK;
}

/**
 * @brief Register TWAI player commands with console
 */
void register_twai_player_commands(void)
{
    /* Register command */
    twai_player_args.filename = arg_str0(NULL, NULL, "<filename>",
                                         "Log file to replay");
    twai_player_args.verbose = arg_lit0("v", "verbose",
                                        "Verbose output");
    twai_player_args.list = arg_lit0("l", "list",
                                     "List available log files");
    twai_player_args.end = arg_end(3);

    const esp_console_cmd_t cmd = {
        .command = "twai_player",
        .help = "Replay TWAI frames from log file\n"
        "Usage: twai_player [-v] <filename>\n"
        "       twai_player -l, --list\n"
        "  -v, --verbose    Show frame numbers\n"
        "  -l, --list       List available log files\n"
        "Examples:\n"
        "  twai_player --list      # List files\n"
        "  twai_player twai.log    # Play file",
        .hint = NULL,
        .func = &twai_player_handler,
        .argtable = &twai_player_args
    };

    ESP_ERROR_CHECK(esp_console_cmd_register(&cmd));
    ESP_LOGI(TAG, "TWAI player command registered");
}

/**
 * @brief Unregister player commands and cleanup resources
 */
void unregister_twai_player_commands(void)
{
    /* Currently no cleanup needed for player commands */
}
