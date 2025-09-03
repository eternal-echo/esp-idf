/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#include <stdio.h>
#include <string.h>
#include <stdatomic.h>
#include <inttypes.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "argtable3/argtable3.h"
#include "esp_log.h"
#include "esp_console.h"
#include "esp_err.h"
#include "esp_check.h"
#include "cmd_twai_internal.h"

/** @brief Log tag for this module */
static const char *TAG = "cmd_twai_busload";

/** @brief Fixed-point math constants for load averages */
#define FP_SHIFT 12              /* bits of precision */
#define FP_ONE   (1 << FP_SHIFT) /* 1.0 fixed-point representation */
#define EXP_1    4028            /* (1 / e ^ (1 /  60)) * FP_ONE */
#define EXP_5    4082            /* (1 / e ^ (1 / 300)) * FP_ONE */
#define EXP_15   4091            /* (1 / e ^ (1 / 900)) * FP_ONE */

/** @brief Default update interval in milliseconds */
#define DEFAULT_UPDATE_INTERVAL_MS 1000

/** @brief Bus load monitoring context (lightweight, no frame processing) */
typedef struct {
    atomic_bool is_running;         /**< Monitor running flag */
    TaskHandle_t monitor_task;      /**< Monitor task handle */
    int controller_id;              /**< Target controller ID */
    uint32_t bitrate;               /**< Configured bitrate for load calculation */
    uint32_t update_interval_ms;    /**< Update interval in milliseconds */

    /* Load statistics */
    uint32_t current_load;          /**< Current load percentage */
    uint32_t load_min;              /**< Minimum load percentage */
    uint32_t load_max;              /**< Maximum load percentage */

    /* Fixed-point load averages (FP_SHIFT = 12) */
    uint32_t load_1m;               /**< 1-minute load average */
    uint32_t load_5m;               /**< 5-minute load average */
    uint32_t load_15m;              /**< 15-minute load average */

    /* Display options */
    bool show_statistics;           /**< Show statistics (min/max/averages) */
    bool show_timestamp;            /**< Show timestamp */
} busload_monitor_ctx_t;

/** @brief Global busload monitor context */
static busload_monitor_ctx_t g_busload_ctx;

/** @brief Command line arguments for busload monitoring */
static struct {
    struct arg_str *controller;     /**< Controller ID (required) */
    struct arg_int *bitrate;        /**< Bitrate for load calculation (required) */
    struct arg_int *interval;       /**< Update interval in ms (optional) */
    struct arg_lit *statistics;     /**< Show statistics */
    struct arg_lit *timestamp;      /**< Show timestamp */
    struct arg_lit *stop;           /**< Stop monitoring */
    struct arg_end *end;
} twai_busload_args;

/**
 * @brief Calculate exponentially weighted moving average
 *
 * @param[in] old_avg Previous average value (fixed-point)
 * @param[in] exp_factor Exponential factor
 * @param[in] new_sample New sample value
 *
 * @return Updated average (fixed-point)
 */
static uint32_t calc_load_average(uint32_t old_avg, uint32_t exp_factor, uint32_t new_sample)
{
    uint32_t sample_fp = new_sample << FP_SHIFT;
    uint32_t damped_sum = (old_avg * exp_factor) + (sample_fp * (FP_ONE - exp_factor));
    return damped_sum >> FP_SHIFT;
}

/**
 * @brief Calculate bus load percentage
 *
 * @param[in] total_bits Total bits transmitted in the interval
 * @param[in] bitrate Configured bitrate
 * @param[in] interval_ms Time interval in milliseconds
 *
 * @return Load percentage (0-100)
 */
static uint32_t calculate_load_percentage(uint64_t total_bits, uint32_t bitrate, uint32_t interval_ms)
{
    if (bitrate == 0 || interval_ms == 0) {
        return 0;
    }

    uint64_t max_bits = (uint64_t)bitrate * interval_ms / 1000;
    if (max_bits == 0) {
        return 0;
    }

    uint32_t load = (uint32_t)((total_bits * 100) / max_bits);
    return (load > 100) ? 100 : load;
}

/**
 * @brief Display current time
 */
static void display_timestamp(void)
{
    time_t now;
    struct tm timeinfo;

    time(&now);
    localtime_r(&now, &timeinfo);

    printf("twai_busload %04d-%02d-%02d %02d:%02d:%02d\n",
           timeinfo.tm_year + 1900, timeinfo.tm_mon + 1, timeinfo.tm_mday,
           timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);
}

/**
 * @brief Display bus load information
 *
 * @param[in] ctx Bus load context
 * @param[in] frame_count Current frame count
 * @param[in] total_bits Current total bits
 * @param[in] payload_bits Current payload bits
 */
static void display_busload_info(const busload_monitor_ctx_t *ctx, uint32_t frame_count,
                                 uint64_t total_bits, uint64_t payload_bits)
{
    if (ctx->show_timestamp) {
        display_timestamp();
    }

    printf(" can%d@%" PRIu32 "k  %5" PRIu32 " %7" PRIu64 " %7" PRIu64 "   %3" PRIu32 "%%",
           ctx->controller_id,
           ctx->bitrate / 1000,
           frame_count,
           total_bits,
           payload_bits,
           ctx->current_load);

    if (ctx->show_statistics) {
        printf(" min:%3" PRIu32 "%%, max:%3" PRIu32 "%%, load:%3" PRIu32 "%% %3" PRIu32 "%% %3" PRIu32 "%%",
               ctx->load_min,
               ctx->load_max,
               (ctx->load_1m + (FP_ONE >> 1)) >> FP_SHIFT,
               (ctx->load_5m + (FP_ONE >> 1)) >> FP_SHIFT,
               (ctx->load_15m + (FP_ONE >> 1)) >> FP_SHIFT);
    }

    printf("\n");
}

/**
 * @brief Bus load monitoring task (reads from dump module statistics)
 *
 * @param[in] param Bus load context pointer
 */
static void busload_monitor_task(void *param)
{
    busload_monitor_ctx_t *ctx = (busload_monitor_ctx_t *)param;

    ESP_LOGI(TAG, "Bus load monitoring started for controller %d", ctx->controller_id);

    while (atomic_load(&ctx->is_running)) {
        /* Wait for update interval */
        vTaskDelay(pdMS_TO_TICKS(ctx->update_interval_ms));

        /* Read statistics from dump module and reset for next interval */
        uint32_t frame_count;
        uint64_t total_bits;
        uint64_t payload_bits;

        twai_dump_reset_busload_stats(ctx->controller_id, &frame_count, &total_bits, &payload_bits);

        /* Calculate current load */
        ctx->current_load = calculate_load_percentage(total_bits, ctx->bitrate, ctx->update_interval_ms);

        /* Update min/max statistics */
        if (ctx->current_load < ctx->load_min) {
            ctx->load_min = ctx->current_load;
        }
        if (ctx->current_load > ctx->load_max) {
            ctx->load_max = ctx->current_load;
        }

        /* Update load averages */
        ctx->load_1m = calc_load_average(ctx->load_1m, EXP_1, ctx->current_load);
        ctx->load_5m = calc_load_average(ctx->load_5m, EXP_5, ctx->current_load);
        ctx->load_15m = calc_load_average(ctx->load_15m, EXP_15, ctx->current_load);

        /* Display results */
        display_busload_info(ctx, frame_count, total_bits, payload_bits);
    }

    ESP_LOGI(TAG, "Bus load monitoring stopped for controller %d", ctx->controller_id);
    vTaskDelete(NULL);
}

/**
 * @brief Start bus load monitoring
 *
 * @param[in] controller_id Controller ID
 * @param[in] bitrate Bitrate for load calculation
 * @param[in] interval_ms Update interval in milliseconds
 * @param[in] show_statistics Show statistics flag
 * @param[in] show_timestamp Show timestamp flag
 *
 * @return @c ESP_OK on success, error code on failure
 */
static esp_err_t start_busload_monitoring(int controller_id, uint32_t bitrate, uint32_t interval_ms,
                                          bool show_statistics, bool show_timestamp)
{
    /* Check if already running */
    if (atomic_load(&g_busload_ctx.is_running)) {
        ESP_LOGE(TAG, "Bus load monitoring already running");
        return ESP_ERR_INVALID_STATE;
    }

    /* Verify controller exists and is initialized */
    twai_controller_ctx_t *controller = get_controller_by_id(controller_id);
    if (!controller) {
        ESP_LOGE(TAG, "Invalid controller ID: %d", controller_id);
        return ESP_ERR_INVALID_ARG;
    }

    if (!atomic_load(&controller->core_ctx.is_initialized)) {
        ESP_LOGE(TAG, "Controller %d not initialized. Use 'twai_install' first.", controller_id);
        return ESP_ERR_INVALID_STATE;
    }

    /* Initialize context */
    memset(&g_busload_ctx, 0, sizeof(g_busload_ctx));
    g_busload_ctx.controller_id = controller_id;
    g_busload_ctx.bitrate = bitrate;
    g_busload_ctx.update_interval_ms = interval_ms;
    g_busload_ctx.show_statistics = show_statistics;
    g_busload_ctx.show_timestamp = show_timestamp;
    g_busload_ctx.load_min = UINT32_MAX;

    /* Reset dump statistics before starting */
    twai_dump_reset_busload_stats(controller_id, NULL, NULL, NULL);

    atomic_store(&g_busload_ctx.is_running, true);

    /* Create monitoring task */
    BaseType_t ret = xTaskCreate(busload_monitor_task, "twai_busload", 4096, &g_busload_ctx, 5, &g_busload_ctx.monitor_task);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create bus load monitoring task");
        atomic_store(&g_busload_ctx.is_running, false);
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}

/**
 * @brief Stop bus load monitoring
 *
 * @return @c ESP_OK on success, error code on failure
 */
static esp_err_t stop_busload_monitoring(void)
{
    if (!atomic_load(&g_busload_ctx.is_running)) {
        ESP_LOGW(TAG, "Bus load monitoring not running");
        return ESP_OK;
    }

    /* Signal task to stop */
    atomic_store(&g_busload_ctx.is_running, false);

    /* Wait for task to complete (with timeout) */
    const TickType_t timeout = pdMS_TO_TICKS(5000);
    eTaskState task_state = eTaskGetState(g_busload_ctx.monitor_task);

    TickType_t start_time = xTaskGetTickCount();
    while (task_state != eDeleted && (xTaskGetTickCount() - start_time) < timeout) {
        vTaskDelay(pdMS_TO_TICKS(10));
        task_state = eTaskGetState(g_busload_ctx.monitor_task);
    }

    if (task_state != eDeleted) {
        ESP_LOGW(TAG, "Bus load monitoring task did not exit gracefully");
    }

    g_busload_ctx.monitor_task = NULL;
    ESP_LOGI(TAG, "Bus load monitoring stopped");

    return ESP_OK;
}

/**
 * @brief TWAI busload command implementation
 *
 * @param[in] argc Argument count
 * @param[in] argv Argument array
 *
 * @return 0 on success, non-zero on failure
 */
static int twai_busload_cmd(int argc, char **argv)
{
    int nerrors = arg_parse(argc, argv, (void **)&twai_busload_args);
    if (nerrors != 0) {
        arg_print_errors(stderr, twai_busload_args.end, argv[0]);
        return 1;
    }

    /* Handle stop command */
    if (twai_busload_args.stop->count > 0) {
        esp_err_t ret = stop_busload_monitoring();
        if (ret != ESP_OK) {
            printf("Error: Failed to stop bus load monitoring: %s\n", esp_err_to_name(ret));
            return 1;
        }
        printf("Bus load monitoring stopped\n");
        return 0;
    }

    /* Validate required parameters for start command */
    if (twai_busload_args.controller->count == 0) {
        printf("Error: --controller parameter is required\n");
        return 1;
    }

    if (twai_busload_args.bitrate->count == 0) {
        printf("Error: --bitrate parameter is required\n");
        return 1;
    }

    /* Parse controller ID */
    int controller_id = atoi(twai_busload_args.controller->sval[0]);

    /* Parse bitrate */
    uint32_t bitrate = (uint32_t)twai_busload_args.bitrate->ival[0];
    if (bitrate < 1000 || bitrate > 1000000) {
        printf("Error: Invalid bitrate %" PRIu32 ". Valid range: 1000-1000000 bps\n", bitrate);
        return 1;
    }

    /* Parse optional arguments */
    uint32_t interval_ms = DEFAULT_UPDATE_INTERVAL_MS;
    if (twai_busload_args.interval->count > 0) {
        interval_ms = (uint32_t)twai_busload_args.interval->ival[0];
        if (interval_ms < 100 || interval_ms > 10000) {
            printf("Error: Invalid interval %" PRIu32 " ms. Valid range: 100-10000 ms\n", interval_ms);
            return 1;
        }
    }

    bool show_statistics = twai_busload_args.statistics->count > 0;
    bool show_timestamp = twai_busload_args.timestamp->count > 0;

    /* Start monitoring */
    esp_err_t ret = start_busload_monitoring(controller_id, bitrate, interval_ms, show_statistics, show_timestamp);
    if (ret != ESP_OK) {
        printf("Error: Failed to start bus load monitoring: %s\n", esp_err_to_name(ret));
        return 1;
    }

    printf("Bus load monitoring started for controller %d at %" PRIu32 " bps (Press CTRL+C to stop)\n",
           controller_id, bitrate);

    return 0;
}

/**
 * @brief Register TWAI busload commands with console
 */
void register_twai_busload_commands(void)
{
    /* Initialize atomic variables */
    atomic_init(&g_busload_ctx.is_running, false);

    twai_busload_args.controller = arg_str0(NULL, "controller", "<id>", "TWAI controller ID (0-based)");
    twai_busload_args.bitrate = arg_int0(NULL, "bitrate", "<bps>", "CAN bitrate for load calculation (1000-1000000)");
    twai_busload_args.interval = arg_int0(NULL, "interval", "<ms>", "Update interval in milliseconds (default: 1000)");
    twai_busload_args.statistics = arg_lit0(NULL, "statistics", "Show min/max/average statistics");
    twai_busload_args.timestamp = arg_lit0(NULL, "timestamp", "Show timestamp");
    twai_busload_args.stop = arg_lit0(NULL, "stop", "Stop bus load monitoring");
    twai_busload_args.end = arg_end(2);

    const esp_console_cmd_t twai_busload_cmd_def = {
        .command = "twai_busload",
        .help = "Monitor TWAI bus load percentage (uses dump module statistics)",
        .hint = "--controller <id> --bitrate <bps> [--interval <ms>] [--statistics] [--timestamp] | --stop",
        .func = &twai_busload_cmd,
        .argtable = &twai_busload_args
    };

    ESP_ERROR_CHECK(esp_console_cmd_register(&twai_busload_cmd_def));
    ESP_LOGI(TAG, "TWAI busload command registered");
}

/**
 * @brief Unregister TWAI busload commands and cleanup resources
 */
void unregister_twai_busload_commands(void)
{
    /* Stop monitoring if running */
    stop_busload_monitoring();

    ESP_LOGI(TAG, "TWAI busload commands unregistered");
}
