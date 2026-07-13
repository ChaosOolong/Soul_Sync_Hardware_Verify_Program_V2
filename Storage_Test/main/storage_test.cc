#include <dirent.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/sdmmc_host.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"

#include "board_config.h"

static const char *TAG = "storage_test";
static const char *MOUNT_POINT = "/sdcard";
static const char *TEST_FILE = "/sdcard/STORTEST.BIN";
static const size_t TEST_SIZE_BYTES = 1024 * 1024;
static const size_t IO_CHUNK_BYTES = 4096;
static uint8_t s_io_buffer[IO_CHUNK_BYTES];

#ifndef STORAGE_TEST_FORMAT_IF_MOUNT_FAILED
#define STORAGE_TEST_FORMAT_IF_MOUNT_FAILED 0
#endif

static void fill_pattern(uint8_t *buffer, size_t length, size_t file_offset)
{
    for (size_t i = 0; i < length; ++i) {
        size_t pos = file_offset + i;
        buffer[i] = static_cast<uint8_t>((pos * 31U + (pos >> 8U) + 0x5AU) & 0xFFU);
    }
}

static bool verify_pattern(const uint8_t *buffer, size_t length, size_t file_offset)
{
    for (size_t i = 0; i < length; ++i) {
        size_t pos = file_offset + i;
        uint8_t expected = static_cast<uint8_t>((pos * 31U + (pos >> 8U) + 0x5AU) & 0xFFU);
        if (buffer[i] != expected) {
            ESP_LOGE(TAG, "Data mismatch at byte %u: read=0x%02x expected=0x%02x",
                     static_cast<unsigned>(pos), buffer[i], expected);
            return false;
        }
    }
    return true;
}

static void log_root_directory(void)
{
    DIR *dir = opendir(MOUNT_POINT);
    if (dir == nullptr) {
        ESP_LOGW(TAG, "Failed to open %s for listing: errno=%d", MOUNT_POINT, errno);
        return;
    }

    ESP_LOGI(TAG, "Root directory:");
    while (true) {
        struct dirent *entry = readdir(dir);
        if (entry == nullptr) {
            break;
        }

        char path[128];
        int written = snprintf(path, sizeof(path), "%s/%s", MOUNT_POINT, entry->d_name);
        if (written <= 0 || written >= static_cast<int>(sizeof(path))) {
            ESP_LOGI(TAG, "  %s", entry->d_name);
            continue;
        }

        struct stat st;
        if (stat(path, &st) == 0 && S_ISREG(st.st_mode)) {
            ESP_LOGI(TAG, "  %s (%ld bytes)", entry->d_name, static_cast<long>(st.st_size));
        } else {
            ESP_LOGI(TAG, "  %s", entry->d_name);
        }
    }

    closedir(dir);
}

static esp_err_t write_test_file(float *write_mib_s)
{
    FILE *file = fopen(TEST_FILE, "wb");
    if (file == nullptr) {
        ESP_LOGE(TAG, "Failed to open %s for write: errno=%d", TEST_FILE, errno);
        return ESP_FAIL;
    }

    int64_t start_us = esp_timer_get_time();

    for (size_t offset = 0; offset < TEST_SIZE_BYTES; offset += IO_CHUNK_BYTES) {
        size_t chunk = TEST_SIZE_BYTES - offset;
        if (chunk > IO_CHUNK_BYTES) {
            chunk = IO_CHUNK_BYTES;
        }

        fill_pattern(s_io_buffer, chunk, offset);
        if (fwrite(s_io_buffer, 1, chunk, file) != chunk) {
            ESP_LOGE(TAG, "Write failed at offset %u: errno=%d",
                     static_cast<unsigned>(offset), errno);
            fclose(file);
            return ESP_FAIL;
        }
    }

    if (fflush(file) != 0) {
        ESP_LOGE(TAG, "fflush failed: errno=%d", errno);
        fclose(file);
        return ESP_FAIL;
    }

    if (fclose(file) != 0) {
        ESP_LOGE(TAG, "fclose after write failed: errno=%d", errno);
        return ESP_FAIL;
    }

    int64_t elapsed_us = esp_timer_get_time() - start_us;
    *write_mib_s = (TEST_SIZE_BYTES / (1024.0f * 1024.0f)) / (elapsed_us / 1000000.0f);
    return ESP_OK;
}

static esp_err_t read_verify_test_file(float *read_mib_s)
{
    FILE *file = fopen(TEST_FILE, "rb");
    if (file == nullptr) {
        ESP_LOGE(TAG, "Failed to open %s for read: errno=%d", TEST_FILE, errno);
        return ESP_FAIL;
    }

    int64_t start_us = esp_timer_get_time();

    for (size_t offset = 0; offset < TEST_SIZE_BYTES; offset += IO_CHUNK_BYTES) {
        size_t chunk = TEST_SIZE_BYTES - offset;
        if (chunk > IO_CHUNK_BYTES) {
            chunk = IO_CHUNK_BYTES;
        }

        if (fread(s_io_buffer, 1, chunk, file) != chunk) {
            ESP_LOGE(TAG, "Read failed at offset %u: errno=%d",
                     static_cast<unsigned>(offset), errno);
            fclose(file);
            return ESP_FAIL;
        }

        if (!verify_pattern(s_io_buffer, chunk, offset)) {
            fclose(file);
            return ESP_ERR_INVALID_RESPONSE;
        }
    }

    if (fclose(file) != 0) {
        ESP_LOGE(TAG, "fclose after read failed: errno=%d", errno);
        return ESP_FAIL;
    }

    int64_t elapsed_us = esp_timer_get_time() - start_us;
    *read_mib_s = (TEST_SIZE_BYTES / (1024.0f * 1024.0f)) / (elapsed_us / 1000000.0f);
    return ESP_OK;
}

static esp_err_t append_log_file(void)
{
    FILE *file = fopen("/sdcard/TESTLOG.TXT", "a");
    if (file == nullptr) {
        ESP_LOGE(TAG, "Failed to open log file for append: errno=%d", errno);
        return ESP_FAIL;
    }

    int64_t uptime_ms = esp_timer_get_time() / 1000;
    fprintf(file, "storage test pass, uptime_ms=%lld, size_bytes=%u\n",
            static_cast<long long>(uptime_ms), static_cast<unsigned>(TEST_SIZE_BYTES));

    if (fclose(file) != 0) {
        ESP_LOGE(TAG, "fclose log file failed: errno=%d", errno);
        return ESP_FAIL;
    }

    return ESP_OK;
}

static void run_storage_test(void)
{
    ESP_LOGI(TAG, "Storage test started");
    ESP_LOGI(TAG, "SDMMC pins: CMD=%d CLK=%d D0=%d width=%d",
             static_cast<int>(TF_SDMMC_CMD_PIN),
             static_cast<int>(TF_SDMMC_CLK_PIN),
             static_cast<int>(TF_SDMMC_D0_PIN),
             TF_SDMMC_WIDTH);

    esp_vfs_fat_sdmmc_mount_config_t mount_config = {};
    mount_config.format_if_mount_failed = STORAGE_TEST_FORMAT_IF_MOUNT_FAILED;
    mount_config.max_files = 5;
    mount_config.allocation_unit_size = 16 * 1024;

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.max_freq_khz = SDMMC_FREQ_DEFAULT;

    sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();
    slot_config.width = TF_SDMMC_WIDTH;
    slot_config.clk = TF_SDMMC_CLK_PIN;
    slot_config.cmd = TF_SDMMC_CMD_PIN;
    slot_config.d0 = TF_SDMMC_D0_PIN;
    slot_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    sdmmc_card_t *card = nullptr;
    esp_err_t ret = esp_vfs_fat_sdmmc_mount(MOUNT_POINT, &host, &slot_config,
                                            &mount_config, &card);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to mount SD card: %s", esp_err_to_name(ret));
        if (ret == ESP_FAIL) {
            ESP_LOGE(TAG, "FAT filesystem mount failed. Format the card as FAT32, or set STORAGE_TEST_FORMAT_IF_MOUNT_FAILED=1 for a destructive format test.");
        } else {
            ESP_LOGE(TAG, "Card init failed. Check card insertion, 3.3V power, CMD/CLK/D0 wiring, and pull-ups.");
        }
        return;
    }

    sdmmc_card_print_info(stdout, card);

    uint64_t total_bytes = 0;
    uint64_t free_bytes = 0;
    ret = esp_vfs_fat_info(MOUNT_POINT, &total_bytes, &free_bytes);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "FAT capacity: total=%llu MiB free=%llu MiB",
                 static_cast<unsigned long long>(total_bytes / (1024ULL * 1024ULL)),
                 static_cast<unsigned long long>(free_bytes / (1024ULL * 1024ULL)));
    } else {
        ESP_LOGW(TAG, "Failed to query FAT capacity: %s", esp_err_to_name(ret));
    }

    log_root_directory();

    float write_mib_s = 0.0f;
    float read_mib_s = 0.0f;
    ret = write_test_file(&write_mib_s);
    if (ret == ESP_OK) {
        ret = read_verify_test_file(&read_mib_s);
    }
    if (ret == ESP_OK) {
        ret = append_log_file();
    }

    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "PASS: wrote and verified %u bytes", static_cast<unsigned>(TEST_SIZE_BYTES));
        ESP_LOGI(TAG, "Speed: write=%.2f MiB/s read=%.2f MiB/s", write_mib_s, read_mib_s);
        ESP_LOGI(TAG, "You can remove the card and check %s plus TESTLOG.TXT on a PC.", TEST_FILE);
    } else {
        ESP_LOGE(TAG, "FAIL: storage read/write test failed: %s", esp_err_to_name(ret));
    }

    esp_vfs_fat_sdcard_unmount(MOUNT_POINT, card);
    ESP_LOGI(TAG, "Card unmounted. Test finished.");
}

extern "C" void app_main(void)
{
    run_storage_test();

    while (true) {
        ESP_LOGI(TAG, "Idle. Press reset to run the storage test again.");
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}
