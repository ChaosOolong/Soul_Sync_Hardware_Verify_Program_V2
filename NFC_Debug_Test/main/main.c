#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#include "config.h"

#define TAG "PN7150_DEBUG"

#define NFC_I2C_PORT             I2C_NUM_0
#define NFC_I2C_FREQ_HZ          100000
#define NFC_I2C_TIMEOUT_MS       100
#define NFC_IRQ_TIMEOUT_MS       1000
#define NFC_SCAN_TIMEOUT_MS      30
#define NCI_MAX_PACKET_SIZE      260
#define NCI_WRITE_RETRY_COUNT    20
#define NCI_WRITE_RETRY_DELAY_MS 50

static i2c_master_bus_handle_t s_i2c_bus;
static i2c_master_dev_handle_t s_pn7150_dev;

static TickType_t ms_to_ticks_at_least_one(uint32_t ms)
{
    TickType_t ticks = pdMS_TO_TICKS(ms);
    return (ticks > 0) ? ticks : 1;
}

static void debug_usb_console_init(void)
{
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    esp_err_t ret = usb_serial_jtag_driver_install(&cfg);
    if (ret == ESP_OK || ret == ESP_ERR_INVALID_STATE) {
        usb_serial_jtag_vfs_use_driver();
        usb_serial_jtag_vfs_use_nonblocking();
    }
#endif
}

static void debug_write_line(const char *line)
{
    printf("%s\n", line);
    fflush(stdout);
}

static void debug_startup_window(void)
{
    vTaskDelay(pdMS_TO_TICKS(500));
}

static void format_hex(const uint8_t *data, size_t len, char *out, size_t out_size)
{
    size_t pos = 0;

    if (out_size == 0) {
        return;
    }

    for (size_t i = 0; i < len && pos + 4 < out_size; i++) {
        int written = snprintf(out + pos, out_size - pos, "%02X%s", data[i], (i + 1 == len) ? "" : " ");
        if (written <= 0) {
            break;
        }
        pos += (size_t)written;
    }

    out[out_size - 1] = '\0';
}

static void nfc_log_packet(const char *prefix, const uint8_t *data, size_t len)
{
    char hex[3 * 48 + 1] = {0};
    size_t preview_len = len;

    if (preview_len > 48) {
        preview_len = 48;
    }

    format_hex(data, preview_len, hex, sizeof(hex));
    char line[200] = {0};
    snprintf(line,
             sizeof(line),
             "%s len=%u: %s%s",
             prefix,
             (unsigned int)len,
             hex,
             (preview_len < len) ? " ..." : "");
    debug_write_line(line);
}

static esp_err_t nfc_init_gpio(void)
{
    gpio_config_t ven_conf = {
        .pin_bit_mask = 1ULL << PN7150_VEN_PIN,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&ven_conf), TAG, "Configure PN7150 VEN/SW failed");

    gpio_config_t irq_conf = {
        .pin_bit_mask = 1ULL << PN7150_IRQ_PIN,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&irq_conf), TAG, "Configure PN7150 IRQ/GPIO failed");

    return ESP_OK;
}

static esp_err_t nfc_power_cycle(void)
{
    ESP_LOGI(TAG, "Power cycling PN7150");

    ESP_RETURN_ON_ERROR(gpio_set_level(PN7150_VEN_PIN, 0), TAG, "Set PN7150 VEN/SW low failed");
    vTaskDelay(pdMS_TO_TICKS(50));
    ESP_RETURN_ON_ERROR(gpio_set_level(PN7150_VEN_PIN, 1), TAG, "Set PN7150 VEN/SW high failed");
    vTaskDelay(pdMS_TO_TICKS(150));

    ESP_LOGI(TAG, "IRQ level after power cycle: %d", gpio_get_level(PN7150_IRQ_PIN));
    return ESP_OK;
}

static esp_err_t nfc_init_i2c(void)
{
    i2c_master_bus_config_t bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = NFC_I2C_PORT,
        .scl_io_num = I2C_SCL_PIN,
        .sda_io_num = I2C_SDA_PIN,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_config, &s_i2c_bus), TAG, "Create I2C bus failed");

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = PN7150_I2C_ADDR,
        .scl_speed_hz = NFC_I2C_FREQ_HZ,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(s_i2c_bus, &dev_config, &s_pn7150_dev),
                        TAG,
                        "Add PN7150 I2C device failed");

    return ESP_OK;
}

static bool nfc_scan_i2c_bus(void)
{
    bool found_expected = false;
    int found_count = 0;

    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
        esp_err_t ret = i2c_master_probe(s_i2c_bus, addr, NFC_SCAN_TIMEOUT_MS);
        if (ret == ESP_OK) {
            found_count++;
            if (addr == PN7150_I2C_ADDR) {
                found_expected = true;
            }
        }
    }

    if (found_count == 0) {
        ESP_LOGW(TAG, "No I2C devices found. Check power, SCL/SDA, and pull-up resistors.");
    } else if (!found_expected) {
        ESP_LOGW(TAG, "Expected PN7150 address 0x%02X was not found.", PN7150_I2C_ADDR);
    }

    return found_expected;
}

static esp_err_t nci_wait_irq_high(uint32_t timeout_ms)
{
    int64_t start_us = esp_timer_get_time();
    int64_t timeout_us = (int64_t)timeout_ms * 1000;

    while ((esp_timer_get_time() - start_us) < timeout_us) {
        if (gpio_get_level(PN7150_IRQ_PIN) != 0) {
            return ESP_OK;
        }
        vTaskDelay(ms_to_ticks_at_least_one(5));
    }

    return ESP_ERR_TIMEOUT;
}

static esp_err_t nci_write_packet(const uint8_t *packet, size_t len)
{
    nfc_log_packet("NCI TX", packet, len);

    esp_err_t ret = ESP_FAIL;
    for (int attempt = 1; attempt <= NCI_WRITE_RETRY_COUNT; attempt++) {
        ret = i2c_master_transmit(s_pn7150_dev, packet, len, NFC_I2C_TIMEOUT_MS);
        if (ret == ESP_OK) {
            return ESP_OK;
        }

        ESP_LOGW(TAG,
                 "NCI TX attempt %d/%d failed: %s",
                 attempt,
                 NCI_WRITE_RETRY_COUNT,
                 esp_err_to_name(ret));
        vTaskDelay(pdMS_TO_TICKS(NCI_WRITE_RETRY_DELAY_MS));
    }

    return ret;
}

static esp_err_t nci_read_packet(uint8_t *packet, size_t packet_size, size_t *out_len, uint32_t timeout_ms)
{
    uint8_t header[3] = {0};
    esp_err_t ret = nci_wait_irq_high(timeout_ms);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = i2c_master_receive(s_pn7150_dev, header, sizeof(header), NFC_I2C_TIMEOUT_MS);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Read NCI header failed: %s", esp_err_to_name(ret));
        return ret;
    }

    size_t payload_len = header[2];
    size_t total_len = sizeof(header) + payload_len;
    if (total_len > packet_size) {
        ESP_LOGE(TAG, "NCI packet too large: %u", (unsigned int)total_len);
        return ESP_ERR_INVALID_SIZE;
    }

    memcpy(packet, header, sizeof(header));
    if (payload_len > 0) {
        ret = i2c_master_receive(s_pn7150_dev, packet + sizeof(header), payload_len, NFC_I2C_TIMEOUT_MS);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Read NCI payload failed: %s", esp_err_to_name(ret));
            return ret;
        }
    }

    *out_len = total_len;
    nfc_log_packet("NCI RX", packet, total_len);
    return ESP_OK;
}

static bool nci_is_packet(const uint8_t *packet, size_t len, uint8_t header0, uint8_t header1)
{
    return len >= 3 && packet[0] == header0 && packet[1] == header1;
}

static bool nci_rf_response_is_ok(const uint8_t *packet, size_t len, uint8_t oid)
{
    return len >= 4 && packet[0] == 0x41 && packet[1] == oid && packet[2] >= 1 && packet[3] == 0x00;
}

static bool nci_try_basic_sequence(void)
{
    uint8_t rx[NCI_MAX_PACKET_SIZE] = {0};
    size_t rx_len = 0;
    bool got_reset_rsp = false;

    static const uint8_t core_reset_cmd[] = {0x20, 0x00, 0x01, 0x01};
    static const uint8_t core_init_cmd[] = {0x20, 0x01, 0x00};

    ESP_LOGI(TAG, "Trying NCI CORE_RESET_CMD");
    esp_err_t ret = nci_write_packet(core_reset_cmd, sizeof(core_reset_cmd));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "CORE_RESET write failed: %s", esp_err_to_name(ret));
        return false;
    }

    for (int i = 0; i < 2; i++) {
        ret = nci_read_packet(rx, sizeof(rx), &rx_len, (i == 0) ? 2500 : 500);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "CORE_RESET read #%d finished: %s", i + 1, esp_err_to_name(ret));
            break;
        }
        if (nci_is_packet(rx, rx_len, 0x40, 0x00)) {
            got_reset_rsp = true;
        }
    }

    if (!got_reset_rsp) {
        debug_write_line("PN7150_DEBUG: CORE_RESET did not return a response");
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(300));

    ESP_LOGI(TAG, "Trying NCI CORE_INIT_CMD");
    ret = nci_write_packet(core_init_cmd, sizeof(core_init_cmd));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "CORE_INIT write failed: %s", esp_err_to_name(ret));
        debug_write_line("PN7150_DEBUG: CORE_INIT write failed");
        return false;
    }

    ret = nci_read_packet(rx, sizeof(rx), &rx_len, 2500);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "CORE_INIT read failed: %s", esp_err_to_name(ret));
        debug_write_line("PN7150_DEBUG: CORE_INIT read failed");
        return false;
    }

    if (!nci_is_packet(rx, rx_len, 0x40, 0x01) || rx_len < 4 || rx[3] != 0x00) {
        debug_write_line("PN7150_DEBUG: CORE_INIT returned a non-OK response");
        return false;
    }

    return true;
}

static esp_err_t nci_enable_poll_discovery(void)
{
    uint8_t rx[NCI_MAX_PACKET_SIZE] = {0};
    size_t rx_len = 0;

    static const uint8_t rf_deactivate_cmd[] = {0x21, 0x06, 0x01, 0x00};
    static const uint8_t rf_discover_map_cmd[] = {
        0x21, 0x00, 0x0D,
        0x04,
        0x01, 0x01, 0x01,
        0x02, 0x01, 0x01,
        0x03, 0x01, 0x01,
        0x04, 0x01, 0x02,
    };
    static const uint8_t rf_discover_cmd[] = {
        0x21, 0x03, 0x07,
        0x03,
        0x00, 0x01,
        0x01, 0x01,
        0x02, 0x01,
    };

    debug_write_line("PN7150_DEBUG: Configuring NFC polling mode");

    esp_err_t ret = nci_write_packet(rf_deactivate_cmd, sizeof(rf_deactivate_cmd));
    if (ret == ESP_OK) {
        (void)nci_read_packet(rx, sizeof(rx), &rx_len, 300);
    }

    ret = nci_write_packet(rf_discover_map_cmd, sizeof(rf_discover_map_cmd));
    if (ret != ESP_OK) {
        debug_write_line("PN7150_DEBUG: RF_DISCOVER_MAP write failed");
        return ret;
    }

    ret = nci_read_packet(rx, sizeof(rx), &rx_len, NFC_IRQ_TIMEOUT_MS);
    if (ret != ESP_OK || !nci_rf_response_is_ok(rx, rx_len, 0x00)) {
        debug_write_line("PN7150_DEBUG: RF_DISCOVER_MAP did not return OK");
        return (ret == ESP_OK) ? ESP_FAIL : ret;
    }

    ret = nci_write_packet(rf_discover_cmd, sizeof(rf_discover_cmd));
    if (ret != ESP_OK) {
        debug_write_line("PN7150_DEBUG: RF_DISCOVER write failed");
        return ret;
    }

    ret = nci_read_packet(rx, sizeof(rx), &rx_len, NFC_IRQ_TIMEOUT_MS);
    if (ret != ESP_OK || !nci_rf_response_is_ok(rx, rx_len, 0x03)) {
        debug_write_line("PN7150_DEBUG: RF_DISCOVER did not return OK");
        return (ret == ESP_OK) ? ESP_FAIL : ret;
    }

    debug_write_line("PN7150_DEBUG: NFC polling is ON. Put an NFC card/phone on the antenna.");
    return ESP_OK;
}

static void nfc_poll_task(void *arg)
{
    (void)arg;
    uint8_t rx[NCI_MAX_PACKET_SIZE] = {0};
    size_t rx_len = 0;

    while (true) {
        esp_err_t ret = nci_read_packet(rx, sizeof(rx), &rx_len, 500);
        if (ret == ESP_ERR_TIMEOUT) {
            continue;
        }

        if (ret != ESP_OK) {
            debug_write_line("PN7150_DEBUG: NCI read failed while polling");
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (nci_is_packet(rx, rx_len, 0x61, 0x03)) {
            debug_write_line("PN7150_DEBUG: NFC TARGET DISCOVERED");
        } else if (nci_is_packet(rx, rx_len, 0x61, 0x05)) {
            debug_write_line("PN7150_DEBUG: NFC TARGET DETECTED / ACTIVATED");
        } else if (nci_is_packet(rx, rx_len, 0x61, 0x06)) {
            debug_write_line("PN7150_DEBUG: NFC target deactivated");
        }
    }
}

static void nfc_monitor_task(void *arg)
{
    (void)arg;
    uint8_t rx[NCI_MAX_PACKET_SIZE] = {0};
    size_t rx_len = 0;

    while (true) {
        if (s_pn7150_dev != NULL && gpio_get_level(PN7150_IRQ_PIN) != 0) {
            esp_err_t ret = nci_read_packet(rx, sizeof(rx), &rx_len, 50);
            if (ret != ESP_OK) {
                debug_write_line("PN7150_DEBUG: IRQ high but NCI read failed");
            }
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void app_main(void)
{
    debug_usb_console_init();
    debug_startup_window();
    esp_log_level_set("*", ESP_LOG_WARN);

    debug_write_line("PN7150_DEBUG: Starting PN7150 NFC debug app");

    esp_err_t ret = nfc_init_gpio();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "GPIO init failed: %s", esp_err_to_name(ret));
        debug_write_line("PN7150_DEBUG: GPIO init failed, check NFC pins in config.h");
    } else {
        ret = nfc_power_cycle();
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "PN7150 power cycle failed: %s", esp_err_to_name(ret));
            debug_write_line("PN7150_DEBUG: PN7150 power cycle failed");
        }
    }

    ret = nfc_init_i2c();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C init failed: %s", esp_err_to_name(ret));
        debug_write_line("PN7150_DEBUG: I2C init failed, check SCL/SDA pins and pull-ups");
    } else {
        bool pn7150_found = nfc_scan_i2c_bus();
        if (pn7150_found) {
            debug_write_line("PN7150_DEBUG: PN7150 found on I2C address 0x28");

            if (nci_try_basic_sequence()) {
                debug_write_line("PN7150_DEBUG: PN7150 replied to NCI command, basic NFC controller check passed");
                if (nci_enable_poll_discovery() == ESP_OK) {
                    xTaskCreate(nfc_poll_task, "nfc_poll_task", 4096, NULL, 5, NULL);
                    return;
                }
            } else {
                debug_write_line("PN7150_DEBUG: PN7150 found on I2C but NCI command did not reply");
            }
        } else {
            debug_write_line("PN7150_DEBUG: PN7150 was not found on the I2C bus");
        }
    }

    debug_write_line("PN7150_DEBUG: NFC init did not complete; fallback IRQ monitor started");
    xTaskCreate(nfc_monitor_task, "nfc_monitor_task", 4096, NULL, 5, NULL);
}
