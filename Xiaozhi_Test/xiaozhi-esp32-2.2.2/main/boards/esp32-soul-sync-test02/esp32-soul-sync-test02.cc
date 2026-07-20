#include "wifi_board.h"
#include "display/lcd_display.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "codecs/box_audio_codec.h"

#include <esp_log.h>
#include <esp_err.h>
#include <cstring>
#include <cstdio>
#include <string>

#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <driver/spi_master.h>

#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_sh8601.h>
#include <esp_lcd_panel_vendor.h>

#include <esp_adc/adc_oneshot.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <esp_sleep.h>

#include <sdmmc_cmd.h>
#include "driver/sdmmc_host.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG "SoulSyncTest02"

// SH8601 / CO5300-like QSPI command opcodes used by esp_lcd SPI IO
#define LCD_OPCODE_WRITE_CMD   (0x02ULL)
#define LCD_OPCODE_READ_CMD    (0x03ULL)
#define LCD_OPCODE_WRITE_COLOR (0x32ULL)

#ifndef AUDIO_PA_ENABLE_LEVEL
#define AUDIO_PA_ENABLE_LEVEL 1
#endif

#ifndef AUDIO_PA_DISABLE_LEVEL
#define AUDIO_PA_DISABLE_LEVEL (1 - AUDIO_PA_ENABLE_LEVEL)
#endif

#ifndef BATTERY_ADC_CHANNEL
#define BATTERY_ADC_CHANNEL ADC_CHANNEL_4   // GPIO5 on ESP32-S3 is ADC1_CH4
#endif

#ifndef LOW_BATTERY_SHUTDOWN_VOLTAGE
#define LOW_BATTERY_SHUTDOWN_VOLTAGE 3.50f
#endif

#ifndef LOW_BATTERY_MONITOR_INTERVAL_MS
#define LOW_BATTERY_MONITOR_INTERVAL_MS 10000
#endif

#ifndef LOW_BATTERY_CONFIRM_COUNT
#define LOW_BATTERY_CONFIRM_COUNT 3
#endif

#ifndef LOW_BATTERY_POWER_HOLD_GPIO
#define LOW_BATTERY_POWER_HOLD_GPIO GPIO_NUM_NC
#endif

#ifndef LOW_BATTERY_POWER_HOLD_OFF_LEVEL
#define LOW_BATTERY_POWER_HOLD_OFF_LEVEL 0
#endif

#ifndef DISPLAY_QSPI_HOST
#define DISPLAY_QSPI_HOST SPI2_HOST
#endif


// Debug helper: print every init step and do NOT abort silently on ESP_ERROR_CHECK.
// Use idf.py -p COMx monitor, press reset, and watch which step says FAIL.
#define DBG_CHECK(expr) do { \
    esp_err_t __dbg_ret = (expr); \
    if (!this->DebugCheck(__dbg_ret, #expr, __func__, __LINE__)) { \
        return false; \
    } \
} while (0)

#define IMU_I2C_ADDR              0x68
#define BMI270_CHIP_ID_REG        0x00
#define BMI270_EXPECTED_CHIP_ID   0x24
#define BMI270_STATUS_REG         0x03
#define BMI270_ACC_DATA_START_REG 0x0C

#define VIBRATION_MOTOR_ON_LEVEL     0
#define VIBRATION_MOTOR_OFF_LEVEL    1

// Avoid C++ compound-literal lifetime issues by defining command data separately.
static uint8_t sh8601_cmd_fe[] = {0x00};
static uint8_t sh8601_cmd_c4[] = {0x80};
static uint8_t sh8601_cmd_3a[] = {0x55};
static uint8_t sh8601_cmd_35[] = {0x00};
static uint8_t sh8601_cmd_53[] = {0x20};
static uint8_t sh8601_cmd_51[] = {0xFF};
static uint8_t sh8601_cmd_63[] = {0xFF};
static uint8_t sh8601_cmd_2a[] = {0x00, 0x06, 0x01, 0xD7};
static uint8_t sh8601_cmd_2b[] = {0x00, 0x00, 0x01, 0xD1};

static const sh8601_lcd_init_cmd_t vendor_specific_init[] = {
    {0xFE, sh8601_cmd_fe, sizeof(sh8601_cmd_fe), 0},
    {0xC4, sh8601_cmd_c4, sizeof(sh8601_cmd_c4), 0},
    {0x3A, sh8601_cmd_3a, sizeof(sh8601_cmd_3a), 0},
    {0x35, sh8601_cmd_35, sizeof(sh8601_cmd_35), 0},
    {0x53, sh8601_cmd_53, sizeof(sh8601_cmd_53), 0},
    {0x51, sh8601_cmd_51, sizeof(sh8601_cmd_51), 0},
    {0x63, sh8601_cmd_63, sizeof(sh8601_cmd_63), 0},
    {0x2A, sh8601_cmd_2a, sizeof(sh8601_cmd_2a), 0},
    {0x2B, sh8601_cmd_2b, sizeof(sh8601_cmd_2b), 60},
   // {0x12, nullptr, 0, 0},
    {0x11, nullptr, 0, 60},
    {0x29, nullptr, 0, 0},
};

static void RounderEventCallback(lv_event_t* event) {
    lv_area_t* area = lv_event_get_invalidated_area(event);

    if (area == nullptr) {
        return;
    }

    area->x1 &= ~0x01;
    area->x2 |= 0x01;
}


class CustomBacklight : public Backlight {
public:
    explicit CustomBacklight(esp_lcd_panel_io_handle_t panel_io)
        : panel_io_(panel_io) {}

protected:
    void SetBrightnessImpl(uint8_t brightness) override {
        // IMPORTANT: Do not issue DCS 0x51 here.  SpiLcdDisplay starts LVGL's
        // asynchronous QSPI flush task, and esp_lcd_panel_io_tx_param() is a
        // polling transaction on the same panel_io.  Calling it concurrently
        // races with the first draw_bitmap() transfer and can permanently leave
        // LVGL waiting for a flush completion.
        //
        // The vendor init sequence above already sends 0x51 = 0xFF, so the
        // panel boots at full brightness.  Keep this Backlight object only so
        // the framework can safely call its normal brightness API.
        brightness_ = brightness;
        ESP_LOGI(TAG, "AMOLED brightness request=%u ignored; fixed at boot brightness", brightness);
    }

private:
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
};


class CustomRoundLcdDisplay : public SpiLcdDisplay {
public:
    CustomRoundLcdDisplay(
        esp_lcd_panel_io_handle_t panel_io,
        esp_lcd_panel_handle_t panel,
        int width,
        int height,
        int offset_x,
        int offset_y,
        bool mirror_x,
        bool mirror_y,
        bool swap_xy
    )
        : SpiLcdDisplay(
              panel_io,
              panel,
              width,
              height,
              offset_x,
              offset_y,
              mirror_x,
              mirror_y,
              swap_xy
          ) {
        DisplayLockGuard lock(this);

        // 防止时间、网络和电量信息过于靠近圆屏边缘
        if (status_bar_ != nullptr) {
            lv_obj_set_style_pad_left(
                status_bar_,
                width / 10,
                LV_PART_MAIN
            );

            lv_obj_set_style_pad_right(
                status_bar_,
                width / 10,
                LV_PART_MAIN
            );
        }

        // 修正局部刷新区域的奇偶对齐
        if (display_ != nullptr) {
            lv_display_add_event_cb(
                display_,
                RounderEventCallback,
                LV_EVENT_INVALIDATE_AREA,
                nullptr
            );

            ESP_LOGI(TAG, "LCD invalidation rounder callback installed");
        }
    }
};





class SoulSyncTest02 : public WifiBoard {
private:
    void VibrateMotor(uint32_t duration_ms) {
        ESP_LOGI(TAG, "Motor ON for %lu ms",
                static_cast<unsigned long>(duration_ms));

        // close first
        gpio_set_level(VIBRATION_MOTOR_PIN, VIBRATION_MOTOR_OFF_LEVEL);
        vTaskDelay(pdMS_TO_TICKS(10));

        // open motor GPIO
        gpio_set_level(VIBRATION_MOTOR_PIN, VIBRATION_MOTOR_ON_LEVEL);
        vTaskDelay(pdMS_TO_TICKS(duration_ms));

        // Close motor GPIO
        gpio_set_level(VIBRATION_MOTOR_PIN, VIBRATION_MOTOR_OFF_LEVEL);

        ESP_LOGI(TAG, "Motor OFF");
    }

    void VibratePattern(int count,
                        uint32_t on_ms = 150,
                        uint32_t interval_ms = 120) {
        for (int i = 0; i < count; ++i) {
            VibrateMotor(on_ms);

            if (i < count - 1) {
                vTaskDelay(pdMS_TO_TICKS(interval_ms));
            }
        }
    }
    bool DebugCheck(esp_err_t ret, const char* expr, const char* func, int line) {
        if (ret == ESP_OK) {
            return true;
        }

        ESP_LOGE(TAG, "FAILED in %s:%d | %s -> %s", func, line, expr, esp_err_to_name(ret));
        // Give the UART monitor a moment to print before the next step/reboot.
        vTaskDelay(pdMS_TO_TICKS(200));
        return false;
    }

    template <typename Fn>
    bool RunStep(const char* name, Fn fn) {
        ESP_LOGI(TAG, "");
        ESP_LOGI(TAG, "========== BEGIN: %s ==========", name);
        vTaskDelay(pdMS_TO_TICKS(50));

        bool ok = fn();

        if (ok) {
            ESP_LOGI(TAG, "========== OK: %s ==========", name);
        } else {
            ESP_LOGE(TAG, "========== FAIL: %s ==========", name);
        }

        vTaskDelay(pdMS_TO_TICKS(150));
        return ok;
    }

    void DebugPrintConfig() {
        ESP_LOGI(TAG, "Build time: %s %s", __DATE__, __TIME__);
        ESP_LOGI(TAG, "I2C: SDA=%d SCL=%d", I2C_SDA_PIN, I2C_SCL_PIN);
        ESP_LOGI(TAG, "LCD: host=%d PCLK=%d CS=%d RST=%d D0=%d D1=%d D2=%d D3=%d",
                 DISPLAY_QSPI_HOST,
                 EXAMPLE_PIN_NUM_LCD_PCLK,
                 EXAMPLE_PIN_NUM_LCD_CS,
                 EXAMPLE_PIN_NUM_LCD_RST,
                 EXAMPLE_PIN_NUM_LCD_DATA0,
                 EXAMPLE_PIN_NUM_LCD_DATA1,
                 EXAMPLE_PIN_NUM_LCD_DATA2,
                 EXAMPLE_PIN_NUM_LCD_DATA3);
        ESP_LOGI(TAG, "LCD size: %dx%d offset=(%d,%d) mirror=(%d,%d) swap_xy=%d",
                 DISPLAY_WIDTH,
                 DISPLAY_HEIGHT,
                 DISPLAY_OFFSET_X,
                 DISPLAY_OFFSET_Y,
                 DISPLAY_MIRROR_X,
                 DISPLAY_MIRROR_Y,
                 DISPLAY_SWAP_XY);
        ESP_LOGI(TAG, "GPIO: PA=%d MOTOR=%d NFC_SW=%d IMU_INT=%d NFC_IRQ=%d",
                 AUDIO_PA_CTRL_PIN,
                 VIBRATION_MOTOR_PIN,
                 NFC_SW_PIN,
                 IMU_INT_PIN,
                 NFC_GPIO_PIN);
        ESP_LOGI(TAG, "ADC: battery channel=%d", BATTERY_ADC_CHANNEL);
    }

    i2c_master_bus_handle_t i2c_bus_ = nullptr;

    Button power_button_;
    Button middle_button_;
    Button plus_button_;
    Button minus_button_;

    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;

    Display* display_ = nullptr;
    CustomBacklight* backlight_ = nullptr;

    adc_oneshot_unit_handle_t adc_handle_ = nullptr;
    adc_cali_handle_t adc_cali_handle_ = nullptr;
    bool adc_cali_enabled_ = false;
    TaskHandle_t battery_monitor_task_ = nullptr;
    bool low_battery_shutdown_started_ = false;

    bool InitializeI2c() {
        i2c_master_bus_config_t i2c_bus_cfg = {
            .i2c_port = I2C_NUM_0,
            .sda_io_num = I2C_SDA_PIN,
            .scl_io_num = I2C_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = {
                .enable_internal_pullup = 1,
            },
        };
        DBG_CHECK(i2c_new_master_bus(&i2c_bus_cfg, &i2c_bus_));
        ESP_LOGI(TAG, "I2C initialized: SDA=%d SCL=%d", I2C_SDA_PIN, I2C_SCL_PIN);
        return true;
    }

    bool InitializeGpioOutputs() {
        gpio_config_t io_conf = {};
        io_conf.pin_bit_mask =
            (1ULL << AUDIO_PA_CTRL_PIN) |
            (1ULL << VIBRATION_MOTOR_PIN) |
            (1ULL << NFC_SW_PIN);
        io_conf.mode = GPIO_MODE_OUTPUT;
        io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
        io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
        io_conf.intr_type = GPIO_INTR_DISABLE;
        DBG_CHECK(gpio_config(&io_conf));

        // ES8311/ES7210 codec path: keep PA muted/disabled at boot.
        // BoxAudioCodec will control PA when output is enabled.
        gpio_set_level(AUDIO_PA_CTRL_PIN, AUDIO_PA_DISABLE_LEVEL);


        gpio_set_level(VIBRATION_MOTOR_PIN, VIBRATION_MOTOR_OFF_LEVEL);
        gpio_set_level(NFC_SW_PIN, 1);

        ESP_LOGI(TAG, "GPIO outputs initialized; PA GPIO%d disabled level=%d",
                 AUDIO_PA_CTRL_PIN, AUDIO_PA_DISABLE_LEVEL);
        return true;
    }

    bool InitializeGpioInputs() {
        gpio_config_t io_conf = {};
        io_conf.pin_bit_mask =
            (1ULL << IMU_INT_PIN) |
            (1ULL << NFC_GPIO_PIN);
        io_conf.mode = GPIO_MODE_INPUT;
        io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
        io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
        io_conf.intr_type = GPIO_INTR_DISABLE;
        DBG_CHECK(gpio_config(&io_conf));

        ESP_LOGI(TAG, "GPIO inputs initialized");
        return true;
    }

    bool InitializeBatteryAdc() {
        adc_oneshot_unit_init_cfg_t init_config = {
            .unit_id = ADC_UNIT_1,
        };
        DBG_CHECK(adc_oneshot_new_unit(&init_config, &adc_handle_));

        adc_oneshot_chan_cfg_t config = {
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        DBG_CHECK(adc_oneshot_config_channel(adc_handle_, BATTERY_ADC_CHANNEL, &config));

        adc_cali_curve_fitting_config_t cali_config = {
            .unit_id = ADC_UNIT_1,
            .chan = BATTERY_ADC_CHANNEL,
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };

        esp_err_t ret = adc_cali_create_scheme_curve_fitting(&cali_config, &adc_cali_handle_);
        if (ret == ESP_OK) {
            adc_cali_enabled_ = true;
            ESP_LOGI(TAG, "Battery ADC calibration enabled");
        } else {
            adc_cali_enabled_ = false;
            ESP_LOGW(TAG, "Battery ADC calibration not available: %s", esp_err_to_name(ret));
        }

        return true;
    }

    float ReadBatteryVoltage() {
        if (adc_handle_ == nullptr) {
            ESP_LOGW(TAG, "ADC not initialized");
            return 0.0f;
        }

        int raw = 0;
        esp_err_t read_ret = adc_oneshot_read(adc_handle_, BATTERY_ADC_CHANNEL, &raw);
        if (read_ret != ESP_OK) {
            ESP_LOGE(TAG, "adc_oneshot_read failed: %s", esp_err_to_name(read_ret));
            return 0.0f;
        }

        int mv = 0;
        if (adc_cali_enabled_) {
            esp_err_t cal_ret = adc_cali_raw_to_voltage(adc_cali_handle_, raw, &mv);
            if (cal_ret != ESP_OK) {
                ESP_LOGE(TAG, "adc_cali_raw_to_voltage failed: %s", esp_err_to_name(cal_ret));
                return 0.0f;
            }
        } else {
            // Uncalibrated fallback is only for debugging.
            mv = raw;
        }

        // Assumes your battery divider is 1:1, so battery voltage = ADC voltage * 2.
        float battery_voltage = (mv * 2.0f) / 1000.0f;
        ESP_LOGI(TAG, "Battery raw=%d adc=%dmV battery=%.3fV", raw, mv, battery_voltage);
        return battery_voltage;
    }

    void StartBatteryMonitor() {
        if (adc_handle_ == nullptr) {
            ESP_LOGW(TAG, "Skip battery monitor because ADC is not initialized");
            return;
        }

        if (battery_monitor_task_ != nullptr) {
            return;
        }

        BaseType_t ret = xTaskCreate(
            [](void* arg) {
                auto self = static_cast<SoulSyncTest02*>(arg);
                self->BatteryMonitorLoop();
            },
            "battery_monitor",
            4096,
            this,
            3,
            &battery_monitor_task_
        );

        if (ret == pdPASS) {
            ESP_LOGI(TAG,
                     "Battery monitor started: shutdown below %.2fV, interval=%dms, confirm=%d",
                     LOW_BATTERY_SHUTDOWN_VOLTAGE,
                     LOW_BATTERY_MONITOR_INTERVAL_MS,
                     LOW_BATTERY_CONFIRM_COUNT);
        } else {
            battery_monitor_task_ = nullptr;
            ESP_LOGE(TAG, "Failed to start battery monitor task");
        }
    }

    void BatteryMonitorLoop() {
        int low_count = 0;

        while (true) {
            float voltage = ReadBatteryVoltage();
            if (voltage > 0.0f && voltage < LOW_BATTERY_SHUTDOWN_VOLTAGE) {
                low_count++;
                ESP_LOGW(TAG,
                         "Low battery %.3fV below %.2fV (%d/%d)",
                         voltage,
                         LOW_BATTERY_SHUTDOWN_VOLTAGE,
                         low_count,
                         LOW_BATTERY_CONFIRM_COUNT);

                if (low_count >= LOW_BATTERY_CONFIRM_COUNT) {
                    ShutdownForLowBattery(voltage);
                }
            } else {
                if (low_count > 0) {
                    ESP_LOGI(TAG, "Battery voltage recovered to %.3fV", voltage);
                }
                low_count = 0;
            }

            vTaskDelay(pdMS_TO_TICKS(LOW_BATTERY_MONITOR_INTERVAL_MS));
        }
    }

    void ShutdownForLowBattery(float voltage) {
        if (low_battery_shutdown_started_) {
            return;
        }
        low_battery_shutdown_started_ = true;

        ESP_LOGW(TAG, "Battery %.3fV is too low, shutting down", voltage);

        if (display_ != nullptr) {
            display_->ShowNotification("LOW BATTERY", 1000);
        }
        vTaskDelay(pdMS_TO_TICKS(1000));

        gpio_set_level(AUDIO_PA_CTRL_PIN, AUDIO_PA_DISABLE_LEVEL);
        gpio_set_level(VIBRATION_MOTOR_PIN, VIBRATION_MOTOR_OFF_LEVEL);
        gpio_set_level(NFC_SW_PIN, 0);

        if (panel_ != nullptr) {
            esp_lcd_panel_disp_on_off(panel_, false);
        }

        ReleasePowerHoldPinForShutdown(LOW_BATTERY_POWER_HOLD_GPIO);

        ESP_LOGW(TAG, "Entering deep sleep because battery is below %.2fV", LOW_BATTERY_SHUTDOWN_VOLTAGE);
        vTaskDelay(pdMS_TO_TICKS(100));
        esp_deep_sleep_start();
    }

    void ReleasePowerHoldPinForShutdown(gpio_num_t gpio_num) {
        if (gpio_num == GPIO_NUM_NC) {
            return;
        }

        gpio_config_t io_conf = {};
        io_conf.pin_bit_mask = (1ULL << static_cast<uint32_t>(gpio_num));
        io_conf.mode = GPIO_MODE_OUTPUT;
        io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
        io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
        io_conf.intr_type = GPIO_INTR_DISABLE;
        gpio_config(&io_conf);
        gpio_set_level(gpio_num, LOW_BATTERY_POWER_HOLD_OFF_LEVEL);
        vTaskDelay(pdMS_TO_TICKS(200));
    }

    bool InitializeSpi() {
        spi_bus_config_t bus_config = {};
        bus_config.sclk_io_num = EXAMPLE_PIN_NUM_LCD_PCLK;
        bus_config.data0_io_num = EXAMPLE_PIN_NUM_LCD_DATA0;
        bus_config.data1_io_num = EXAMPLE_PIN_NUM_LCD_DATA1;
        bus_config.data2_io_num = EXAMPLE_PIN_NUM_LCD_DATA2;
        bus_config.data3_io_num = EXAMPLE_PIN_NUM_LCD_DATA3;
        bus_config.max_transfer_sz = DISPLAY_WIDTH * 80 * sizeof(uint16_t);

        DBG_CHECK(spi_bus_initialize(DISPLAY_QSPI_HOST, &bus_config, SPI_DMA_CH_AUTO));
        ESP_LOGI(TAG, "QSPI bus initialized");
        return true;
    }

    bool InitializeDisplay() {
        ESP_LOGI(TAG, "Initialize SH8601 / CO5300-like QSPI AMOLED display");

        if (!InitializeSpi()) {
            return false;
        }

        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = EXAMPLE_PIN_NUM_LCD_CS;
        io_config.dc_gpio_num = GPIO_NUM_NC;
        io_config.spi_mode = 0;
        io_config.pclk_hz = 10 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 32;
        io_config.lcd_param_bits = 8;
        io_config.flags.quad_mode = 1;

        DBG_CHECK(
            esp_lcd_new_panel_io_spi(
                (esp_lcd_spi_bus_handle_t)DISPLAY_QSPI_HOST,
                &io_config,
                &panel_io_
            )
        );

        sh8601_vendor_config_t vendor_config = {
            .init_cmds = vendor_specific_init,
            .init_cmds_size = sizeof(vendor_specific_init) / sizeof(vendor_specific_init[0]),
            .flags = {
                .use_qspi_interface = 1,
            },
        };

        const esp_lcd_panel_dev_config_t panel_config = {
            .reset_gpio_num = EXAMPLE_PIN_NUM_LCD_RST,
            .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
            .bits_per_pixel = 16,
            .vendor_config = &vendor_config,
        };

    DBG_CHECK(esp_lcd_new_panel_sh8601(
        panel_io_,
        &panel_config,
        &panel_
    ));

    DBG_CHECK(esp_lcd_panel_reset(panel_));
    DBG_CHECK(esp_lcd_panel_init(panel_));
    DBG_CHECK(esp_lcd_panel_disp_on_off(panel_, true));


        esp_err_t err = esp_lcd_panel_swap_xy(panel_, DISPLAY_SWAP_XY);
        if (err == ESP_ERR_NOT_SUPPORTED) {
            ESP_LOGW(TAG, "swap_xy is not supported by this panel, skipped");
        } else {
            DBG_CHECK(err);
        }

        err = esp_lcd_panel_mirror(panel_, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
        if (err == ESP_ERR_NOT_SUPPORTED) {
            ESP_LOGW(TAG, "mirror is not supported by this panel, skipped");
        } else {
            DBG_CHECK(err);
        }

        display_ = new CustomRoundLcdDisplay(
            panel_io_,
            panel_,
            DISPLAY_WIDTH,
            DISPLAY_HEIGHT,
            DISPLAY_OFFSET_X,
            DISPLAY_OFFSET_Y,
            DISPLAY_MIRROR_X,
            DISPLAY_MIRROR_Y,
            DISPLAY_SWAP_XY
        );

        backlight_ = new CustomBacklight(panel_io_);
        backlight_->SetBrightness(100);

        ESP_LOGI(TAG, "Display initialized successfully");
        return true;
    }

    void InitializeButtons() {
        power_button_.OnClick([this]() {
            ESP_LOGI(TAG, "Power button clicked");
        });

        power_button_.OnLongPress([this]() {
            ESP_LOGI(TAG, "Power button long pressed");
        });

        middle_button_.OnClick([this]() {
            ESP_LOGI(TAG, "Middle button clicked -> toggle chat");
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });

        middle_button_.OnLongPress([this]() {
            ESP_LOGI(TAG, "Middle button long pressed -> enter wifi config");
            EnterWifiConfigMode();
        });

        plus_button_.OnClick([this]() {
            auto codec = GetAudioCodec();
            int volume = codec->output_volume() + 10;
            if (volume > 100) volume = 100;
            codec->SetOutputVolume(volume);

            if (GetDisplay()) {
                GetDisplay()->ShowNotification("VOL " + std::to_string(volume / 10));
            }
            ESP_LOGI(TAG, "Volume up -> %d", volume);
        });

        plus_button_.OnLongPress([this]() {
            auto codec = GetAudioCodec();
            codec->SetOutputVolume(100);

            if (GetDisplay()) {
                GetDisplay()->ShowNotification("MAX VOL");
            }
            ESP_LOGI(TAG, "Volume max");
        });

        minus_button_.OnClick([this]() {
            auto codec = GetAudioCodec();
            int volume = codec->output_volume() - 10;
            if (volume < 0) volume = 0;
            codec->SetOutputVolume(volume);

            if (GetDisplay()) {
                GetDisplay()->ShowNotification("VOL " + std::to_string(volume / 10));
            }
            ESP_LOGI(TAG, "Volume down -> %d", volume);
        });

        minus_button_.OnLongPress([this]() {
            auto codec = GetAudioCodec();
            codec->SetOutputVolume(0);

            if (GetDisplay()) {
                GetDisplay()->ShowNotification("MUTED");
            }
            ESP_LOGI(TAG, "Muted");
        });
    }

    esp_err_t ProbeI2cAddress(uint8_t addr) {
        return i2c_master_probe(i2c_bus_, addr, 50);
    }

    void ScanI2c() {
        if (i2c_bus_ == nullptr) {
            ESP_LOGE(TAG, "Cannot scan I2C: i2c_bus_ is nullptr");
            return;
        }
        ESP_LOGI(TAG, "Scanning I2C bus...");
        for (uint8_t addr = 0x08; addr < 0x78; addr++) {
            esp_err_t err = i2c_master_probe(i2c_bus_, addr, 20);
            if (err == ESP_OK) {
                ESP_LOGI(TAG, "Found I2C device at 0x%02X", addr);
            }
        }
    }

    esp_err_t ReadI2cReg8(uint8_t dev_addr, uint8_t reg_addr, uint8_t* data) {
        if (data == nullptr) {
            return ESP_ERR_INVALID_ARG;
        }

        i2c_device_config_t dev_cfg = {};
        dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        dev_cfg.device_address = dev_addr;
        dev_cfg.scl_speed_hz = 100000;

        i2c_master_dev_handle_t dev_handle = nullptr;
        esp_err_t ret = i2c_master_bus_add_device(i2c_bus_, &dev_cfg, &dev_handle);
        if (ret != ESP_OK) {
            return ret;
        }

        ret = i2c_master_transmit_receive(dev_handle, &reg_addr, 1, data, 1, 100);
        i2c_master_bus_rm_device(dev_handle);
        return ret;
    }

    esp_err_t ReadI2cRegs(uint8_t dev_addr, uint8_t reg_addr, uint8_t* data, size_t len) {
        if (data == nullptr || len == 0) {
            return ESP_ERR_INVALID_ARG;
        }

        i2c_device_config_t dev_cfg = {};
        dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        dev_cfg.device_address = dev_addr;
        dev_cfg.scl_speed_hz = 100000;

        i2c_master_dev_handle_t dev_handle = nullptr;
        esp_err_t ret = i2c_master_bus_add_device(i2c_bus_, &dev_cfg, &dev_handle);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Add I2C device 0x%02X failed: %s", dev_addr, esp_err_to_name(ret));
            return ret;
        }

        ret = i2c_master_transmit_receive(dev_handle, &reg_addr, 1, data, len, 100);
        i2c_master_bus_rm_device(dev_handle);
        return ret;
    }

    void DumpImuRegisters(uint8_t start_reg, uint8_t len) {
        if (len == 0) {
            return;
        }

        uint8_t buf[32] = {0};
        if (len > sizeof(buf)) {
            len = sizeof(buf);
        }

        esp_err_t ret = ReadI2cRegs(IMU_I2C_ADDR, start_reg, buf, len);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Dump IMU regs failed: %s", esp_err_to_name(ret));
            return;
        }

        ESP_LOGI(TAG, "==== BMI270 register dump from 0x%02X ====", start_reg);
        for (uint8_t i = 0; i < len; ++i) {
            ESP_LOGI(TAG, "Reg 0x%02X = 0x%02X", start_reg + i, buf[i]);
        }
    }

    void ReadBmi270RawAccel() {
        uint8_t buf[6] = {0};
        esp_err_t ret = ReadI2cRegs(IMU_I2C_ADDR, BMI270_ACC_DATA_START_REG, buf, sizeof(buf));
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Read accel data failed: %s", esp_err_to_name(ret));
            return;
        }

        int16_t ax = (int16_t)((buf[1] << 8) | buf[0]);
        int16_t ay = (int16_t)((buf[3] << 8) | buf[2]);
        int16_t az = (int16_t)((buf[5] << 8) | buf[4]);

        ESP_LOGI(TAG, "BMI270 raw accel: ax=%d ay=%d az=%d", ax, ay, az);
    }

    void TestIMU() {
        ESP_LOGI(TAG, "==== BMI270 test start ====");

        esp_err_t ret = ProbeI2cAddress(IMU_I2C_ADDR);
        ESP_LOGI(TAG, "Probe 0x%02X: %s", IMU_I2C_ADDR, esp_err_to_name(ret));
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "BMI270 not found on I2C");
            ESP_LOGI(TAG, "==== BMI270 test end ====");
            return;
        }

        uint8_t chip_id = 0;
        ret = ReadI2cReg8(IMU_I2C_ADDR, BMI270_CHIP_ID_REG, &chip_id);
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "BMI270 CHIP_ID reg(0x00) = 0x%02X", chip_id);
            if (chip_id == BMI270_EXPECTED_CHIP_ID) {
                ESP_LOGI(TAG, "BMI270 CHIP_ID matched expected value 0x%02X", BMI270_EXPECTED_CHIP_ID);
            } else {
                ESP_LOGW(TAG, "BMI270 CHIP_ID mismatch, expected 0x%02X but got 0x%02X",
                         BMI270_EXPECTED_CHIP_ID, chip_id);
            }
        } else {
            ESP_LOGE(TAG, "Read CHIP_ID failed: %s", esp_err_to_name(ret));
        }

        uint8_t status = 0;
        ret = ReadI2cReg8(IMU_I2C_ADDR, BMI270_STATUS_REG, &status);
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "BMI270 STATUS reg(0x03) = 0x%02X", status);
        } else {
            ESP_LOGW(TAG, "Read STATUS failed: %s", esp_err_to_name(ret));
        }

        ESP_LOGI(TAG, "IMU_INT pin level = %d", gpio_get_level(IMU_INT_PIN));
        DumpImuRegisters(0x00, 0x10);
        ReadBmi270RawAccel();

        ESP_LOGI(TAG, "==== BMI270 test end ====");
    }

    void TestBatteryAdc() {
        ESP_LOGI(TAG, "==== Battery ADC test start ====");
        float v = ReadBatteryVoltage();
        ESP_LOGI(TAG, "Battery voltage = %.3f V", v);
        ESP_LOGI(TAG, "==== Battery ADC test end ====");
    }

    void TestPn7150() {
        ESP_LOGI(TAG, "==== PN7150 test start ====");

        gpio_set_level(NFC_SW_PIN, 0);
        vTaskDelay(pdMS_TO_TICKS(10));
        gpio_set_level(NFC_SW_PIN, 1);
        vTaskDelay(pdMS_TO_TICKS(20));

        esp_err_t ret = ProbeI2cAddress(PN7150_I2C_ADDR);
        ESP_LOGI(TAG, "Probe PN7150 0x%02X: %s", PN7150_I2C_ADDR, esp_err_to_name(ret));
        ESP_LOGI(TAG, "PN7150 IRQ pin level = %d", gpio_get_level(NFC_GPIO_PIN));

        ESP_LOGI(TAG, "==== PN7150 test end ====");
    }

    void TestBasicPins() {
        ESP_LOGI(TAG, "==== Basic pin self test start ====");

        ESP_LOGI(TAG, "Trigger motor");
        gpio_set_level(VIBRATION_MOTOR_PIN, 0);
        vTaskDelay(pdMS_TO_TICKS(1000));
        gpio_set_level(VIBRATION_MOTOR_PIN, 1);

        ESP_LOGI(TAG, "Keep NFC_SW enabled");
        gpio_set_level(NFC_SW_PIN, 1);

        ESP_LOGI(TAG, "IMU_INT = %d", gpio_get_level(IMU_INT_PIN));
        ESP_LOGI(TAG, "NFC_GPIO = %d", gpio_get_level(NFC_GPIO_PIN));

        ESP_LOGI(TAG, "==== Basic pin self test end ====");
    }

    void TestTfCardBasic() {
        ESP_LOGI(TAG, "==== TF card basic test start ====");

        sdmmc_host_t host = SDMMC_HOST_DEFAULT();
        host.slot = SDMMC_HOST_SLOT_1;
        host.max_freq_khz = SDMMC_FREQ_DEFAULT;

        sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();
        slot_config.width = TF_SDMMC_WIDTH;
        slot_config.clk = TF_SDMMC_CLK_PIN;
        slot_config.cmd = TF_SDMMC_CMD_PIN;
        slot_config.d0 = TF_SDMMC_D0_PIN;

        esp_err_t ret = sdmmc_host_init();
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "sdmmc_host_init failed: %s", esp_err_to_name(ret));
            ESP_LOGI(TAG, "==== TF card basic test end ====");
            return;
        }

        ret = sdmmc_host_init_slot(host.slot, &slot_config);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "sdmmc_host_init_slot failed: %s", esp_err_to_name(ret));
            sdmmc_host_deinit();
            ESP_LOGI(TAG, "==== TF card basic test end ====");
            return;
        }

        sdmmc_card_t* card = new sdmmc_card_t();
        memset(card, 0, sizeof(sdmmc_card_t));

        ret = sdmmc_card_init(&host, card);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "sdmmc_card_init failed: %s", esp_err_to_name(ret));
            delete card;
            sdmmc_host_deinit();
            ESP_LOGI(TAG, "==== TF card basic test end ====");
            return;
        }

        ESP_LOGI(TAG, "TF card initialized successfully");
        sdmmc_card_print_info(stdout, card);

        delete card;
        sdmmc_host_deinit();

        ESP_LOGI(TAG, "==== TF card basic test end ====");
    }

    void InitializeTools() {
        // Add MCP tools here later if needed.
        // For example: expose motor, battery level, NFC state, etc.
    }

public:
    SoulSyncTest02()
        : power_button_(PWR_MK_GPIO),
          middle_button_(BUTTON_MIDDLE_GPIO),
          plus_button_(BUTTON_PLUS_GPIO),
          minus_button_(BUTTON_MINUS_GPIO) {
        ESP_LOGI(TAG, "");
        ESP_LOGI(TAG, "##################################################");
        ESP_LOGI(TAG, "# SoulSyncTest02 debug boot start");
        ESP_LOGI(TAG, "##################################################");
        DebugPrintConfig();
        vTaskDelay(pdMS_TO_TICKS(500));

        bool all_ok = true;
        
        //GPIO LOG
        ESP_LOGI(TAG,
         "Motor GPIO%d configured, ON=%d OFF=%d",
         VIBRATION_MOTOR_PIN,
         VIBRATION_MOTOR_ON_LEVEL,
         VIBRATION_MOTOR_OFF_LEVEL);
        // Each step prints BEGIN / OK / FAIL. It will continue after failures,
        // so you can see all suspicious modules instead of a silent reboot.
        all_ok &= RunStep("I2C bus", [this]() {
            return InitializeI2c();
        });
        bool gpio_outputs_ok = RunStep("GPIO outputs", [this]() {
            return InitializeGpioOutputs();
        });

        all_ok &= gpio_outputs_ok;

        if (gpio_outputs_ok) {
            RunStep("Motor test after GPIO initialization", [this]() {
                VibratePattern(1, 250);
                return true;
            });
        }

        all_ok &= RunStep("GPIO inputs", [this]() {
            return InitializeGpioInputs();
        });

        all_ok &= RunStep("Battery ADC", [this]() {
            return InitializeBatteryAdc();
        });

        all_ok &= RunStep("Buttons callbacks", [this]() {
            InitializeButtons();
            return true;
        });

        bool display_ok = RunStep("Display", [this]() {
            return InitializeDisplay();
        });

        all_ok &= display_ok;

        if (display_ok) {
            vTaskDelay(pdMS_TO_TICKS(800));

            RunStep("Motor test after display initialization", [this]() {
                VibratePattern(2, 180, 150);
                return true;
            });
        }

        all_ok &= RunStep("Tools", [this]() {
            InitializeTools();
            return true;
        });

        ESP_LOGI(TAG, "");
        ESP_LOGI(TAG, "##################################################");
        ESP_LOGI(TAG, "# Init summary: %s", all_ok ? "ALL OK" : "HAS FAILED STEP");
        ESP_LOGI(TAG, "##################################################");

        // Do not scan I2C if I2C init failed; otherwise this would crash or hang.
        if (i2c_bus_ != nullptr) {
            RunStep("I2C scan", [this]() {
                ScanI2c();
                return true;
            });
            // TestIMU();
            // TestPn7150();
        } else {
            ESP_LOGE(TAG, "Skip I2C scan because i2c_bus_ is nullptr");
        }

        // Uncomment one by one only when needed.
         TestBatteryAdc();
        // TestTfCardBasic();
         TestBasicPins();

        StartBatteryMonitor();

        ESP_LOGI(TAG, "SoulSyncTest02 debug boot finished");
    }

    AudioCodec* GetAudioCodec() override {
        // ES7210 + ES8311 codec path:
        //   I2C is used to configure ES7210/ES8311 registers.
        //   I2S is used to transmit microphone/speaker audio data.
        //   MCLK is GPIO_NUM_NC if your hardware does not route MCLK from ESP32-S3.
        static BoxAudioCodec audio_codec(
            i2c_bus_,
            AUDIO_INPUT_SAMPLE_RATE,
            AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_MCLK,
            AUDIO_I2S_GPIO_BCLK,
            AUDIO_I2S_GPIO_WS,
            AUDIO_I2S_GPIO_DOUT,
            AUDIO_I2S_GPIO_DIN,
            AUDIO_PA_CTRL_PIN,
            ES8311_CODEC_DEFAULT_ADDR,
            ES7210_CODEC_DEFAULT_ADDR,
            false   // input_reference: set true only if ES7210 has an echo-reference channel wired
        );
        return &audio_codec;
    }

    Display* GetDisplay() override {
        return display_;
    }

    Backlight* GetBacklight() override {
        return backlight_;
    }
};

DECLARE_BOARD(SoulSyncTest02);
    
