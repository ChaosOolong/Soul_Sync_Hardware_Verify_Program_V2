#include <stdio.h>
#include <string.h>
#include <math.h>
#include <atomic>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "driver/i2s_tdm.h"

#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"

#include "board_config.h"

#define TAG "duplex_test"

#ifndef ES8311_CODEC_DEFAULT_ADDR
#define ES8311_CODEC_DEFAULT_ADDR 0x18
#endif

#ifndef ES7210_CODEC_DEFAULT_ADDR
#define ES7210_CODEC_DEFAULT_ADDR 0x40
#endif

#define I2C_PORT                 I2C_NUM_1
#define I2S_PORT                 I2S_NUM_0

#define SAMPLE_RATE              24000
#define AUDIO_MCLK_MULTIPLE      I2S_MCLK_MULTIPLE_256

// sample rate 10 ms
#define FRAME_SAMPLES            240


#define ES7210_CHANNELS          4

//threshold
    #define BARGE_THRESHOLD          5000
    #define BARGE_CONSECUTIVE_FRAMES 2

static i2c_master_bus_handle_t s_i2c_bus = nullptr;

static i2s_chan_handle_t s_tx_handle = nullptr;
static i2s_chan_handle_t s_rx_handle = nullptr;

static const audio_codec_data_if_t *s_data_if = nullptr;
static const audio_codec_gpio_if_t *s_gpio_if = nullptr;

static const audio_codec_ctrl_if_t *s_es8311_ctrl = nullptr;
static const audio_codec_ctrl_if_t *s_es7210_ctrl = nullptr;

static const audio_codec_if_t *s_out_codec_if = nullptr;
static const audio_codec_if_t *s_in_codec_if = nullptr;

static esp_codec_dev_handle_t s_output_dev = nullptr;
static esp_codec_dev_handle_t s_input_dev = nullptr;

static std::atomic<bool> s_playing(true);
static std::atomic<bool> s_stop_playback(false);

static void i2c_init()
{
    i2c_master_bus_config_t bus_cfg = {};
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.i2c_port = I2C_PORT;
    bus_cfg.scl_io_num = I2C_SCL_PIN;
    bus_cfg.sda_io_num = I2C_SDA_PIN;
    bus_cfg.glitch_ignore_cnt = 7;
    bus_cfg.flags.enable_internal_pullup = true;

    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &s_i2c_bus));

    ESP_LOGI(TAG, "I2C init: SDA=%d, SCL=%d, port=%d",
             (int)I2C_SDA_PIN, (int)I2C_SCL_PIN, (int)I2C_PORT);
}

static void i2s_duplex_init()
{
    i2s_chan_config_t chan_cfg = {};
    chan_cfg.id = I2S_PORT;
    chan_cfg.role = I2S_ROLE_MASTER;
    chan_cfg.dma_desc_num = 6;
    chan_cfg.dma_frame_num = 240;
    chan_cfg.auto_clear_after_cb = true;
    chan_cfg.auto_clear_before_cb = false;
    chan_cfg.intr_priority = 0;

    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &s_tx_handle, &s_rx_handle));

    i2s_std_config_t tx_std_cfg = {};
    tx_std_cfg.clk_cfg.sample_rate_hz = SAMPLE_RATE;
    tx_std_cfg.clk_cfg.clk_src = I2S_CLK_SRC_DEFAULT;
    tx_std_cfg.clk_cfg.mclk_multiple = AUDIO_MCLK_MULTIPLE;

    tx_std_cfg.slot_cfg.data_bit_width = I2S_DATA_BIT_WIDTH_16BIT;
    tx_std_cfg.slot_cfg.slot_bit_width = I2S_SLOT_BIT_WIDTH_32BIT;
    tx_std_cfg.slot_cfg.slot_mode = I2S_SLOT_MODE_STEREO;
    tx_std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_BOTH;
    tx_std_cfg.slot_cfg.ws_width = 32;
    tx_std_cfg.slot_cfg.ws_pol = false;
    tx_std_cfg.slot_cfg.bit_shift = true;
    tx_std_cfg.slot_cfg.left_align = true;

    tx_std_cfg.gpio_cfg.mclk = AUDIO_I2S_GPIO_MCLK;   // GPIO42
    tx_std_cfg.gpio_cfg.bclk = AUDIO_I2S_BCLK_PIN;    // GPIO21
    tx_std_cfg.gpio_cfg.ws = AUDIO_I2S_WS_PIN;        // GPIO48
    tx_std_cfg.gpio_cfg.dout = AUDIO_I2S_DOUT_PIN;    // GPIO47
    tx_std_cfg.gpio_cfg.din = I2S_GPIO_UNUSED;
    tx_std_cfg.gpio_cfg.invert_flags.mclk_inv = false;
    tx_std_cfg.gpio_cfg.invert_flags.bclk_inv = false;
    tx_std_cfg.gpio_cfg.invert_flags.ws_inv = false;



    i2s_tdm_config_t rx_tdm_cfg = {};
    rx_tdm_cfg.clk_cfg.sample_rate_hz = SAMPLE_RATE;
    rx_tdm_cfg.clk_cfg.clk_src = I2S_CLK_SRC_DEFAULT;
    rx_tdm_cfg.clk_cfg.mclk_multiple = AUDIO_MCLK_MULTIPLE;
    rx_tdm_cfg.clk_cfg.bclk_div = 4;

    rx_tdm_cfg.slot_cfg.data_bit_width = I2S_DATA_BIT_WIDTH_16BIT;
    rx_tdm_cfg.slot_cfg.slot_bit_width = I2S_SLOT_BIT_WIDTH_16BIT;
    rx_tdm_cfg.slot_cfg.slot_mode = I2S_SLOT_MODE_STEREO;
    rx_tdm_cfg.slot_cfg.slot_mask =
        (i2s_tdm_slot_mask_t)(I2S_TDM_SLOT0 |
                              I2S_TDM_SLOT1 |
                              I2S_TDM_SLOT2 |
                              I2S_TDM_SLOT3);
    rx_tdm_cfg.slot_cfg.ws_width = I2S_TDM_AUTO_WS_WIDTH;
    rx_tdm_cfg.slot_cfg.ws_pol = false;
    rx_tdm_cfg.slot_cfg.bit_shift = true;
    rx_tdm_cfg.slot_cfg.left_align = false;
    rx_tdm_cfg.slot_cfg.skip_mask = false;
    rx_tdm_cfg.slot_cfg.total_slot = 4;

    rx_tdm_cfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
    rx_tdm_cfg.gpio_cfg.bclk = AUDIO_I2S_BCLK_PIN;
    rx_tdm_cfg.gpio_cfg.ws = AUDIO_I2S_WS_PIN;
    rx_tdm_cfg.gpio_cfg.dout = I2S_GPIO_UNUSED;
    rx_tdm_cfg.gpio_cfg.din = AUDIO_I2S_DI_PIN;       // GPIO8
    rx_tdm_cfg.gpio_cfg.invert_flags.mclk_inv = false;
    rx_tdm_cfg.gpio_cfg.invert_flags.bclk_inv = false;
    rx_tdm_cfg.gpio_cfg.invert_flags.ws_inv = false;

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_tx_handle, &tx_std_cfg));
    ESP_ERROR_CHECK(i2s_channel_init_tdm_mode(s_rx_handle, &rx_tdm_cfg));

    ESP_ERROR_CHECK(i2s_channel_enable(s_tx_handle));
    ESP_ERROR_CHECK(i2s_channel_enable(s_rx_handle));

    ESP_LOGI(TAG, "I2S duplex init done: MCLK=%d, BCLK=%d, WS=%d, DOUT=%d, DIN=%d",
             (int)AUDIO_I2S_GPIO_MCLK,
             (int)AUDIO_I2S_BCLK_PIN,
             (int)AUDIO_I2S_WS_PIN,
             (int)AUDIO_I2S_DOUT_PIN,
             (int)AUDIO_I2S_DI_PIN);
}

static void codec_init()
{
    audio_codec_i2s_cfg_t i2s_cfg = {};
    i2s_cfg.port = I2S_PORT;
    i2s_cfg.rx_handle = s_rx_handle;
    i2s_cfg.tx_handle = s_tx_handle;

    s_data_if = audio_codec_new_i2s_data(&i2s_cfg);
    assert(s_data_if);

    s_gpio_if = audio_codec_new_gpio();
    assert(s_gpio_if);

    // ---------- ES8311 output ----------
    audio_codec_i2c_cfg_t es8311_i2c_cfg = {};
    es8311_i2c_cfg.port = I2C_PORT;
    es8311_i2c_cfg.addr = ES8311_CODEC_DEFAULT_ADDR;
    es8311_i2c_cfg.bus_handle = s_i2c_bus;

    s_es8311_ctrl = audio_codec_new_i2c_ctrl(&es8311_i2c_cfg);
    assert(s_es8311_ctrl);

    es8311_codec_cfg_t es8311_cfg = {};
    es8311_cfg.ctrl_if = s_es8311_ctrl;
    es8311_cfg.gpio_if = s_gpio_if;
    es8311_cfg.codec_mode = ESP_CODEC_DEV_WORK_MODE_DAC;
    es8311_cfg.master_mode = false;
    es8311_cfg.use_mclk = false;  
    es8311_cfg.pa_pin = AUDIO_PA_CTRL_PIN;
    es8311_cfg.pa_reverted = false;
    es8311_cfg.hw_gain.pa_voltage = 5.0;
    es8311_cfg.hw_gain.codec_dac_voltage = 3.3;

    s_out_codec_if = es8311_codec_new(&es8311_cfg);
    assert(s_out_codec_if);

    esp_codec_dev_cfg_t out_dev_cfg = {};
    out_dev_cfg.dev_type = ESP_CODEC_DEV_TYPE_OUT;
    out_dev_cfg.codec_if = s_out_codec_if;
    out_dev_cfg.data_if = s_data_if;

    s_output_dev = esp_codec_dev_new(&out_dev_cfg);
    assert(s_output_dev);

    esp_codec_dev_sample_info_t out_fs = {};
    out_fs.bits_per_sample = 16;
    out_fs.channel = 1;
    out_fs.channel_mask = 0;
    out_fs.sample_rate = SAMPLE_RATE;
    out_fs.mclk_multiple = AUDIO_MCLK_MULTIPLE;

    ESP_ERROR_CHECK(esp_codec_dev_open(s_output_dev, &out_fs));
    ESP_ERROR_CHECK(esp_codec_dev_set_out_vol(s_output_dev, 80));

    // ---------- ES7210 input ----------
    audio_codec_i2c_cfg_t es7210_i2c_cfg = {};
    es7210_i2c_cfg.port = I2C_PORT;
    es7210_i2c_cfg.addr = ES7210_CODEC_DEFAULT_ADDR;
    es7210_i2c_cfg.bus_handle = s_i2c_bus;

    s_es7210_ctrl = audio_codec_new_i2c_ctrl(&es7210_i2c_cfg);
    assert(s_es7210_ctrl);

    es7210_codec_cfg_t es7210_cfg = {};
    es7210_cfg.ctrl_if = s_es7210_ctrl;
    es7210_cfg.mic_selected = ES7210_SEL_MIC1 |
                              ES7210_SEL_MIC2 |
                              ES7210_SEL_MIC3 |
                              ES7210_SEL_MIC4;

    s_in_codec_if = es7210_codec_new(&es7210_cfg);
    assert(s_in_codec_if);

    esp_codec_dev_cfg_t in_dev_cfg = {};
    in_dev_cfg.dev_type = ESP_CODEC_DEV_TYPE_IN;
    in_dev_cfg.codec_if = s_in_codec_if;
    in_dev_cfg.data_if = s_data_if;

    s_input_dev = esp_codec_dev_new(&in_dev_cfg);
    assert(s_input_dev);

    uint32_t all_mic_mask =
        ESP_CODEC_DEV_MAKE_CHANNEL_MASK(0) |
        ESP_CODEC_DEV_MAKE_CHANNEL_MASK(1) |
        ESP_CODEC_DEV_MAKE_CHANNEL_MASK(2) |
        ESP_CODEC_DEV_MAKE_CHANNEL_MASK(3);

    esp_codec_dev_sample_info_t in_fs = {};
    in_fs.bits_per_sample = 16;
    in_fs.channel = 4;
    in_fs.channel_mask = all_mic_mask;
    in_fs.sample_rate = SAMPLE_RATE;
    in_fs.mclk_multiple = AUDIO_MCLK_MULTIPLE;

    ESP_ERROR_CHECK(esp_codec_dev_open(s_input_dev, &in_fs));
    ESP_ERROR_CHECK(esp_codec_dev_set_in_channel_gain(s_input_dev, all_mic_mask, 30));

    ESP_LOGI(TAG, "Codec init done: ES8311 OUT + ES7210 IN");
}

static void tx_task(void *arg)
{
    int16_t pcm[FRAME_SAMPLES];
    int sample_index = 0;

    const int tone_hz = 1000;
    const int amp = 5000;

    ESP_LOGW(TAG, "TX task started. Playing test tone. Speak to mic to interrupt.");

    while (true) {
        if (s_stop_playback.load()) {
            memset(pcm, 0, sizeof(pcm));
            esp_codec_dev_write(s_output_dev, pcm, sizeof(pcm));
            s_playing.store(false);
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        for (int i = 0; i < FRAME_SAMPLES; ++i) {
            bool high = ((sample_index * tone_hz) / SAMPLE_RATE) & 1;
            pcm[i] = high ? amp : -amp;
            sample_index++;
        }

        esp_err_t ret = esp_codec_dev_write(s_output_dev, pcm, sizeof(pcm));
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "esp_codec_dev_write failed: %s", esp_err_to_name(ret));
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
}

static void rx_task(void *arg)
{
    int16_t pcm[FRAME_SAMPLES * ES7210_CHANNELS];

    int64_t last_log_us = 0;
    int consecutive_voice = 0;

    int64_t start_us = esp_timer_get_time();

    while (true) {
        esp_err_t ret = esp_codec_dev_read(s_input_dev, pcm, sizeof(pcm));
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "esp_codec_dev_read failed: %s", esp_err_to_name(ret));
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        int64_t abs_sum[ES7210_CHANNELS] = {0};
        int16_t min_v[ES7210_CHANNELS] = {32767, 32767, 32767, 32767};
        int16_t max_v[ES7210_CHANNELS] = {-32768, -32768, -32768, -32768};

        for (int i = 0; i < FRAME_SAMPLES; ++i) {
            for (int ch = 0; ch < ES7210_CHANNELS; ++ch) {
                int16_t v = pcm[i * ES7210_CHANNELS + ch];

                if (v < min_v[ch]) min_v[ch] = v;
                if (v > max_v[ch]) max_v[ch] = v;

                abs_sum[ch] += (v >= 0) ? v : -v;
            }
        }

        int mean_abs[ES7210_CHANNELS];
        for (int ch = 0; ch < ES7210_CHANNELS; ++ch) {
            mean_abs[ch] = abs_sum[ch] / FRAME_SAMPLES;
        }

        int64_t now_us = esp_timer_get_time();

        int mic0_level = mean_abs[0];
        int mic1_level = mean_abs[2];
        int voice_level = mic0_level > mic1_level ? mic0_level : mic1_level;

        if (now_us - last_log_us > 500000) {
            ESP_LOGI(TAG,
                     "playing=%d stopped=%d voice=%d | slot0=%d slot1=%d slot2=%d slot3=%d | "
                     "minmax0=[%d,%d] minmax2=[%d,%d]",
                     (int)s_playing.load(),
                     (int)s_stop_playback.load(),
                     voice_level,
                     mean_abs[0], mean_abs[1], mean_abs[2], mean_abs[3],
                     min_v[0], max_v[0],
                     min_v[2], max_v[2]);

            last_log_us = now_us;
        }

        bool startup_ignore = (now_us - start_us) < 3000000;

        if (!startup_ignore && s_playing.load() && voice_level > BARGE_THRESHOLD) {
            consecutive_voice++;
        } else {
            consecutive_voice = 0;
        }

        if (s_playing.load() && consecutive_voice >= BARGE_CONSECUTIVE_FRAMES) {
            ESP_LOGW(TAG,
                     "BARGE-IN detected! voice_level=%d, threshold=%d. Stop playback.",
                     voice_level, BARGE_THRESHOLD);

            s_stop_playback.store(true);
        }
    }
}

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "Audio duplex test start");

    gpio_config_t pa_cfg = {};
    pa_cfg.pin_bit_mask = 1ULL << AUDIO_PA_CTRL_PIN;
    pa_cfg.mode = GPIO_MODE_OUTPUT;
    pa_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    pa_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    pa_cfg.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&pa_cfg);
    gpio_set_level(AUDIO_PA_CTRL_PIN, AUDIO_PA_ENABLE_LEVEL);

    i2c_init();
    i2s_duplex_init();
    codec_init();

    xTaskCreatePinnedToCore(rx_task, "rx_task", 8192, nullptr, 6, nullptr, 0);
    xTaskCreatePinnedToCore(tx_task, "tx_task", 8192, nullptr, 5, nullptr, 1);
}