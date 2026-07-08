#include "box_audio_codec.h"

#include <esp_log.h>
#include <esp_timer.h>
#include <driver/i2c_master.h>
#include <driver/i2s_tdm.h>
#include <driver/gpio.h>

// Confirmed by your microphone-working 1.cc: ES7210 data is on slot 2.
#define ES7210_CAPTURE_SLOT 0
static_assert(ES7210_CAPTURE_SLOT >= 0 && ES7210_CAPTURE_SLOT <= 3,
              "ES7210_CAPTURE_SLOT must be 0, 1, 2, or 3");

#define TAG "BoxAudioCodec"

// One-time 1 kHz speaker test. Set to 0 after both paths are confirmed.
#define SPEAKER_DIAGNOSTIC_TONE 1

static void PlaySpeakerDiagnosticTone(esp_codec_dev_handle_t dev, int sample_rate) {
#if SPEAKER_DIAGNOSTIC_TONE
    constexpr int kToneHz = 1000;
    constexpr int kAmplitude = 7000;
    constexpr int kChunkSamples = 240;  // 10 ms at 24 kHz
    constexpr int kChunks = 50;         // 0.5 s
    int16_t pcm[kChunkSamples];
    
    for (int chunk = 0; chunk < kChunks; ++chunk) {
        for (int i = 0; i < kChunkSamples; ++i) {
            const int sample_index = chunk * kChunkSamples + i;
            const bool high = ((sample_index * kToneHz) / sample_rate) & 1;
            pcm[i] = high ? kAmplitude : -kAmplitude;
        }
        const esp_err_t ret = esp_codec_dev_write(dev, pcm, sizeof(pcm));
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Speaker diagnostic tone write failed: %s", esp_err_to_name(ret));
            return;
        }
    }
    ESP_LOGW(TAG, "Speaker diagnostic tone sent (1 kHz, 0.5 s)");
#endif
}

// Keep this value identical in both the initial I2S configuration and the
// esp_codec_dev_sample_info_t passed to esp_codec_dev_open().  This prevents
// the codec layer from reconfiguring MCLK with a different/default setting.
#define AUDIO_MCLK_MULTIPLE I2S_MCLK_MULTIPLE_256

// V4 runtime clock fix:
// In Xiaozhi v2.2.2, AudioCodec::Start() enables both I2S channels once,
// but later EnableInput(false)/EnableOutput(false) close the codec devices.
// When recording starts again while speaker output remains disabled, GPIO42
// MCLK/BCLK/WS are owned by TX and may be off. Keep track of the initial
// startup and re-enable TX only on a later mic re-open, after the input
// device has finished configuring RX.
static bool s_initial_output_open_completed = false;

BoxAudioCodec::BoxAudioCodec(void* i2c_master_handle, int input_sample_rate, int output_sample_rate,
    gpio_num_t mclk, gpio_num_t bclk, gpio_num_t ws, gpio_num_t dout, gpio_num_t din,
    gpio_num_t pa_pin, uint8_t es8311_addr, uint8_t es7210_addr, bool input_reference) {
    duplex_ = true;
    input_reference_ = input_reference;
    input_channels_ = input_reference_ ? 2 : 1;
    input_sample_rate_ = input_sample_rate;
    output_sample_rate_ = output_sample_rate;
    input_gain_ = 30;

    CreateDuplexChannels(mclk, bclk, ws, dout, din);

    // Do initialize of related interface: data_if, ctrl_if and gpio_if
    audio_codec_i2s_cfg_t i2s_cfg = {
        .port = I2S_NUM_0,
        .rx_handle = rx_handle_,
        .tx_handle = tx_handle_,
    };
    data_if_ = audio_codec_new_i2s_data(&i2s_cfg);
    assert(data_if_ != NULL);

    // Output: ES8311 DAC
    audio_codec_i2c_cfg_t i2c_cfg = {
        .port = (i2c_port_t)1,
        .addr = es8311_addr,
        .bus_handle = i2c_master_handle,
    };
    out_ctrl_if_ = audio_codec_new_i2c_ctrl(&i2c_cfg);
    assert(out_ctrl_if_ != NULL);

    gpio_if_ = audio_codec_new_gpio();
    assert(gpio_if_ != NULL);

    es8311_codec_cfg_t es8311_cfg = {};
    es8311_cfg.ctrl_if = out_ctrl_if_;
    es8311_cfg.gpio_if = gpio_if_;
    es8311_cfg.codec_mode = ESP_CODEC_DEV_WORK_MODE_DAC;
    es8311_cfg.pa_pin = pa_pin;
    // Keep physical MCLK on GPIO42 for ES7210 capture, but configure ES8311
    // in BCLK/LRCK clock mode. This is the only codec-mode change from 1.cc.
    es8311_cfg.use_mclk = false;
    es8311_cfg.hw_gain.pa_voltage = 5.0;
    es8311_cfg.hw_gain.codec_dac_voltage = 3.3;
    out_codec_if_ = es8311_codec_new(&es8311_cfg);
    assert(out_codec_if_ != NULL);

    esp_codec_dev_cfg_t dev_cfg = {
        .dev_type = ESP_CODEC_DEV_TYPE_OUT,
        .codec_if = out_codec_if_,
        .data_if = data_if_,
    };
    output_dev_ = esp_codec_dev_new(&dev_cfg);
    assert(output_dev_ != NULL);

    // Input: ES7210 ADC
    i2c_cfg.addr = es7210_addr;
    in_ctrl_if_ = audio_codec_new_i2c_ctrl(&i2c_cfg);
    assert(in_ctrl_if_ != NULL);

    es7210_codec_cfg_t es7210_cfg = {};
    es7210_cfg.ctrl_if = in_ctrl_if_;
    es7210_cfg.mic_selected = ES7210_SEL_MIC1 |
                              ES7210_SEL_MIC2 |
                              ES7210_SEL_MIC3 |
                              ES7210_SEL_MIC4;
    in_codec_if_ = es7210_codec_new(&es7210_cfg);
    assert(in_codec_if_ != NULL);

    dev_cfg.dev_type = ESP_CODEC_DEV_TYPE_IN;
    dev_cfg.codec_if = in_codec_if_;
    input_dev_ = esp_codec_dev_new(&dev_cfg);
    assert(input_dev_ != NULL);

    ESP_LOGI(TAG, "BoxAudioDevice initialized (MERGE-V4: TX MCLK runtime keepalive, ES8311 no-MCLK mode)");
}

BoxAudioCodec::~BoxAudioCodec() {
    ESP_ERROR_CHECK(esp_codec_dev_close(output_dev_));
    esp_codec_dev_delete(output_dev_);
    ESP_ERROR_CHECK(esp_codec_dev_close(input_dev_));
    esp_codec_dev_delete(input_dev_);

    audio_codec_delete_codec_if(in_codec_if_);
    audio_codec_delete_ctrl_if(in_ctrl_if_);
    audio_codec_delete_codec_if(out_codec_if_);
    audio_codec_delete_ctrl_if(out_ctrl_if_);
    audio_codec_delete_gpio_if(gpio_if_);
    audio_codec_delete_data_if(data_if_);
}

void BoxAudioCodec::CreateDuplexChannels(gpio_num_t mclk, gpio_num_t bclk, gpio_num_t ws,
                                          gpio_num_t dout, gpio_num_t din) {
    assert(input_sample_rate_ == output_sample_rate_);

    i2s_chan_config_t chan_cfg = {
        .id = I2S_NUM_0,
        .role = I2S_ROLE_MASTER,
        .dma_desc_num = AUDIO_CODEC_DMA_DESC_NUM,
        .dma_frame_num = AUDIO_CODEC_DMA_FRAME_NUM,
        .auto_clear_after_cb = true,
        .auto_clear_before_cb = false,
        .intr_priority = 0,
    };
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &tx_handle_, &rx_handle_));

    i2s_std_config_t std_cfg = {
        .clk_cfg = {
            .sample_rate_hz = (uint32_t)output_sample_rate_,
            .clk_src = I2S_CLK_SRC_DEFAULT,
            .ext_clk_freq_hz = 0,
            .mclk_multiple = AUDIO_MCLK_MULTIPLE,
        },
        .slot_cfg = {
            .data_bit_width = I2S_DATA_BIT_WIDTH_16BIT,
            .slot_bit_width = I2S_SLOT_BIT_WIDTH_AUTO,
            .slot_mode = I2S_SLOT_MODE_STEREO,
            .slot_mask = I2S_STD_SLOT_BOTH,
            .ws_width = I2S_DATA_BIT_WIDTH_16BIT,
            .ws_pol = false,
            .bit_shift = true,
            .left_align = true,
            .big_endian = false,
            .bit_order_lsb = false,
        },
        .gpio_cfg = {
            .mclk = mclk,
            .bclk = bclk,
            .ws = ws,
            .dout = dout,
            .din = I2S_GPIO_UNUSED,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };

    i2s_tdm_config_t tdm_cfg = {
        .clk_cfg = {
            .sample_rate_hz = (uint32_t)input_sample_rate_,
            .clk_src = I2S_CLK_SRC_DEFAULT,
            .ext_clk_freq_hz = 0,
            .mclk_multiple = AUDIO_MCLK_MULTIPLE,
            .bclk_div = 8,
        },
        .slot_cfg = {
            .data_bit_width = I2S_DATA_BIT_WIDTH_16BIT,
            .slot_bit_width = I2S_SLOT_BIT_WIDTH_AUTO,
            .slot_mode = I2S_SLOT_MODE_STEREO,
            .slot_mask = i2s_tdm_slot_mask_t(I2S_TDM_SLOT0 | I2S_TDM_SLOT1 |
                                              I2S_TDM_SLOT2 | I2S_TDM_SLOT3),
            .ws_width = I2S_TDM_AUTO_WS_WIDTH,
            .ws_pol = false,
            .bit_shift = true,
            .left_align = false,
            .big_endian = false,
            .bit_order_lsb = false,
            .skip_mask = false,
            .total_slot = I2S_TDM_AUTO_SLOT_NUM,
        },
        .gpio_cfg = {
            // ESP32-S3 can route the physical MCLK output to only one channel.
            // The TX channel above owns GPIO42 and therefore drives the shared
            // ES8311/ES7210 MCLK net.  RX still receives BCLK/WS/DIN normally.
            .mclk = I2S_GPIO_UNUSED,
            .bclk = bclk,
            .ws = ws,
            .dout = I2S_GPIO_UNUSED,
            .din = din,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_handle_, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_init_tdm_mode(rx_handle_, &tdm_cfg));

    ESP_LOGI(TAG,
             "Duplex channels created: MCLK GPIO=%d, MCLK=%d x Fs (%d Hz)",
             (int)mclk,
             (int)AUDIO_MCLK_MULTIPLE,
             input_sample_rate_);

    // Do NOT enable either channel here. In this project AudioCodec::Start()
    // enables TX and RX before it calls EnableInput()/EnableOutput().
}

void BoxAudioCodec::SetOutputVolume(int volume) {
    ESP_ERROR_CHECK(esp_codec_dev_set_out_vol(output_dev_, volume));
    AudioCodec::SetOutputVolume(volume);
}

void BoxAudioCodec::EnableInput(bool enable) {
    std::lock_guard<std::mutex> lock(data_if_mutex_);
    if (enable == input_enabled_) {
        return;
    }

    if (enable) {
        const uint32_t mic_mask = ESP_CODEC_DEV_MAKE_CHANNEL_MASK(ES7210_CAPTURE_SLOT);

        // The physical I2S/TDM link contains four slots. mic_mask selects which
        // ES7210 microphone slot is passed to Xiaozhi as its mono input.
        esp_codec_dev_sample_info_t fs = {
            .bits_per_sample = 16,
            .channel = 4,
            .channel_mask = mic_mask,
            .sample_rate = (uint32_t)input_sample_rate_,
            .mclk_multiple = AUDIO_MCLK_MULTIPLE,
        };

        if (input_reference_) {
            fs.channel_mask |= ESP_CODEC_DEV_MAKE_CHANNEL_MASK(1);
        }

        ESP_LOGW(TAG,
                 "MIC capture test: ES7210 TDM slot=%d, mask=0x%lx, MCLK=%d x Fs",
                 ES7210_CAPTURE_SLOT,
                 (unsigned long)fs.channel_mask,
                 (int)fs.mclk_multiple);

        ESP_ERROR_CHECK(esp_codec_dev_open(input_dev_, &fs));
        ESP_ERROR_CHECK(esp_codec_dev_set_in_channel_gain(input_dev_, mic_mask, input_gain_));

        // During the first boot AudioCodec::Start() has already enabled TX,
        // so do not touch it. On later user-initiated listening sessions,
        // however, the framework has closed output_dev_ and TX is off. TX owns
        // GPIO42 MCLK on this board; without it ES7210 produces a stream of 0.
        if (s_initial_output_open_completed && !output_enabled_) {
            const esp_err_t tx_ret = i2s_channel_enable(tx_handle_);
            if (tx_ret == ESP_OK) {
                ESP_LOGW(TAG,
                         "MIC runtime clock: re-enabled I2S TX so GPIO42 MCLK/BCLK/WS keep ES7210 clocked");
            } else if (tx_ret == ESP_ERR_INVALID_STATE) {
                ESP_LOGW(TAG,
                         "MIC runtime clock: TX was already enabled; continuing");
            } else {
                ESP_ERROR_CHECK(tx_ret);
            }
        }
    } else {
        ESP_ERROR_CHECK(esp_codec_dev_close(input_dev_));
    }

    AudioCodec::EnableInput(enable);
}

void BoxAudioCodec::EnableOutput(bool enable) {
    std::lock_guard<std::mutex> lock(data_if_mutex_);
    if (enable == output_enabled_) {
        return;
    }

    if (enable) {
        // Keep 256 x Fs here as well. esp_codec_dev_open() can reconfigure the
        // I2S clock from this structure, so do not set mclk_multiple to 0.
        esp_codec_dev_sample_info_t fs = {
            .bits_per_sample = 16,
            .channel = 1,
            .channel_mask = 0,
            .sample_rate = (uint32_t)output_sample_rate_,
            .mclk_multiple = AUDIO_MCLK_MULTIPLE,
        };
        ESP_LOGI(TAG, "Speaker open: Fs=%lu, MCLK=%d x Fs; ES8311 use_mclk=false",
                 (unsigned long)fs.sample_rate, (int)fs.mclk_multiple);
        ESP_ERROR_CHECK(esp_codec_dev_open(output_dev_, &fs));

        // Force a known audible volume only while validating both paths.
        ESP_ERROR_CHECK(esp_codec_dev_set_out_vol(output_dev_, 100));

        static bool diagnostic_tone_sent = false;
        if (!diagnostic_tone_sent) {
            PlaySpeakerDiagnosticTone(output_dev_, output_sample_rate_);
            diagnostic_tone_sent = true;
        }
    } else {
        ESP_ERROR_CHECK(esp_codec_dev_close(output_dev_));
    }

    AudioCodec::EnableOutput(enable);

    // Set only after the first successful boot-time output open. Subsequent
    // mic re-opens can now distinguish the normal Start() sequence from the
    // power-saving close/reopen sequence used by AudioService.
    if (enable) {
        s_initial_output_open_completed = true;
    }
}

int BoxAudioCodec::Read(int16_t* dest, int samples) {
    if (!input_enabled_) {
        return samples;
    }

    esp_err_t ret = esp_codec_dev_read(input_dev_, (void*)dest, samples * sizeof(int16_t));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "MIC read failed: %s", esp_err_to_name(ret));
        return 0;
    }

    static int64_t last_log_time_us = 0;
    const int64_t now_us = esp_timer_get_time();

    if (samples > 0 && now_us - last_log_time_us > 500000) {
        int32_t min_value = 32767;
        int32_t max_value = -32768;
        int64_t abs_sum = 0;

        for (int i = 0; i < samples; ++i) {
            const int32_t value = dest[i];
            if (value < min_value) {
                min_value = value;
            }
            if (value > max_value) {
                max_value = value;
            }
            abs_sum += (value >= 0) ? value : -value;
        }

        ESP_LOGI(TAG,
                 "MIC PCM (slot %d): n=%d min=%ld max=%ld mean_abs=%ld",
                 ES7210_CAPTURE_SLOT,
                 samples,
                 (long)min_value,
                 (long)max_value,
                 (long)(abs_sum / samples));

        last_log_time_us = now_us;
    }

    return samples;
}

int BoxAudioCodec::Write(const int16_t* data, int samples) {
    if (output_enabled_) {
        ESP_ERROR_CHECK_WITHOUT_ABORT(
            esp_codec_dev_write(output_dev_, (void*)data, samples * sizeof(int16_t))
        );
    }
    return samples;
}
