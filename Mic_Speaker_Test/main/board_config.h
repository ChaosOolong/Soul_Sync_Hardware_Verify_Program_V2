
#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

#include <driver/gpio.h>

//audio
#define AUDIO_INPUT_SAMPLE_RATE       24000
#define AUDIO_OUTPUT_SAMPLE_RATE      24000

#define AUDIO_I2S_WS_PIN            GPIO_NUM_48
#define AUDIO_I2S_BCLK_PIN          GPIO_NUM_21
#define AUDIO_I2S_DOUT_PIN          GPIO_NUM_47
#define AUDIO_I2S_DI_PIN            GPIO_NUM_8

#define AUDIO_PA_CTRL_PIN            GPIO_NUM_18


#define AUDIO_PA_ENABLE_LEVEL         1
#define AUDIO_PA_DISABLE_LEVEL        0

//button
#define BUTTON_PLUS_GPIO            GPIO_NUM_0
#define BUTTON_MIDDLE_GPIO          GPIO_NUM_40
#define BUTTON_MINUS_GPIO           GPIO_NUM_3

//power
#define PWR_MK_GPIO                 GPIO_NUM_43

//screens
#define EXAMPLE_PIN_NUM_LCD_CS      GPIO_NUM_14
#define EXAMPLE_PIN_NUM_LCD_PCLK    GPIO_NUM_9
#define EXAMPLE_PIN_NUM_LCD_DATA0   GPIO_NUM_10
#define EXAMPLE_PIN_NUM_LCD_DATA1   GPIO_NUM_11
#define EXAMPLE_PIN_NUM_LCD_DATA2   GPIO_NUM_12
#define EXAMPLE_PIN_NUM_LCD_DATA3   GPIO_NUM_13
#define EXAMPLE_PIN_NUM_LCD_RST     GPIO_NUM_15
#define EXAMPLE_PIN_NUM_LCD_TE      GPIO_NUM_16

#define DISPLAY_WIDTH       466
#define DISPLAY_HEIGHT      466
#define DISPLAY_MIRROR_X    false
#define DISPLAY_MIRROR_Y    false
#define DISPLAY_SWAP_XY     false

#define DISPLAY_OFFSET_X  6
#define DISPLAY_OFFSET_Y  0

#define DISPLAY_BACKLIGHT_PIN               GPIO_NUM_NC
#define DISPLAY_BACKLIGHT_OUTPUT_INVERT     false

//USB
#define USB_DN_PIN           GPIO_NUM_19
#define USB_DP_PIN           GPIO_NUM_20

//motor
#define VIBRATION_MOTOR_PIN               GPIO_NUM_41

//IMU
#define IMU_INT_PIN        GPIO_NUM_44

//I2C
#define I2C_SCL_PIN        GPIO_NUM_38
#define I2C_SDA_PIN        GPIO_NUM_39

//NFC
#define PN7150_SW_PIN         GPIO_NUM_45
#define PN7150_GPIO_PIN       GPIO_NUM_46
#define PN7150_I2C_ADDR              0x28

//TF card
#define TF_SDMMC_CMD_PIN      GPIO_NUM_4
#define TF_SDMMC_CLK_PIN      GPIO_NUM_6
#define TF_SDMMC_D0_PIN       GPIO_NUM_7


//battery level
#define BATTERY_LEVEL_PIN        GPIO_NUM_5
#define BATTERY_CHARGING_LEVEL_PIN GPIO_NUM_17





// compatibility aliases
#define AUDIO_PA_EN_GPIO              AUDIO_PA_CTRL_PIN

#define AUDIO_I2S_GPIO_BCLK           AUDIO_I2S_BCLK_PIN
#define AUDIO_I2S_GPIO_WS             AUDIO_I2S_WS_PIN
#define AUDIO_I2S_GPIO_DOUT           AUDIO_I2S_DOUT_PIN
#define AUDIO_I2S_GPIO_DIN            AUDIO_I2S_DI_PIN

#define AUDIO_I2C_SCL_PIN             I2C_SCL_PIN
#define AUDIO_I2C_SDA_PIN             I2C_SDA_PIN

#define BUTTON_PWR_GPIO               PWR_MK_GPIO

#define NFC_SW_PIN                    PN7150_SW_PIN
#define NFC_GPIO_PIN                  PN7150_GPIO_PIN
#define PN7150_VEN_PIN                PN7150_SW_PIN
#define PN7150_IRQ_PIN                PN7150_GPIO_PIN
#define AUDIO_CODEC_PA_PIN            AUDIO_PA_CTRL_PIN
#define AUDIO_CODEC_PA_GPIO           AUDIO_PA_CTRL_PIN
#define AUDIO_I2S_GPIO_MCLK           GPIO_NUM_42
#define AUDIO_CODEC_PA_PIN            AUDIO_PA_CTRL_PIN
#define AUDIO_CODEC_PA_GPIO           AUDIO_PA_CTRL_PIN

#define USB_IN_DETECT_PIN             BATTERY_CHARGING_LEVEL_PIN

#define TF_SDMMC_WIDTH                1



#endif // _BOARD_CONFIG_H_
