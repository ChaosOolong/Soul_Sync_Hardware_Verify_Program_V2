# NFC_Debug_Test

Minimal ESP-IDF project for PN7150 NFC bring-up on the SoulSync ESP32-S3 board.

The project reuses pin definitions from `../SoulSync_Voice_Test_Music/main/config.h`:

- I2C SCL/SDA: `I2C_SCL_PIN`, `I2C_SDA_PIN`
- PN7150 VEN/SW: `PN7150_VEN_PIN`
- PN7150 IRQ/GPIO: `PN7150_IRQ_PIN`
- PN7150 I2C address: `PN7150_I2C_ADDR`

Runtime checks:

- Power-cycles PN7150 through VEN/SW.
- Scans the I2C bus.
- Tries NCI `CORE_RESET_CMD` and `CORE_INIT_CMD`.
- Prints IRQ level and any pending NCI packets once per second.
