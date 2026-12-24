/*
 * LilyGO T-Display-S3 (touch version) pin map for the FR7 zoom controller.
 *
 * Board facts (chip confirmed with esptool on 2026-12-05: ESP32-S3 QFN56 rev v0.2,
 * 8 MB embedded octal PSRAM, 16 MB flash, native USB-Serial/JTAG):
 *
 *   Header GPIOs (13):  1 2 3 10 11 12 13 16 17 18 21 43 44
 *   Onboard buttons:    GPIO0 (BOOT, strapping - do not use) and GPIO14 (KEY)
 *   LCD bus (not on header, unused here): 5 6 7 8 9 15(LCD power) 38(backlight) 39-42 45-48
 *   Octal PSRAM (reserved): 35 36 37      USB: 19 20      Battery ADC: 4
 *   Strapping pins: 0 3 45 46
 *
 * !!! TOUCH FLEX MUST BE DISCONNECTED !!!
 * On the touch version the CST816 touch controller sits on header pins:
 *   GPIO18 = TOUCH_SDA, GPIO17 = TOUCH_SCL, GPIO16 = TOUCH_INT, GPIO21 = TOUCH_RST.
 * GPIO 16, 17, 18 and 21 are only safe for our signals with the touch/display flex
 * unplugged; otherwise the touch IC would drive/load them. Any pull-ups left on the
 * main board for the touch I2C are harmless here (UART lines idle high; buttons use
 * pull-ups anyway). PIN_TOUCH_FLEX_REMOVED documents the assumption.
 *
 * GPIO43 boot banner: 43/44 are the ESP32-S3 UART0 pins, and the ROM bootloader prints a
 * short banner at 115200 baud on GPIO43 at every reset. VISCA TX therefore sits on GPIO3
 * (decided 2026-12-24) and GPIO43 drives the status LED, which only flickers. Firmware logs
 * go to USB-Serial/JTAG (sdkconfig). GPIO3 is a strapping pin (JTAG source select, ignored
 * with default eFuses); give it an external 10 kOhm pull-up to 3V3 so the line idles at
 * mark while the chip is in reset.
 *
 * All assignments marked [U] in PLAN.md: verify against LilyGO's pin diagram before soldering.
 */
#pragma once

#define PIN_TOUCH_FLEX_REMOVED   1   /* build-time reminder; see above */

/* ---- VISCA link to the camera (UART1 via ADuM1201 + SP3232 transceiver) ---- */
#define PIN_VISCA_TX             3   /* -> ADuM side-1 "MCU->iso" input -> T1IN; 10 kOhm pull-up to 3V3 */
#define PIN_VISCA_RX             44  /* <- ADuM side-1 "iso->MCU" output <- R1OUT */
#define VISCA_UART_PORT          1   /* UART_NUM_1 (UART0 left to the ROM) */
#define VISCA_BAUD_NOMINAL       38400
#define VISCA_BAUD_TRIM_PERMILLE 10  /* +1.0 % -> 38784 baud (DG: +0..+4 %, never slow) */

/* ---- TMC2209 motor driver (UART2, single-wire PDN_UART) ---- */
#define PIN_TMC_TX               17  /* via 1 kOhm to PDN_UART   (touch SCL on touch boards!) */
#define PIN_TMC_RX               18  /* direct to PDN_UART        (touch SDA on touch boards!) */
#define TMC_UART_PORT            2
#define PIN_TMC_STEP             1
#define PIN_TMC_DIR              2
#define PIN_TMC_EN               10  /* active low; external 10 kOhm pull-up keeps driver off at boot */
#define PIN_TMC_DIAG             11  /* StallGuard, secondary stall input (polarity to confirm) */

/* ---- I2C bus: AS5600 encoder (0x36) only. The FRAM (C15) was dropped on 2026-12-05;
 *      settings live in the onboard NVS flash (components/nvs_store). ---- */
#define PIN_I2C_SDA              12
#define PIN_I2C_SCL              13
#define I2C_BUS_PORT             0
#define I2C_BUS_HZ               400000
#define I2C_ADDR_AS5600          0x36

/* ---- Buttons (to GND, internal pull-ups) ---- */
#define PIN_BTN_INIT             14  /* onboard KEY: manual OPTION UNIT INITIALIZE (vendor extra) */
#define PIN_BTN_JOG_PLUS         16  /* (touch INT on touch boards!) */
#define PIN_BTN_JOG_MINUS        21  /* (touch RST on touch boards!) */

/* ---- Status LED / latency probe ---- */
#define PIN_STATUS_PROBE         43  /* LED + 1 kOhm to GND. Carries the ROM banner at reset.
                                        Latency builds pulse it: high at RX FF, low after the reply is queued. */
