#pragma once
#define BTN_DOWN_GPIO 0
#define BTN_UP_GPIO 1
#define BTN_OK_GPIO 2
#define LED_MSG_GPIO 3
#define LED_RELAY_GPIO 4
#define LED_STATUS_GPIO 5
#define LCD_SCK_GPIO 6
#define LCD_MOSI_GPIO 7
#define LCD_RST_GPIO 20
#define LCD_DC_GPIO 19
#define LCD_BL_GPIO 18
/* ST7789 240x240, no CS. 180 degrees relative to verified test: MADCTL=0, Y offset=0.
 * GPIO12/13: native USB only. GPIO15/21/22/23 unused. */
