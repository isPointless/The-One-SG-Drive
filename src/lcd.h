// Display driver: ST7789 over SPI (ESP-IDF esp_lcd, DMA) + LVGL registration.
// Panel geometry/orientation comes from the board header.
#pragma once
#include <stdint.h>

void lcd_init();                   // initialises LVGL, the SPI bus and the panel
void lcd_backlight(uint8_t level); // 0..255
void lcd_sleep();                  // panel off before deep sleep
