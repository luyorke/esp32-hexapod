#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "driver/gpio.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_dev.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LCD_WIDTH   240
#define LCD_HEIGHT  280

/* RGB565 color macros */
#define RGB565(r,g,b)  ((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3))
#define COLOR_BLACK    RGB565(0,   0,   0)
#define COLOR_WHITE    RGB565(255, 255, 255)
#define COLOR_RED      RGB565(255, 0,   0)
#define COLOR_GREEN    RGB565(0,   255, 0)
#define COLOR_BLUE     RGB565(0,   0,   255)
#define COLOR_CYAN     RGB565(0,   255, 255)
#define COLOR_YELLOW   RGB565(255, 255, 0)
#define COLOR_ORANGE   RGB565(255, 165, 0)
#define COLOR_DARK_GRAY  RGB565(64,  64,  64)
#define COLOR_GRAY     RGB565(128, 128, 128)

bool lcd_display_init(void);
void lcd_set_backlight(uint8_t duty);
esp_lcd_panel_handle_t lcd_get_panel_handle(void);

/* Touch */
#define CST816T_I2C_ADDR  0x15
bool cst816t_init(int i2c_num, gpio_num_t int_pin);
bool cst816t_read(uint16_t *x, uint16_t *y, bool *pressed);

#ifdef __cplusplus
}
#endif
