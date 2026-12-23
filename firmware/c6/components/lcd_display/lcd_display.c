#include "lcd_display.h"
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_st7789.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/ledc.h"
#include "driver/i2c.h"
#include "qmi8658a.h"
#include "lvgl.h"

LV_FONT_DECLARE(lv_font_montserrat_14);

static const char *TAG = "lcd";

/* ================================================================
 *  Pin assignments
 * ================================================================ */
#define PIN_LCD_SCLK  1
#define PIN_LCD_MOSI  2
#define PIN_LCD_DC    3
#define PIN_LCD_RST   4
#define PIN_LCD_CS    5
#define PIN_LCD_BL    6

#define LCD_HOST      SPI2_HOST

/* Backlight PWM */
#define LEDC_TIMER      LEDC_TIMER_0
#define LEDC_MODE       LEDC_LOW_SPEED_MODE
#define LEDC_CHANNEL    LEDC_CHANNEL_0
#define LEDC_RESOLUTION LEDC_TIMER_10_BIT
#define LEDC_FREQ       5000

/* LVGL draw buffer: 40 lines × 240px */
#define LVGL_DRAW_BUF_LINES  40

/* ================================================================
 *  Panel handles
 * ================================================================ */
static esp_lcd_panel_io_handle_t   s_io_handle   = NULL;
static esp_lcd_panel_handle_t      s_panel       = NULL;
static esp_timer_handle_t          s_lvgl_tick_timer = NULL;

/* ================================================================
 *  Backlight PWM
 * ================================================================ */
void lcd_set_backlight(uint8_t duty)
{
    if (duty > 100) duty = 100;
    uint32_t d = (uint32_t)duty * 1023 / 100;
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, d);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL);
}

static void backlight_init(void)
{
    ledc_timer_config_t timer = {
        .speed_mode      = LEDC_MODE,
        .duty_resolution = LEDC_RESOLUTION,
        .timer_num       = LEDC_TIMER,
        .freq_hz         = LEDC_FREQ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&timer);

    ledc_channel_config_t ch = {
        .gpio_num   = PIN_LCD_BL,
        .speed_mode = LEDC_MODE,
        .channel    = LEDC_CHANNEL,
        .timer_sel  = LEDC_TIMER,
        .duty       = 1023,
        .hpoint     = 0,
        .intr_type  = LEDC_INTR_DISABLE,
        .flags      = { .output_invert = 0 },
    };
    ledc_channel_config(&ch);
}

/* ================================================================
 *  LVGL port
 * ================================================================ */
static void lvgl_flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    int w = area->x2 + 1 - area->x1;
    int h = area->y2 + 1 - area->y1;
    lv_draw_sw_rgb565_swap(px_map, w * h);
    esp_lcd_panel_draw_bitmap(s_panel, area->x1, area->y1,
                              area->x2 + 1, area->y2 + 1, px_map);
}

static bool lvgl_flush_ready_cb(esp_lcd_panel_io_handle_t io,
                                esp_lcd_panel_io_event_data_t *edata, void *user_ctx)
{
    lv_display_t *disp = (lv_display_t *)user_ctx;
    lv_display_flush_ready(disp);
    return false;
}

static void lvgl_tick_cb(void *arg)
{
    lv_tick_inc(2);
}

/* ================================================================
 *  Init
 * ================================================================ */
esp_lcd_panel_handle_t lcd_get_panel_handle(void)
{
    return s_panel;
}

bool lcd_display_init(void)
{
    /* --- Backlight --- */
    backlight_init();
    lcd_set_backlight(100);

    /* --- SPI bus --- */
    spi_bus_config_t bus_cfg = {
        .mosi_io_num     = PIN_LCD_MOSI,
        .miso_io_num     = -1,
        .sclk_io_num     = PIN_LCD_SCLK,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = LCD_WIDTH * 80 * sizeof(uint16_t),
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &bus_cfg, SPI_DMA_CH_AUTO));

    /* --- Panel IO (SPI → ST7789) --- */
    esp_lcd_panel_io_spi_config_t io_cfg = {
        .dc_gpio_num       = PIN_LCD_DC,
        .cs_gpio_num       = PIN_LCD_CS,
        .pclk_hz           = 20 * 1000 * 1000,
        .lcd_cmd_bits      = 8,
        .lcd_param_bits    = 8,
        .spi_mode          = 0,
        .trans_queue_depth = 10,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(LCD_HOST, &io_cfg, &s_io_handle));

    /* --- ST7789 panel --- */
    esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = PIN_LCD_RST,
        .rgb_ele_order  = LCD_RGB_ELEMENT_ORDER_BGR,
        .bits_per_pixel = 16,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(s_io_handle, &panel_cfg, &s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(s_panel));

    /* Row offset: ST7789 GRAM is 320px tall, panel is 280px */
    esp_lcd_panel_set_gap(s_panel, 0, 20);

    /* Inversion on */
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(s_panel, true));

    /* Display on */
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(s_panel, true));

    /* Quick white fill to avoid GRAM garbage on boot */
    {
        size_t line_sz = LCD_WIDTH * 2;
        uint8_t *line = heap_caps_malloc(line_sz, MALLOC_CAP_DMA);
        if (line) {
            memset(line, 0xFF, line_sz);
            for (int y = 0; y < LCD_HEIGHT; y++)
                esp_lcd_panel_draw_bitmap(s_panel, 0, y, LCD_WIDTH, y + 1, line);
            free(line);
        }
    }

    /* --- LVGL init --- */
    lv_init();

    lv_display_t *disp = lv_display_create(LCD_WIDTH, LCD_HEIGHT);

    size_t buf_sz = LCD_WIDTH * LVGL_DRAW_BUF_LINES * sizeof(lv_color16_t);
    void *buf1 = spi_bus_dma_memory_alloc(LCD_HOST, buf_sz, 0);
    void *buf2 = spi_bus_dma_memory_alloc(LCD_HOST, buf_sz, 0);
    assert(buf1 && buf2);

    lv_display_set_buffers(disp, buf1, buf2, buf_sz, LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_color_format(disp, LV_COLOR_FORMAT_RGB565);
    lv_display_set_flush_cb(disp, lvgl_flush_cb);

    /* Flush ready via panel IO event */
    esp_lcd_panel_io_callbacks_t cbs = {
        .on_color_trans_done = lvgl_flush_ready_cb,
    };
    ESP_ERROR_CHECK(esp_lcd_panel_io_register_event_callbacks(s_io_handle, &cbs, disp));

    /* LVGL tick timer (2ms) */
    esp_timer_create_args_t tick_args = {
        .callback = lvgl_tick_cb,
        .name = "lvgl_tick",
    };
    ESP_ERROR_CHECK(esp_timer_create(&tick_args, &s_lvgl_tick_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(s_lvgl_tick_timer, 2000));

    /* Light theme */
    lv_theme_default_init(disp, lv_palette_main(LV_PALETTE_BLUE),
                          lv_palette_main(LV_PALETTE_CYAN),
                          false, &lv_font_montserrat_14);

    ESP_LOGI(TAG, "ST7789V2 + LVGL initialized: %dx%d, SPI@20MHz",
             LCD_WIDTH, LCD_HEIGHT);
    return true;
}

/* ================================================================
 *  CST816T Touch Controller
 * ================================================================ */
#define CST816T_REG_CHIP_ID     0xA7
#define CST816T_CHIP_ID_VAL     0xB4

static int s_touch_i2c_num = 0;

bool cst816t_init(int i2c_num, gpio_num_t int_pin)
{
    s_touch_i2c_num = i2c_num;

    /* Configure interrupt pin as input with pull-up */
    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << int_pin,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&io_conf);

    uint8_t chip_id = 0;
    uint8_t reg = CST816T_REG_CHIP_ID;
    esp_err_t ret = i2c_master_write_read_device(i2c_num, CST816T_I2C_ADDR,
                                                  &reg, 1, &chip_id, 1,
                                                  pdMS_TO_TICKS(200));
    if (ret != ESP_OK || (chip_id != CST816T_CHIP_ID_VAL && chip_id != 0xB5)) {
        ESP_LOGW(TAG, "CST816T not found at 0x%02X (ret=%d, id=0x%02X)",
                 CST816T_I2C_ADDR, ret, chip_id);
        return false;
    }
    ESP_LOGI(TAG, "CST816T touch detected at 0x%02X", CST816T_I2C_ADDR);
    return true;
}

bool cst816t_read(uint16_t *x, uint16_t *y, bool *pressed)
{
    SemaphoreHandle_t mutex = qmi8658a_get_i2c_mutex();
    if (mutex) xSemaphoreTake(mutex, pdMS_TO_TICKS(100));
    uint8_t buf[6];
    uint8_t reg = 0x01;
    esp_err_t ret = i2c_master_write_read_device(s_touch_i2c_num, CST816T_I2C_ADDR,
                                                  &reg, 1, buf, 6,
                                                  pdMS_TO_TICKS(50));
    if (mutex) xSemaphoreGive(mutex);
    if (ret != ESP_OK) {
        *pressed = false;
        return false;
    }
    uint8_t fingers = buf[1] & 0x0F;
    if (fingers > 0 && x && y) {
        *x = ((uint16_t)(buf[2] & 0x0F) << 8) | buf[3];
        *y = ((uint16_t)(buf[4] & 0x0F) << 8) | buf[5];
        *pressed = true;
    } else {
        *pressed = false;
        if (x) *x = 0;
        if (y) *y = 0;
    }
    return true;
}
