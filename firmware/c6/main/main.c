#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "nvs_flash.h"

#include "cerebellum_protocol.h"
#include "cerebellum_commander.h"
#include "qmi8658a.h"
#include "imu_ahrs.h"
#include "lcd_display.h"
#include "command_handler.h"
#include "lvgl.h"
#include "eye_widget.h"
#include <math.h>

static const char *TAG = "main";

/* ================================================================
 *  Pin configuration — ESP32-C6 NodeHexa Board
 * ================================================================ */

/* I2C bus — shared by QMI8658A IMU + CST816T touch + RTC + audio codec */
#define I2C_BUS         I2C_NUM_0
#define PIN_I2C_SCL     7
#define PIN_I2C_SDA     8

/* QMI8658A IMU — on shared I2C */
#define IMU_I2C_ADDR    QMI8658A_ADDR_0   /* 0x6A, try 0x6B if not found */
#define PIN_IMU_INT     9        /* IMU interrupt (optional) */

/* CST816T touch — on shared I2C, GPIO11 = touch interrupt */
#define PIN_TP_INT      11

/* LCD ST7789V2 SPI — pins defined in lcd_display.c:
 *   GPIO1=SCLK, GPIO2=MOSI, GPIO3=DC, GPIO4=RST, GPIO5=CS, GPIO6=BL */

/* UART0 to cerebellum ESP32 — pins defined in cerebellum_protocol.h:
 *   GPIO16=TX (C6→ESP32), GPIO17=RX (ESP32→C6)
 *   Console uses built-in USB Serial/JTAG (GPIO12/13) */

/* ================================================================
 *  Forward types for expression state machine
 *  (full definitions below, after screen UI creation)
 * ================================================================ */
typedef enum {
    EXPR_NORMAL = 0,
    EXPR_FOCUS,      /* moving (movement_mode != STANDBY) */
    EXPR_HAPPY,      /* sequence complete / touched */
    EXPR_TIRED,      /* low battery (< 6600mV, ~3.3V/cell for 2S) */
    EXPR_SURPRISED,  /* tilt warning / fall */
} expression_t;

static void expr_request(expression_t type, uint32_t duration_ms);

/* ================================================================
 *  ESP32→C6 event handler
 * ================================================================ */
static void on_cerebellum_event(const char *json_str)
{
    ESP_LOGI(TAG, "ESP32 event: %s", json_str);

    if (strstr(json_str, "\"imuStream\"")) {
        if (strstr(json_str, "\"imuStream\":true")) {
            imu_telemetry_start(false);
        } else if (strstr(json_str, "\"imuStream\":false")) {
            imu_telemetry_stop();
        }
    }

    if (strstr(json_str, "tiltWarning")) {
        ESP_LOGW(TAG, "Tilt warning from cerebellum!");
        expr_request(EXPR_SURPRISED, 2000);
    } else if (strstr(json_str, "lowBattery")) {
        ESP_LOGW(TAG, "LOW BATTERY ALERT from cerebellum!");
        /* TIRED is auto-detected by expr_get_current() via battery < 6600mV */
    } else if (strstr(json_str, "sequenceComplete")) {
        ESP_LOGI(TAG, "Sequence completed");
        expr_request(EXPR_HAPPY, 3000);
    } else if (strstr(json_str, "\"status\":\"error\"")) {
        ESP_LOGW(TAG, "Cerebellum error: %s", json_str);
        expr_request(EXPR_SURPRISED, 2000);
    }
}

/* ================================================================
 *  Multi-Screen UI: Face(default) | Dashboard(left) | AI(right)
 * ================================================================ */

static lv_obj_t *s_scr_face, *s_scr_dash, *s_scr_ai;
static lv_obj_t *s_eye_left, *s_eye_right;

/* Dashboard objects (on screen 1) */
static lv_obj_t *s_conn_led, *s_conn_label;
static lv_obj_t *s_roll_label, *s_pitch_label, *s_yaw_label;
static lv_obj_t *s_bat_label, *s_bat_bar;
static lv_obj_t *s_mode_label, *s_spd_label, *s_spd_bar;

static void create_face_screen(void)
{
    s_scr_face = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(s_scr_face, lv_color_white(), 0);
    lv_obj_set_style_bg_opa(s_scr_face, LV_OPA_COVER, 0);
    lv_obj_set_size(s_scr_face, LV_PCT(100), LV_PCT(100));

    s_eye_left  = eye_widget_create(s_scr_face, true);
    lv_obj_set_pos(s_eye_left, 10, 70);

    s_eye_right = eye_widget_create(s_scr_face, false);
    lv_obj_set_pos(s_eye_right, 130, 70);
}

static void create_dashboard_screen(void)
{
    s_scr_dash = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(s_scr_dash, lv_color_white(), 0);
    lv_obj_set_style_bg_opa(s_scr_dash, LV_OPA_COVER, 0);
    lv_obj_set_size(s_scr_dash, LV_PCT(100), LV_PCT(100));

    lv_obj_t *title = lv_label_create(s_scr_dash);
    lv_label_set_text_static(title, "NodeHexa Brain C6");
    lv_obj_set_style_bg_color(title, lv_color_hex(0x404040), 0);
    lv_obj_set_style_bg_opa(title, LV_OPA_COVER, 0);
    lv_obj_set_style_text_color(title, lv_color_hex(0x00FFFF), 0);
    lv_obj_set_style_pad_all(title, 4, 0);
    lv_obj_set_width(title, LV_PCT(100));
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 0);

    s_conn_led = lv_led_create(s_scr_dash);
    lv_obj_align(s_conn_led, LV_ALIGN_TOP_LEFT, 8, 30);
    lv_led_set_color(s_conn_led, lv_color_hex(0x00FF00));
    lv_led_off(s_conn_led);

    s_conn_label = lv_label_create(s_scr_dash);
    lv_obj_set_style_text_color(s_conn_label, lv_color_black(), 0);
    lv_obj_align(s_conn_label, LV_ALIGN_TOP_LEFT, 32, 28);

    s_roll_label = lv_label_create(s_scr_dash);
    lv_obj_set_style_text_color(s_roll_label, lv_color_black(), 0);
    lv_obj_align(s_roll_label, LV_ALIGN_TOP_LEFT, 8, 60);

    s_pitch_label = lv_label_create(s_scr_dash);
    lv_obj_set_style_text_color(s_pitch_label, lv_color_black(), 0);
    lv_obj_align(s_pitch_label, LV_ALIGN_TOP_LEFT, 8, 84);

    s_yaw_label = lv_label_create(s_scr_dash);
    lv_obj_set_style_text_color(s_yaw_label, lv_color_black(), 0);
    lv_obj_align(s_yaw_label, LV_ALIGN_TOP_LEFT, 8, 108);

    s_bat_label = lv_label_create(s_scr_dash);
    lv_obj_set_style_text_color(s_bat_label, lv_color_black(), 0);
    lv_obj_align(s_bat_label, LV_ALIGN_TOP_LEFT, 8, 140);

    s_bat_bar = lv_bar_create(s_scr_dash);
    lv_obj_set_size(s_bat_bar, 160, 10);
    lv_obj_align(s_bat_bar, LV_ALIGN_TOP_LEFT, 8, 164);

    s_mode_label = lv_label_create(s_scr_dash);
    lv_obj_set_style_text_color(s_mode_label, lv_color_black(), 0);
    lv_obj_align(s_mode_label, LV_ALIGN_TOP_LEFT, 8, 190);

    s_spd_label = lv_label_create(s_scr_dash);
    lv_obj_set_style_text_color(s_spd_label, lv_color_black(), 0);
    lv_obj_align(s_spd_label, LV_ALIGN_TOP_LEFT, 8, 216);

    s_spd_bar = lv_bar_create(s_scr_dash);
    lv_obj_set_size(s_spd_bar, 224, 10);
    lv_obj_align(s_spd_bar, LV_ALIGN_TOP_LEFT, 8, 240);

    lv_obj_t *footer = lv_label_create(s_scr_dash);
    lv_label_set_text_static(footer, "v1.0");
    lv_obj_set_style_text_color(footer, lv_color_hex(0x808080), 0);
    lv_obj_align(footer, LV_ALIGN_BOTTOM_MID, 0, -4);
}

static void create_ai_screen(void)
{
    s_scr_ai = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(s_scr_ai, lv_color_white(), 0);
    lv_obj_set_style_bg_opa(s_scr_ai, LV_OPA_COVER, 0);
    lv_obj_set_size(s_scr_ai, LV_PCT(100), LV_PCT(100));

    lv_obj_t *label = lv_label_create(s_scr_ai);
    lv_label_set_text_static(label, "AI");
    lv_obj_set_style_text_color(label, lv_color_hex(0xCCCCCC), 0);
    lv_obj_center(label);
}

/* Screen switching */
static int s_cur_screen = 0;

static void switch_to_screen(int idx)
{
    if (idx < 0) idx = 2;
    if (idx > 2) idx = 0;
    s_cur_screen = idx;

    if (idx == 0)      lv_scr_load_anim(s_scr_face, LV_SCR_LOAD_ANIM_FADE_ON, 150, 0, false);
    else if (idx == 1) lv_scr_load_anim(s_scr_dash, LV_SCR_LOAD_ANIM_FADE_ON, 150, 0, false);
    else               lv_scr_load_anim(s_scr_ai,   LV_SCR_LOAD_ANIM_FADE_ON, 150, 0, false);
}

/* Touch swipe */
static bool     s_touch_down = false;
static uint16_t s_touch_start_x = 0;
static uint16_t s_touch_last_x  = 0;

static int detect_swipe(void)
{
    uint16_t tx, ty;
    bool pressed;
    if (!cst816t_read(&tx, &ty, &pressed)) return 0;

    if (pressed) {
        s_touch_last_x = tx;
        if (!s_touch_down) {
            s_touch_down = true;
            s_touch_start_x = tx;
        }
    }
    if (!pressed && s_touch_down) {
        s_touch_down = false;
        int16_t diff = (int16_t)s_touch_last_x - (int16_t)s_touch_start_x;
        if (diff > 40)  return -1;
        if (diff < -40) return  1;
    }
    return 0;
}

typedef struct {
    expression_t type;
    uint32_t     entered_at_ms;
    uint32_t     duration_ms;  /* 0 = persistent while condition holds */
    bool         active;
} expression_state_t;

static expression_state_t s_expr = { .type = EXPR_NORMAL, .active = false };

/* Blink state */
static uint32_t s_blink_next_ms  = 5000;  /* initial delay before first blink */
static uint32_t s_blink_start_ms = 0;
static bool     s_blink_active    = false;

/* Per-expression blink timing: { interval_min_ms, interval_max_ms, close_ms, hold_ms, open_ms } */
static const struct {
    uint32_t interval_min, interval_max;
    uint32_t close_ms, hold_ms, open_ms;
} s_blink_cfg[] = {
    [EXPR_NORMAL]    = { 2000, 5000, 150, 50, 180 },
    [EXPR_FOCUS]     = { 1000, 3000, 120, 50, 150 },
    [EXPR_HAPPY]     = { 2000, 5000, 150, 50, 180 },
    [EXPR_TIRED]     = { 4000, 7000, 300, 80, 350 },
    [EXPR_SURPRISED] = {     0,    0,   0,  0,   0 },  /* no blink */
};

/* Per-expression visual params: { iris_color_hex, pupil_scale, brow_angle, lid_offset } */
static const struct {
    uint32_t iris_hex;
    float    pupil_scale;
    int8_t   brow_angle;
    float    lid_offset;
} s_expr_cfg[] = {
    [EXPR_NORMAL]    = { 0x4488FF, 1.0f,  0, 0.0f },
    [EXPR_FOCUS]     = { 0x4488FF, 0.8f, -4, 0.0f },
    [EXPR_HAPPY]     = { 0x4488FF, 1.2f, +6, 0.0f },
    [EXPR_TIRED]     = { 0xFF2222, 0.5f, -2, 0.30f },
    [EXPR_SURPRISED] = { 0x4488FF, 1.6f, +8, 0.0f },
};

/* ---- expression helpers ---- */

static int expr_priority(expression_t t)
{
    switch (t) {
    case EXPR_SURPRISED: return 1;
    case EXPR_TIRED:     return 2;
    case EXPR_HAPPY:     return 3;
    case EXPR_FOCUS:     return 4;
    default:             return 5;
    }
}

/**
 * Request an expression. Higher priority overrides lower.
 * @param duration_ms  0 = persistent while condition holds
 */
static void expr_request(expression_t type, uint32_t duration_ms)
{
    if (!s_expr.active || expr_priority(type) <= expr_priority(s_expr.type)) {
        s_expr.type          = type;
        s_expr.entered_at_ms  = lv_tick_get();
        s_expr.duration_ms   = duration_ms;
        s_expr.active        = true;

        /* Reset blink state when expression changes */
        s_blink_active = false;
        if (s_blink_cfg[type].interval_max > 0) {
            s_blink_next_ms = lv_tick_get()
                            + s_blink_cfg[type].interval_min
                            + (lv_rand(0, s_blink_cfg[type].interval_max
                                         - s_blink_cfg[type].interval_min));
        }
    }
}

/**
 * Get current expression, re-evaluating persistent conditions and
 * expiring timed expressions as needed.
 */
static expression_t expr_get_current(void)
{
    const cerebellum_status_t *st = cerebellum_get_status();
    uint16_t bat = (st->valid && st->battery_mv > 0) ? st->battery_mv : 9999;
    bool is_moving = st->valid && st->movement_mode != 0;

    if (s_expr.active) {
        if (s_expr.duration_ms > 0) {
            /* Timed expression - check expiry */
            if ((uint32_t)(lv_tick_get() - s_expr.entered_at_ms) >= s_expr.duration_ms) {
                s_expr.active = false;
            }
        } else {
            /* Persistent expression - check if condition still holds */
            if (s_expr.type == EXPR_TIRED && bat >= 6600) s_expr.active = false;
            if (s_expr.type == EXPR_FOCUS && !is_moving)  s_expr.active = false;
        }
    }

    if (s_expr.active) return s_expr.type;

    /* Fall through to auto-detect persistent conditions */
    if (bat < 6600) {
        s_expr.type          = EXPR_TIRED;
        s_expr.entered_at_ms  = lv_tick_get();
        s_expr.duration_ms   = 0;
        s_expr.active        = true;
        return EXPR_TIRED;
    }
    if (is_moving) {
        s_expr.type          = EXPR_FOCUS;
        s_expr.entered_at_ms  = lv_tick_get();
        s_expr.duration_ms   = 0;
        s_expr.active        = true;
        return EXPR_FOCUS;
    }
    return EXPR_NORMAL;
}

static void update_expression_state(void)
{
    const cerebellum_status_t *st = cerebellum_get_status();
    expression_t expr = expr_get_current();

    /* ---- Blink ---- */
    if (expr == EXPR_SURPRISED) {
        /* No blinking while surprised — eyes wide open */
        eye_set_blink(s_eye_left,  0.0f);
        eye_set_blink(s_eye_right, 0.0f);
    } else {
        uint32_t now = lv_tick_get();
        if (!s_blink_active && now >= s_blink_next_ms) {
            s_blink_active = true;
            s_blink_start_ms = now;
        }
        if (s_blink_active) {
            uint32_t elapsed = now - s_blink_start_ms;
            const uint32_t close_ms = s_blink_cfg[expr].close_ms;
            const uint32_t hold_ms  = s_blink_cfg[expr].hold_ms;
            const uint32_t open_ms  = s_blink_cfg[expr].open_ms;
            float blink_val;
            float lid = s_expr_cfg[expr].lid_offset;

            if (elapsed < close_ms) {
                blink_val = (float)elapsed / (float)close_ms;
            } else if (elapsed < close_ms + hold_ms) {
                blink_val = 1.0f;
            } else if (elapsed < close_ms + hold_ms + open_ms) {
                blink_val = 1.0f - (float)(elapsed - close_ms - hold_ms) / (float)open_ms;
            } else {
                blink_val = 0.0f;
                s_blink_active = false;
                s_blink_next_ms = now
                    + s_blink_cfg[expr].interval_min
                    + (uint32_t)lv_rand(0, (int32_t)(s_blink_cfg[expr].interval_max
                                                    - s_blink_cfg[expr].interval_min));
            }
            if (blink_val < lid) blink_val = lid;
            eye_set_blink(s_eye_left,  blink_val);
            eye_set_blink(s_eye_right, blink_val);
        } else {
            /* No blink active — apply persistent lid offset (e.g. TIRED half-close) */
            float lid = s_expr_cfg[expr].lid_offset;
            eye_set_blink(s_eye_left,  lid);
            eye_set_blink(s_eye_right, lid);
        }
    }

    /* ---- Gaze from IMU + movement direction ---- */
    float roll, pitch, yaw_rate;
    imu_telemetry_get_latest(&roll, &pitch, &yaw_rate, NULL, NULL, NULL);
    float gx = roll  / 45.0f;
    float gy = pitch / 45.0f;

    if (expr == EXPR_FOCUS && st->valid) {
        switch (st->movement_mode) {
        case 1:  /* FORWARD */
        case 2:  /* FORWARDFAST */
            gy += 0.4f; break;
        case 3:  /* BACKWARD */
            gy -= 0.3f; break;
        case 4:  /* TURNLEFT */
        case 6:  /* SHIFTLEFT */
            gx -= 0.4f; break;
        case 5:  /* TURNRIGHT */
        case 7:  /* SHIFTRIGHT */
            gx += 0.4f; break;
        case 8:  /* CLIMB */
            gy -= 0.5f; break;
        default: break;
        }
    }

    if (gx < -1.0f) gx = -1.0f;
    if (gx >  1.0f) gx =  1.0f;
    if (gy < -1.0f) gy = -1.0f;
    if (gy >  1.0f) gy =  1.0f;
    eye_set_gaze(s_eye_left,  gx, gy);
    eye_set_gaze(s_eye_right, gx, gy);

    /* ---- Iris color, pupil, brow ---- */
    lv_color_t iris = lv_color_hex(s_expr_cfg[expr].iris_hex);
    eye_set_iris_color(s_eye_left,  iris);
    eye_set_iris_color(s_eye_right, iris);
    eye_set_pupil_scale(s_eye_left,  s_expr_cfg[expr].pupil_scale);
    eye_set_pupil_scale(s_eye_right, s_expr_cfg[expr].pupil_scale);
    eye_set_brow_angle(s_eye_left,  s_expr_cfg[expr].brow_angle);
    eye_set_brow_angle(s_eye_right, s_expr_cfg[expr].brow_angle);
}

/* Dashboard data */
static void update_dashboard_data(void)
{
    const cerebellum_status_t *st = cerebellum_get_status();
    bool connected = cerebellum_is_connected();
    uint16_t bat = (st->valid && st->battery_mv > 0) ? st->battery_mv : 0;

    float roll, pitch, yaw_rate;
    imu_telemetry_get_latest(&roll, &pitch, &yaw_rate, NULL, NULL, NULL);

    char buf[32];
    if (connected) lv_led_on(s_conn_led);
    else lv_led_off(s_conn_led);
    lv_label_set_text_static(s_conn_label, connected ? "CEREB: OK" : "CEREB: NO");

    snprintf(buf, sizeof(buf), "R:%+6.1f", roll);
    lv_label_set_text(s_roll_label, buf);
    snprintf(buf, sizeof(buf), "P:%+6.1f", pitch);
    lv_label_set_text(s_pitch_label, buf);
    snprintf(buf, sizeof(buf), "Y:%+5.1f/s", yaw_rate);
    lv_label_set_text(s_yaw_label, buf);

    if (bat == 0) {
        lv_label_set_text_static(s_bat_label, "BAT: -- mV");
        lv_bar_set_value(s_bat_bar, 0, LV_ANIM_OFF);
    } else {
        snprintf(buf, sizeof(buf), "BAT: %umV", bat);
        lv_label_set_text(s_bat_label, buf);
        int32_t pct = ((int32_t)bat - 6400) * 100 / (8400 - 6400);
        if (pct < 0) pct = 0;
        if (pct > 100) pct = 100;
        lv_bar_set_value(s_bat_bar, pct, LV_ANIM_ON);
    }

    const char *mode_names[] = {
        "STANDBY","FORWARD","FWD_FAST","BACKWARD","TURN_L","TURN_R",
        "SHIFT_L","SHIFT_R","CLIMB","ROTATE_X","ROTATE_Y","ROTATE_Z","TWIST"
    };
    const char *mode = (st->valid && st->movement_mode < 13)
                       ? mode_names[st->movement_mode] : "standby";
    lv_label_set_text_fmt(s_mode_label, "MODE: %s", mode);

    uint8_t spd = st->valid ? st->speed_percent : 0;
    snprintf(buf, sizeof(buf), "SPD: %u%%", spd);
    lv_label_set_text(s_spd_label, buf);
    lv_bar_set_value(s_spd_bar, spd, LV_ANIM_ON);
}

/* Screen manager task */
static void screen_manager_task(void *arg)
{
    create_face_screen();
    create_dashboard_screen();
    create_ai_screen();
    switch_to_screen(0);

    TickType_t last_expr = xTaskGetTickCount();
    TickType_t last_dash = xTaskGetTickCount();
    static bool s_tilt_safety_active = false;

    while (1) {
        int swipe = detect_swipe();
        if (swipe != 0) {
            switch_to_screen(s_cur_screen + swipe);
        }

        if (xTaskGetTickCount() - last_expr >= pdMS_TO_TICKS(200)) {
            update_expression_state();

            /* Independent tilt safety: C6 has its own IMU — if excessive tilt is
             * detected, send STOP to C5 regardless of whether C5 has IMU enabled. */
            float roll, pitch, yaw_rate;
            imu_telemetry_get_latest(&roll, &pitch, &yaw_rate, NULL, NULL, NULL);
            const bool excessive = (fabsf(roll) > 45.0f || fabsf(pitch) > 45.0f);
            if (excessive && !s_tilt_safety_active) {
                s_tilt_safety_active = true;
                ESP_LOGW(TAG, "C6 tilt safety: roll=%.1f pitch=%.1f — sending STOP", roll, pitch);
                cerebellum_cmd_stop();
                expr_request(EXPR_SURPRISED, 3000);
            } else if (!excessive && s_tilt_safety_active) {
                s_tilt_safety_active = false;
                ESP_LOGI(TAG, "C6 tilt safety: recovered (roll=%.1f pitch=%.1f)", roll, pitch);
            }

            last_expr = xTaskGetTickCount();
        }

        if (s_cur_screen == 1 &&
            xTaskGetTickCount() - last_dash >= pdMS_TO_TICKS(500)) {
            update_dashboard_data();
            last_dash = xTaskGetTickCount();
        }

        lv_timer_handler();
        vTaskDelay(pdMS_TO_TICKS(15));
    }
}

/* ================================================================
 *  Voice demo / interaction test task
 *
 *  In production, replace with xiaozhi-esp32 voice intent callbacks.
 * ================================================================ */
#if 0
static void voice_demo_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(5000));
    ESP_LOGI(TAG, "=== Interaction demo ===");

    /* Enable IMU streaming to ESP32 */
    ESP_LOGI(TAG, "Enabling IMU stream at 50Hz...");
    cerebellum_cmd_imu_stream(true, 50);
    imu_telemetry_start(false);  /* start sending IMU_TELEMETRY binary frames */
    vTaskDelay(pdMS_TO_TICKS(300));

    /* Enable IMU compensation on C5 */
    ESP_LOGI(TAG, "Enabling IMU compensation...");
    cerebellum_cmd_imu_enabled(true);
    vTaskDelay(pdMS_TO_TICKS(300));

    /* Enable status reports at 1Hz */
    ESP_LOGI(TAG, "Enabling status reports at 1Hz...");
    cerebellum_cmd_status_report(true, 1000);
    vTaskDelay(pdMS_TO_TICKS(1000));

    /* Query status */
    ESP_LOGI(TAG, "Querying cerebellum status...");
    cerebellum_cmd_query_status();
    vTaskDelay(pdMS_TO_TICKS(500));

    /* Movement test */
    ESP_LOGI(TAG, "Command: standby");
    cerebellum_cmd_standby();
    vTaskDelay(pdMS_TO_TICKS(1000));

    ESP_LOGI(TAG, "Command: forward");
    cerebellum_cmd_forward();
    vTaskDelay(pdMS_TO_TICKS(3000));

    ESP_LOGI(TAG, "Command: stop");
    cerebellum_cmd_stop();
    vTaskDelay(pdMS_TO_TICKS(1000));

    ESP_LOGI(TAG, "Command: turn left");
    cerebellum_cmd_turn_left();
    vTaskDelay(pdMS_TO_TICKS(2000));

    ESP_LOGI(TAG, "Command: standby");
    cerebellum_cmd_standby();
    vTaskDelay(pdMS_TO_TICKS(1000));

    /* Sequence test */
    ESP_LOGI(TAG, "Sequence: forward 3 + turn right 90°");
    cerebellum_action_t actions[] = {
        { .mode = "forward",   .cycles = 3, .speed_override = 0.7f },
        { .mode = "turnright", .angle  = 90 },
    };
    cerebellum_cmd_run_sequence(actions, 2, 0);

    ESP_LOGI(TAG, "=== Demo complete ===");
    vTaskDelete(NULL);
}

/* ================================================================
 *  App main
 * ================================================================ */
#endif
void app_main(void)
{
    ESP_LOGI(TAG, "==========================================");
    ESP_LOGI(TAG, "  NodeHexa C6 Brain Firmware v1.0");
    ESP_LOGI(TAG, "  ST7789V2 LCD + QMI8658A IMU + CST816T");
    ESP_LOGI(TAG, "==========================================");

    /* Initialize NVS */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* --- Initialize LCD (SPI ST7789V2) --- */
    ESP_LOGI(TAG, "Initializing ST7789V2 LCD + LVGL...");
    lcd_display_init();
    lcd_set_backlight(100);

    /* --- Initialize I2C bus + IMU --- */
    ESP_LOGI(TAG, "Initializing I2C (SCL=GPIO%d, SDA=GPIO%d)...",
             PIN_I2C_SCL, PIN_I2C_SDA);

    if (!qmi8658a_init(I2C_BUS, IMU_I2C_ADDR, PIN_I2C_SDA, PIN_I2C_SCL)) {
        ESP_LOGW(TAG, "Retrying IMU at alternate address 0x6B...");
        if (!qmi8658a_init(I2C_BUS, QMI8658A_ADDR_1, PIN_I2C_SDA, PIN_I2C_SCL)) {
            ESP_LOGE(TAG, "IMU init FAILED — check wiring!");
        }
    }

    /* --- Initialize touch (optional, non-blocking) --- */
    if (!cst816t_init(I2C_BUS, PIN_TP_INT)) {
        ESP_LOGW(TAG, "Touch not detected — continuing without touch");
    }

    /* --- Start screen manager (touch + eyes + dashboard) ---
     * Create UI first so the robot's face is visible during the C5 sync delay below. */
    xTaskCreatePinnedToCore(screen_manager_task, "scr_mgr", 8192,
                            NULL, 2, NULL, 0);

    /* --- Initialize cerebellum protocol (UART0 @ GPIO16/17) --- */
    /* Delay UART init to allow C5 to finish setup() — without this, C6 may
     * start sending HEARTBEAT + JSON frames before C5's SerialCommandTask
     * is ready, causing C5 to parse boot-time UART garbage as commands. */
    ESP_LOGI(TAG, "Waiting for C5 to complete setup...");
    vTaskDelay(pdMS_TO_TICKS(2000));

    ESP_LOGI(TAG, "Initializing cerebellum UART protocol...");
    cerebellum_protocol_init();

    /* --- Initialize commander --- */
    cerebellum_commander_init();
    cerebellum_commander_on_response(on_cerebellum_event);

    /* IMU telemetry and compensation are both started on-demand
     * via the web UI or app — no unconditional enable at boot. */

    /* Enable status report from C5 at 1Hz — heartbeat provides
     * the connection signal, but C6 Dashboard needs the payload
     * (battery, movement mode, speed) to show real data. */
    cerebellum_cmd_status_report(true, 1000);

    /* --- Start voice demo task → replace with xiaozhi-esp32 integration --- */
    ESP_LOGI(TAG, "==========================================");
    ESP_LOGI(TAG, "  All systems initialized");
    ESP_LOGI(TAG, "  UART0 → cerebellum  (GPIO16 TX, GPIO17 RX)");
    ESP_LOGI(TAG, "  I2C0  → IMU+touch   (GPIO7 SCL, GPIO8 SDA)");
    ESP_LOGI(TAG, "  SPI2  → LCD         (GPIO1-5)");
    ESP_LOGI(TAG, "  USB   → Console     (GPIO12/13)");
    ESP_LOGI(TAG, "  Heartbeat: 1Hz  |  IMU: 50Hz");
    ESP_LOGI(TAG, "==========================================");
}
