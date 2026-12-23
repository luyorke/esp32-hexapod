#include "cerebellum_commander.h"
#include "cerebellum_protocol.h"
#include <string.h>
#include <stdio.h>
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "commander";

static cerebellum_response_cb_t s_response_cb = NULL;
static cerebellum_status_t s_status = { .valid = false };
static int s_seq_id_counter = 0;

/* --- Static mode name lookup --- */
static const char *mode_name(cerebellum_move_mode_t m)
{
    switch (m) {
    case MOVE_STANDBY:     return "standby";
    case MOVE_FORWARD:     return "forward";
    case MOVE_FORWARDFAST: return "forwardfast";
    case MOVE_BACKWARD:    return "backward";
    case MOVE_TURNLEFT:    return "turnleft";
    case MOVE_TURNRIGHT:   return "turnright";
    case MOVE_SHIFTLEFT:   return "shiftleft";
    case MOVE_SHIFTRIGHT:  return "shiftright";
    case MOVE_CLIMB:       return "climb";
    case MOVE_ROTATEX:     return "rotatex";
    case MOVE_ROTATEY:     return "rotatey";
    case MOVE_ROTATEZ:     return "rotatez";
    case MOVE_TWIST:       return "twist";
    default:               return "standby";
    }
}

/* ================================================================
 *  JSON value extraction helpers
 *
 *  Locate a key in a JSON string and extract its value without
 *  false matches from the same substring appearing elsewhere.
 * ================================================================ */

static bool json_get_bool(const char *json, const char *key)
{
    char search[32];
    int n = snprintf(search, sizeof(search), "\"%s\":", key);
    if (n < 0 || n >= (int)sizeof(search)) return false;
    const char *p = strstr(json, search);
    if (!p) return false;
    p += n;
    while (*p == ' ' || *p == '\t') p++;
    return strncmp(p, "true", 4) == 0;
}

static int json_get_int(const char *json, const char *key)
{
    char search[32];
    int n = snprintf(search, sizeof(search), "\"%s\":", key);
    if (n < 0 || n >= (int)sizeof(search)) return 0;
    const char *p = strstr(json, search);
    if (!p) return 0;
    p += n;
    while (*p == ' ' || *p == '\t') p++;
    return atoi(p);
}

/* ================================================================
 *  Binary frame handler: parse incoming STATUS_REPORT from ESP32
 * ================================================================ */
static void on_binary_frame(uint8_t type, const uint8_t *payload, uint16_t len)
{
    if (type == BIN_TYPE_STATUS_REPORT && len >= 12) {
        s_status.timestamp_ms = payload[0] | ((uint32_t)payload[1] << 8)
                              | ((uint32_t)payload[2] << 16) | ((uint32_t)payload[3] << 24);
        s_status.battery_mv   = payload[4] | ((uint16_t)payload[5] << 8);
        s_status.movement_mode = payload[6];
        s_status.speed_percent = payload[7];
        s_status.flags         = payload[8];
        s_status.queue_depth   = payload[9];
        s_status.loop_time_us  = payload[10] | ((uint16_t)payload[11] << 8);
        s_status.valid = true;
    }
}

/* ================================================================
 *  JSON frame handler: parse responses and events from ESP32
 * ================================================================ */
static void on_json_frame(const char *json_str, size_t len)
{
    /* Update status fields from query response using key-based extraction */
    if (strstr(json_str, "\"c6_connected\"")) {
        s_status.c6_connected = json_get_bool(json_str, "c6_connected");
    }
    if (strstr(json_str, "\"imu_stream\"")) {
        s_status.imu_stream = json_get_bool(json_str, "imu_stream");
    }
    if (strstr(json_str, "\"imuStream\"")) {
        s_status.imu_stream = json_get_bool(json_str, "imuStream");
    }
    if (strstr(json_str, "\"battery\"")) {
        int bat = json_get_int(json_str, "battery");
        if (bat > 0) {
            s_status.battery_mv = (uint16_t)bat;
            s_status.valid = true;
        }
    }
    if (strstr(json_str, "\"movementMode\"")) {
        int mode = json_get_int(json_str, "movementMode");
        if (mode >= 0 && mode <= 12) {
            s_status.movement_mode = (uint8_t)mode;
            s_status.valid = true;
        }
    }

    /* Forward to app-level callback */
    if (s_response_cb) {
        s_response_cb(json_str);
    }
}

/* ================================================================
 *  Public API
 * ================================================================ */

void cerebellum_commander_init(void)
{
    cerebellum_on_json(on_json_frame);
    cerebellum_on_binary(on_binary_frame);
    ESP_LOGI(TAG, "Commander initialized");
}

void cerebellum_commander_on_response(cerebellum_response_cb_t cb)
{
    s_response_cb = cb;
}

const cerebellum_status_t *cerebellum_get_status(void)
{
    return &s_status;
}

/* --- Movement --- */

int cerebellum_cmd_standby(void)
{ return cerebellum_send_jsonf("{\"movementMode\":\"standby\"}"); }

int cerebellum_cmd_forward(void)
{ return cerebellum_send_jsonf("{\"movementMode\":\"forward\"}"); }

int cerebellum_cmd_forward_fast(void)
{ return cerebellum_send_jsonf("{\"movementMode\":\"forwardfast\"}"); }

int cerebellum_cmd_backward(void)
{ return cerebellum_send_jsonf("{\"movementMode\":\"backward\"}"); }

int cerebellum_cmd_turn_left(void)
{ return cerebellum_send_jsonf("{\"movementMode\":\"turnleft\"}"); }

int cerebellum_cmd_turn_right(void)
{ return cerebellum_send_jsonf("{\"movementMode\":\"turnright\"}"); }

int cerebellum_cmd_shift_left(void)
{ return cerebellum_send_jsonf("{\"movementMode\":\"shiftleft\"}"); }

int cerebellum_cmd_shift_right(void)
{ return cerebellum_send_jsonf("{\"movementMode\":\"shiftright\"}"); }

int cerebellum_cmd_move_by_mode(cerebellum_move_mode_t mode)
{ return cerebellum_send_jsonf("{\"movementMode\":\"%s\"}", mode_name(mode)); }

int cerebellum_cmd_stop(void)
{ return cerebellum_send_jsonf("{\"stop\":true}"); }

/* --- Speed --- */

int cerebellum_cmd_set_speed(float speed)
{
    if (speed < 0.25f) speed = 0.25f;
    if (speed > 1.0f)  speed = 1.0f;
    return cerebellum_send_jsonf("{\"speed\":%.2f}", speed);
}

int cerebellum_cmd_set_speed_level(int level)
{
    if (level < 0) level = 0;
    if (level > 3) level = 3;
    return cerebellum_send_jsonf("{\"speedLevel\":%d}", level);
}

/* --- Sequence --- */

int cerebellum_cmd_run_sequence(const cerebellum_action_t *actions, int count, int seq_id)
{
    if (!actions || count < 1 || count > 5) return -1;
    if (seq_id == 0) seq_id = ++s_seq_id_counter;

    /* Build JSON manually for flexibility */
    char buf[JSON_MAX_LEN];
    int off = snprintf(buf, sizeof(buf), "{\"sequence\":[");
    if (off < 0 || off >= sizeof(buf)) return -1;

    for (int i = 0; i < count; i++) {
        const cerebellum_action_t *a = &actions[i];
        char part[128];
        int p = snprintf(part, sizeof(part),
                         "{\"mode\":\"%s\"", a->mode);
        if (a->cycles > 0)
            p += snprintf(part + p, sizeof(part) - p, ",\"cycles\":%d", a->cycles);
        if (a->steps > 0)
            p += snprintf(part + p, sizeof(part) - p, ",\"steps\":%d", a->steps);
        if (a->distance > 0.001f)
            p += snprintf(part + p, sizeof(part) - p, ",\"distance\":%.2f", a->distance);
        if (a->angle > 0.01f)
            p += snprintf(part + p, sizeof(part) - p, ",\"angle\":%.1f", a->angle);
        if (a->speed_override > 0.001f)
            p += snprintf(part + p, sizeof(part) - p, ",\"speedOverride\":%.2f",
                          a->speed_override);
        p += snprintf(part + p, sizeof(part) - p, "}");

        if (off + p >= sizeof(buf) - 30) return -1;  /* would overflow */
        if (i > 0) buf[off++] = ',';
        memcpy(buf + off, part, p);
        off += p;
    }

    off += snprintf(buf + off, sizeof(buf) - off, "],\"sequenceId\":%d}", seq_id);
    if (off >= sizeof(buf)) return -1;

    return cerebellum_send_json(buf);
}

/* --- Query --- */

int cerebellum_cmd_query_status(void)
{
    return cerebellum_send_jsonf("{\"query\":\"status\"}");
}

/* --- IMU stream --- */

int cerebellum_cmd_imu_stream(bool enable, int rate_hz)
{
    if (enable) {
        if (rate_hz > 0) {
            return cerebellum_send_jsonf("{\"imuStream\":true,\"rateHz\":%d}", rate_hz);
        } else {
            return cerebellum_send_jsonf("{\"imuStream\":true}");
        }
    } else {
        return cerebellum_send_jsonf("{\"imuStream\":false}");
    }
}

/* --- IMU compensation --- */

int cerebellum_cmd_imu_enabled(bool enable)
{
    if (enable) {
        return cerebellum_send_jsonf("{\"imuEnabled\":true}");
    } else {
        return cerebellum_send_jsonf("{\"imuEnabled\":false}");
    }
}

/* --- IMU gain tuning --- */

int cerebellum_cmd_imu_gains(float pitch, float roll, float height, float yaw_damping)
{
    return cerebellum_send_jsonf(
        "{\"imuGains\":{\"pitch\":%.2f,\"roll\":%.2f,\"height\":%.2f,\"yawDamping\":%.2f}}",
        pitch, roll, height, yaw_damping);
}

/* --- Status report --- */

int cerebellum_cmd_status_report(bool enable, int interval_ms)
{
    if (enable) {
        return cerebellum_send_jsonf("{\"statusReport\":true,\"intervalMs\":%d}",
                                     interval_ms);
    } else {
        return cerebellum_send_jsonf("{\"statusReport\":false}");
    }
}

/* --- Clear queue --- */

int cerebellum_cmd_clear_queue(void)
{
    return cerebellum_send_jsonf("{\"clearQueue\":true}");
}

/* --- PING (binary) --- */

int cerebellum_cmd_ping(void)
{
    uint32_t now_us = (uint32_t)esp_timer_get_time();
    static uint8_t seq = 0;
    uint8_t payload[5];
    payload[0] = now_us & 0xFF;
    payload[1] = (now_us >> 8) & 0xFF;
    payload[2] = (now_us >> 16) & 0xFF;
    payload[3] = (now_us >> 24) & 0xFF;
    payload[4] = seq++;
    return cerebellum_send_binary(BIN_TYPE_PING, payload, 5);
}
