#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 *  Movement modes (per protocol.md §3.2)
 *  Supports both string and integer values
 * ================================================================ */
typedef enum {
    MOVE_STANDBY    = 0,
    MOVE_FORWARD    = 1,
    MOVE_FORWARDFAST= 2,
    MOVE_BACKWARD   = 3,
    MOVE_TURNLEFT   = 4,
    MOVE_TURNRIGHT  = 5,
    MOVE_SHIFTLEFT  = 6,
    MOVE_SHIFTRIGHT = 7,
    MOVE_CLIMB      = 8,
    MOVE_ROTATEX    = 9,
    MOVE_ROTATEY    = 10,
    MOVE_ROTATEZ    = 11,
    MOVE_TWIST      = 12,
} cerebellum_move_mode_t;

/* ================================================================
 *  Sequence action descriptor (per protocol.md §3.2)
 * ================================================================ */
typedef struct {
    char   mode[16];       /* "forward", "turnleft", etc. */
    int    cycles;          /* gait cycles (0 = unused) */
    int    steps;           /* steps (0 = unused) */
    float  distance;        /* distance in meters (0 = unused) */
    float  angle;           /* angle in degrees (0 = unused) */
    float  speed_override;  /* speed 0.25-1.0 (0 = use current) */
} cerebellum_action_t;

/* ================================================================
 *  Robot status (from STATUS_REPORT or query response)
 * ================================================================ */
typedef struct {
    uint32_t timestamp_ms;
    uint16_t battery_mv;
    uint8_t  movement_mode;
    uint8_t  speed_percent;
    uint8_t  flags;
    uint8_t  queue_depth;
    uint16_t loop_time_us;
    bool     c6_connected;
    bool     imu_stream;
    bool     valid;
} cerebellum_status_t;

/* ================================================================
 *  Callback for query responses and events
 * ================================================================ */
typedef void (*cerebellum_response_cb_t)(const char *json_str);

/* ================================================================
 *  Commander API
 * ================================================================ */

void cerebellum_commander_init(void);

/** Register callback for received ESP32→C6 JSON (responses, events) */
void cerebellum_commander_on_response(cerebellum_response_cb_t cb);

/* --- Movement --- */
int cerebellum_cmd_standby(void);
int cerebellum_cmd_forward(void);
int cerebellum_cmd_forward_fast(void);
int cerebellum_cmd_backward(void);
int cerebellum_cmd_turn_left(void);
int cerebellum_cmd_turn_right(void);
int cerebellum_cmd_shift_left(void);
int cerebellum_cmd_shift_right(void);
int cerebellum_cmd_move_by_mode(cerebellum_move_mode_t mode);
int cerebellum_cmd_stop(void);

/* --- Speed --- */
int cerebellum_cmd_set_speed(float speed);
int cerebellum_cmd_set_speed_level(int level);

/* --- Sequence --- */
int cerebellum_cmd_run_sequence(const cerebellum_action_t *actions, int count, int seq_id);

/* --- Query --- */
int cerebellum_cmd_query_status(void);

/* --- IMU stream --- */
int cerebellum_cmd_imu_stream(bool enable, int rate_hz);

/* --- IMU compensation --- */
int cerebellum_cmd_imu_enabled(bool enable);

/* --- IMU gain tuning --- */
int cerebellum_cmd_imu_gains(float pitch, float roll, float height, float yaw_damping);

/* --- Status report --- */
int cerebellum_cmd_status_report(bool enable, int interval_ms);

/* --- Clear queue --- */
int cerebellum_cmd_clear_queue(void);

/* --- PING --- */
int cerebellum_cmd_ping(void);

/**
 * Get the last known robot status (updated by STATUS_REPORT binary frames
 * and query responses).
 */
const cerebellum_status_t *cerebellum_get_status(void);

#ifdef __cplusplus
}
#endif
