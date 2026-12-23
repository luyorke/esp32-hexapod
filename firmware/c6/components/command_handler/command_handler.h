#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 *  Voice command handler
 *
 *  Maps natural language intent strings to cerebellum motion commands.
 *  Designed to be called from the xiaozhi-esp32 voice pipeline
 *  (MCP tool handler or custom intent dispatcher).
 * ================================================================ */

/**
 * Command categories recognized by the handler.
 */
typedef enum {
    CMD_UNKNOWN,
    CMD_MOVE_FORWARD,
    CMD_MOVE_BACKWARD,
    CMD_TURN_LEFT,
    CMD_TURN_RIGHT,
    CMD_SHIFT_LEFT,
    CMD_SHIFT_RIGHT,
    CMD_STOP,
    CMD_STANDBY,
    CMD_FASTER,
    CMD_SLOWER,
    CMD_SPEED_LEVEL,    /* numeric speed level: 0=极慢 1=慢 2=中 3=快 */
    CMD_SEQUENCE,       /* complex sequence with parameters */
    CMD_QUERY_STATUS,
} command_type_t;

/**
 * Parsed command result.
 */
typedef struct {
    command_type_t type;
    int   speed_level;      /* for CMD_SPEED_LEVEL: 0-3 */
    int   steps;            /* for CMD_SEQUENCE: step count */
    float angle;            /* for CMD_SEQUENCE: turn angle in degrees */
    char  debug_str[64];    /* human-readable description */
} command_result_t;

/**
 * Execute a command by type.
 * Returns 0 on success, negative on error.
 */
int command_handler_execute(command_result_t *cmd);

/**
 * Parse and execute a natural language command string.
 *
 * Supports Chinese and English intents:
 *   "前进", "forward"
 *   "后退", "backward"
 *   "左转", "turn left"
 *   "右转", "turn right"
 *   "停止", "stop"
 *   "加速", "faster"
 *   "减速", "slower"
 *   "前进三步", "forward 3 steps"
 *   "左转90度", "turn left 90 degrees"
 *   "状态", "status"
 *
 * @param intent   Natural language intent string (from voice pipeline)
 * @param out_cmd  Output: parsed command (may be NULL)
 * @return CMD_UNKNOWN if not recognized, otherwise the command type.
 *         The command is also executed immediately unless out_cmd is provided.
 */
command_type_t command_handler_parse(const char *intent, command_result_t *out_cmd);

#ifdef __cplusplus
}
#endif
