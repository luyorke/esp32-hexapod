#include "command_handler.h"
#include "cerebellum_commander.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>
#include "esp_log.h"

static const char *TAG = "cmd_handler";

/* ================================================================
 *  Intent pattern matching
 * ================================================================ */

static command_type_t match_intent(const char *s, command_result_t *cmd)
{
    memset(cmd, 0, sizeof(*cmd));
    cmd->type = CMD_UNKNOWN;

    if (!s || !*s) return CMD_UNKNOWN;

    /* Forward Fast — must come BEFORE Forward check to avoid "快速前" matching "前" */
    if (strstr(s, "快速前") || strstr(s, "forwardfast") || strstr(s, "快速前进")) {
        cmd->type = CMD_MOVE_FORWARD;
        snprintf(cmd->debug_str, sizeof(cmd->debug_str), "forwardfast");
        return cmd->type;
    }

    /* Shift left — must come BEFORE Turn left to avoid "左移" matching "左" */
    if (strstr(s, "shift left") || strstr(s, "shiftleft") ||
        strstr(s, "左移") || strstr(s, "横移左")) {
        cmd->type = CMD_SHIFT_LEFT;
        snprintf(cmd->debug_str, sizeof(cmd->debug_str), "shift left");
        return cmd->type;
    }

    /* Shift right — must come BEFORE Turn right to avoid "右移" matching "右" */
    if (strstr(s, "shift right") || strstr(s, "shiftright") ||
        strstr(s, "右移") || strstr(s, "横移右")) {
        cmd->type = CMD_SHIFT_RIGHT;
        snprintf(cmd->debug_str, sizeof(cmd->debug_str), "shift right");
        return cmd->type;
    }

    /* Turn left / 左转 */
    if (strstr(s, "turn left") || strstr(s, "Turn left") ||
        strstr(s, "turnleft") || strstr(s, "左转")) {
        if (strstr(s, "90")) {
            cmd->type = CMD_SEQUENCE;
            cmd->angle = 90.0f;
            snprintf(cmd->debug_str, sizeof(cmd->debug_str), "turn left 90°");
        } else if (strstr(s, "180")) {
            cmd->type = CMD_SEQUENCE;
            cmd->angle = 180.0f;
            snprintf(cmd->debug_str, sizeof(cmd->debug_str), "turn left 180°");
        } else if (strstr(s, "45")) {
            cmd->type = CMD_SEQUENCE;
            cmd->angle = 45.0f;
            snprintf(cmd->debug_str, sizeof(cmd->debug_str), "turn left 45°");
        } else {
            cmd->type = CMD_TURN_LEFT;
            snprintf(cmd->debug_str, sizeof(cmd->debug_str), "turn left");
        }
        return cmd->type;
    }

    /* Turn right / 右转 */
    if (strstr(s, "turn right") || strstr(s, "Turn right") ||
        strstr(s, "turnright") || strstr(s, "右转")) {
        if (strstr(s, "90")) {
            cmd->type = CMD_SEQUENCE;
            cmd->angle = 90.0f;
            snprintf(cmd->debug_str, sizeof(cmd->debug_str), "turn right 90°");
        } else if (strstr(s, "180")) {
            cmd->type = CMD_SEQUENCE;
            cmd->angle = 180.0f;
            snprintf(cmd->debug_str, sizeof(cmd->debug_str), "turn right 180°");
        } else if (strstr(s, "45")) {
            cmd->type = CMD_SEQUENCE;
            cmd->angle = 45.0f;
            snprintf(cmd->debug_str, sizeof(cmd->debug_str), "turn right 45°");
        } else {
            cmd->type = CMD_TURN_RIGHT;
            snprintf(cmd->debug_str, sizeof(cmd->debug_str), "turn right");
        }
        return cmd->type;
    }

    /* Forward / 前进 */
    if (strstr(s, "forward") || strstr(s, "Forward") ||
        strstr(s, "go") || strstr(s, "Go") ||
        strstr(s, "前进") || strstr(s, "往前")) {
        if (strstr(s, "3步") || strstr(s, "三步") ||
            strstr(s, "3 steps") || strstr(s, "3 step")) {
            cmd->type = CMD_SEQUENCE;
            cmd->steps = 3;
            snprintf(cmd->debug_str, sizeof(cmd->debug_str), "forward 3 steps");
        } else if (strstr(s, "5步") || strstr(s, "五步") ||
                   strstr(s, "5 steps")) {
            cmd->type = CMD_SEQUENCE;
            cmd->steps = 5;
            snprintf(cmd->debug_str, sizeof(cmd->debug_str), "forward 5 steps");
        } else {
            cmd->type = CMD_MOVE_FORWARD;
            snprintf(cmd->debug_str, sizeof(cmd->debug_str), "forward");
        }
        return cmd->type;
    }

    /* Backward / 后退 */
    if (strstr(s, "backward") || strstr(s, "back") ||
        strstr(s, "后退") || strstr(s, "倒退")) {
        if (strstr(s, "3步") || strstr(s, "三步") || strstr(s, "3 steps")) {
            cmd->type = CMD_SEQUENCE;
            cmd->steps = 3;
            snprintf(cmd->debug_str, sizeof(cmd->debug_str), "backward 3 steps");
        } else {
            cmd->type = CMD_MOVE_BACKWARD;
            snprintf(cmd->debug_str, sizeof(cmd->debug_str), "backward");
        }
        return cmd->type;
    }

    /* Stop / 停止 */
    if (strstr(s, "stop") || strstr(s, "Stop") ||
        strstr(s, "停") || strstr(s, "halt")) {
        cmd->type = CMD_STOP;
        snprintf(cmd->debug_str, sizeof(cmd->debug_str), "stop");
        return cmd->type;
    }

    /* Standby / 待机 */
    if (strstr(s, "standby") || strstr(s, "Standby") ||
        strstr(s, "待机") || strstr(s, "休息")) {
        cmd->type = CMD_STANDBY;
        snprintf(cmd->debug_str, sizeof(cmd->debug_str), "standby");
        return cmd->type;
    }

    /* Faster / 加速 */
    if (strstr(s, "faster") || strstr(s, "加速") ||
        strstr(s, "快一点") || strstr(s, "快点")) {
        cmd->type = CMD_FASTER;
        snprintf(cmd->debug_str, sizeof(cmd->debug_str), "faster");
        return cmd->type;
    }

    /* Slower / 减速 */
    if (strstr(s, "slower") || strstr(s, "减速") ||
        strstr(s, "慢一点") || strstr(s, "慢点")) {
        cmd->type = CMD_SLOWER;
        snprintf(cmd->debug_str, sizeof(cmd->debug_str), "slower");
        return cmd->type;
    }

    /* Speed level / 速度档位 */
    if (strstr(s, "极慢") || strstr(s, "速度0")) {
        cmd->type = CMD_SPEED_LEVEL;
        cmd->speed_level = 0;
        snprintf(cmd->debug_str, sizeof(cmd->debug_str), "speed level 0 (极慢)");
        return cmd->type;
    }
    if (strstr(s, "慢速") || strstr(s, "速度1")) {
        cmd->type = CMD_SPEED_LEVEL;
        cmd->speed_level = 1;
        snprintf(cmd->debug_str, sizeof(cmd->debug_str), "speed level 1 (慢)");
        return cmd->type;
    }
    if (strstr(s, "中速") || strstr(s, "速度2")) {
        cmd->type = CMD_SPEED_LEVEL;
        cmd->speed_level = 2;
        snprintf(cmd->debug_str, sizeof(cmd->debug_str), "speed level 2 (中)");
        return cmd->type;
    }
    if (strstr(s, "快速") || strstr(s, "全速") || strstr(s, "速度3")) {
        cmd->type = CMD_SPEED_LEVEL;
        cmd->speed_level = 3;
        snprintf(cmd->debug_str, sizeof(cmd->debug_str), "speed level 3 (快)");
        return cmd->type;
    }

    /* Query status / 查询状态 */
    if (strstr(s, "status") || strstr(s, "Status") ||
        strstr(s, "query") || strstr(s, "状态") ||
        strstr(s, "检查") || strstr(s, "查询")) {
        cmd->type = CMD_QUERY_STATUS;
        snprintf(cmd->debug_str, sizeof(cmd->debug_str), "query status");
        return cmd->type;
    }

    return CMD_UNKNOWN;
}

/* ================================================================
 *  Command execution
 * ================================================================ */

int command_handler_execute(command_result_t *cmd)
{
    if (!cmd) return -1;

    switch (cmd->type) {
    case CMD_MOVE_FORWARD: {
        /* Check if it's actually "forwardfast" from the debug string */
        if (strstr(cmd->debug_str, "forwardfast")) {
            return cerebellum_cmd_forward_fast();
        }
        return cerebellum_cmd_forward();
    }
    case CMD_MOVE_BACKWARD:
        return cerebellum_cmd_backward();
    case CMD_TURN_LEFT:
        return cerebellum_cmd_turn_left();
    case CMD_TURN_RIGHT:
        return cerebellum_cmd_turn_right();
    case CMD_SHIFT_LEFT:
        return cerebellum_cmd_shift_left();
    case CMD_SHIFT_RIGHT:
        return cerebellum_cmd_shift_right();
    case CMD_STOP:
        return cerebellum_cmd_stop();
    case CMD_STANDBY:
        return cerebellum_cmd_standby();
    case CMD_FASTER: {
        /* Bump up speed - implementation dependent on current state */
        const cerebellum_status_t *st = cerebellum_get_status();
        float current = (st->valid && st->speed_percent > 0)
                        ? st->speed_percent / 100.0f : 0.5f;
        float new_speed = current + 0.25f;
        if (new_speed > 1.0f) new_speed = 1.0f;
        ESP_LOGI(TAG, "Speed: %.2f → %.2f", current, new_speed);
        return cerebellum_cmd_set_speed(new_speed);
    }
    case CMD_SLOWER: {
        const cerebellum_status_t *st = cerebellum_get_status();
        float current = (st->valid && st->speed_percent > 0)
                        ? st->speed_percent / 100.0f : 0.5f;
        float new_speed = current - 0.25f;
        if (new_speed < 0.25f) new_speed = 0.25f;
        ESP_LOGI(TAG, "Speed: %.2f → %.2f", current, new_speed);
        return cerebellum_cmd_set_speed(new_speed);
    }
    case CMD_SPEED_LEVEL:
        return cerebellum_cmd_set_speed_level(cmd->speed_level);
    case CMD_SEQUENCE: {
        /* Build a simple sequence */
        cerebellum_action_t actions[2];
        int count = 0;

        if (cmd->steps > 0) {
            /* Determine direction from debug string */
            if (strstr(cmd->debug_str, "backward")) {
                strcpy(actions[0].mode, "backward");
            } else {
                strcpy(actions[0].mode, "forward");
            }
            actions[0].cycles = cmd->steps;
            actions[0].steps = 0;
            actions[0].distance = 0;
            actions[0].angle = 0;
            actions[0].speed_override = 0;
            count = 1;
        } else if (cmd->angle > 0.1f) {
            if (strstr(cmd->debug_str, "left")) {
                strcpy(actions[0].mode, "turnleft");
            } else {
                strcpy(actions[0].mode, "turnright");
            }
            actions[0].cycles = 0;
            actions[0].steps = 0;
            actions[0].distance = 0;
            actions[0].angle = cmd->angle;
            actions[0].speed_override = 0;
            count = 1;
        }

        if (count > 0) {
            return cerebellum_cmd_run_sequence(actions, count, 0);
        }
        return -1;
    }
    case CMD_QUERY_STATUS:
        return cerebellum_cmd_query_status();
    default:
        return -1;
    }
}

/* ================================================================
 *  Parse + Execute
 * ================================================================ */

command_type_t command_handler_parse(const char *intent, command_result_t *out_cmd)
{
    command_result_t local_cmd;
    command_result_t *cmd = out_cmd ? out_cmd : &local_cmd;

    command_type_t type = match_intent(intent, cmd);

    if (type != CMD_UNKNOWN) {
        ESP_LOGI(TAG, "Intent: \"%s\" → %s", intent, cmd->debug_str);
        command_handler_execute(cmd);
    } else {
        ESP_LOGD(TAG, "Unrecognized intent: \"%s\"", intent);
    }

    return type;
}
