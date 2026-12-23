#pragma once

#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

lv_obj_t *eye_widget_create(lv_obj_t *parent, bool left_eye);
void eye_set_blink(lv_obj_t *eye, float amount);
void eye_set_gaze(lv_obj_t *eye, float dx, float dy);
void eye_set_iris_color(lv_obj_t *eye, lv_color_t color);
void eye_set_brow_angle(lv_obj_t *eye, int8_t angle);
void eye_set_pupil_scale(lv_obj_t *eye, float scale);

#ifdef __cplusplus
}
#endif
