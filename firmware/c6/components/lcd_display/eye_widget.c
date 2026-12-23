#include "eye_widget.h"
#include "lvgl.h"

/* Eye geometry */
#define EYE_SIZE_W   100
#define EYE_SIZE_H   120
#define IRIS_R       22
#define PUPIL_R      10
#define HIGHLIGHT_R1 4
#define HIGHLIGHT_R2 6
#define BROW_H       4

typedef struct {
    lv_obj_t *white;
    lv_obj_t *iris;
    lv_obj_t *pupil;
    lv_obj_t *hi1, *hi2;
    lv_obj_t *lid;
    lv_obj_t *brow;
    float     blink;
    float     gaze_dx, gaze_dy;
} eye_data_t;

lv_obj_t *eye_widget_create(lv_obj_t *parent, bool left_eye)
{
    lv_obj_t *container = lv_obj_create(parent);
    lv_obj_set_size(container, EYE_SIZE_W, EYE_SIZE_H);
    lv_obj_set_style_bg_opa(container, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(container, 0, 0);
    lv_obj_set_style_pad_all(container, 0, 0);
    lv_obj_set_scrollbar_mode(container, LV_SCROLLBAR_MODE_OFF);

    eye_data_t *d = lv_malloc(sizeof(eye_data_t));
    lv_memzero(d, sizeof(eye_data_t));
    lv_obj_set_user_data(container, d);

    /* Eye white — large circle */
    d->white = lv_obj_create(container);
    lv_obj_set_size(d->white, IRIS_R * 2 + 30, IRIS_R * 2 + 34);
    lv_obj_set_style_radius(d->white, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(d->white, lv_color_white(), 0);
    lv_obj_set_style_bg_opa(d->white, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(d->white, 2, 0);
    lv_obj_set_style_border_color(d->white, lv_color_hex(0x333333), 0);
    lv_obj_set_pos(d->white, (EYE_SIZE_W - (IRIS_R * 2 + 30)) / 2,
                   (EYE_SIZE_H - (IRIS_R * 2 + 34)) / 2);

    /* Iris */
    d->iris = lv_obj_create(container);
    lv_obj_set_size(d->iris, IRIS_R * 2, IRIS_R * 2);
    lv_obj_set_style_radius(d->iris, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(d->iris, lv_color_hex(0x4488FF), 0);
    lv_obj_set_style_bg_opa(d->iris, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(d->iris, 0, 0);
    lv_obj_set_pos(d->iris, EYE_SIZE_W / 2 - IRIS_R, EYE_SIZE_H / 2 - IRIS_R);

    /* Pupil */
    d->pupil = lv_obj_create(container);
    lv_obj_set_size(d->pupil, PUPIL_R * 2, PUPIL_R * 2);
    lv_obj_set_style_radius(d->pupil, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(d->pupil, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(d->pupil, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(d->pupil, 0, 0);
    lv_obj_set_pos(d->pupil, EYE_SIZE_W / 2 - PUPIL_R, EYE_SIZE_H / 2 - PUPIL_R);

    /* Highlights */
    d->hi1 = lv_obj_create(container);
    lv_obj_set_size(d->hi1, HIGHLIGHT_R1 * 2, HIGHLIGHT_R1 * 2);
    lv_obj_set_style_radius(d->hi1, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(d->hi1, lv_color_white(), 0);
    lv_obj_set_style_border_width(d->hi1, 0, 0);
    lv_obj_set_pos(d->hi1, EYE_SIZE_W / 2 + 6, EYE_SIZE_H / 2 - 10);

    d->hi2 = lv_obj_create(container);
    lv_obj_set_size(d->hi2, HIGHLIGHT_R2 * 2, HIGHLIGHT_R2 * 2);
    lv_obj_set_style_radius(d->hi2, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(d->hi2, lv_color_white(), 0);
    lv_obj_set_style_border_width(d->hi2, 0, 0);
    lv_obj_set_pos(d->hi2, EYE_SIZE_W / 2 + 3, EYE_SIZE_H / 2 - 15);

    /* Eyelid — covers top to simulate blink */
    d->lid = lv_obj_create(container);
    lv_obj_set_size(d->lid, EYE_SIZE_W + 4, 0);
    lv_obj_set_style_radius(d->lid, 0, 0);
    lv_obj_set_style_bg_color(d->lid, lv_color_white(), 0);
    lv_obj_set_style_bg_opa(d->lid, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(d->lid, 0, 0);
    lv_obj_set_pos(d->lid, -2, -2);

    /* Eyebrow — thin bar */
    d->brow = lv_obj_create(container);
    lv_obj_set_size(d->brow, EYE_SIZE_W + 20, BROW_H);
    lv_obj_set_style_radius(d->brow, 2, 0);
    lv_obj_set_style_bg_color(d->brow, lv_color_hex(0x444444), 0);
    lv_obj_set_style_border_width(d->brow, 0, 0);
    lv_obj_set_pos(d->brow, -10, -8);

    return container;
}

void eye_set_blink(lv_obj_t *eye, float amount)
{
    eye_data_t *d = lv_obj_get_user_data(eye);
    if (!d) return;
    if (amount < 0) amount = 0;
    if (amount > 1) amount = 1;
    d->blink = amount;
    int h = (int)((EYE_SIZE_H + 10) * amount);
    lv_obj_set_size(d->lid, EYE_SIZE_W + 4, h);
}

void eye_set_gaze(lv_obj_t *eye, float dx, float dy)
{
    eye_data_t *d = lv_obj_get_user_data(eye);
    if (!d) return;
    if (dx < -1) dx = -1;
    if (dx > 1)  dx = 1;
    if (dy < -1) dy = -1;
    if (dy > 1)  dy = 1;
    d->gaze_dx = dx;
    d->gaze_dy = dy;

    /* Reposition iris + pupil + highlights relative to container center */
    int ix = (int)(dx * 7);
    int iy = (int)(dy * 5);
    lv_obj_set_pos(d->iris, EYE_SIZE_W / 2 - IRIS_R + ix,
                   EYE_SIZE_H / 2 - IRIS_R + iy);
    lv_obj_set_pos(d->pupil, EYE_SIZE_W / 2 - PUPIL_R + ix + (int)(dx * 2),
                   EYE_SIZE_H / 2 - PUPIL_R + iy + (int)(dy * 2));
    lv_obj_set_pos(d->hi1, EYE_SIZE_W / 2 + 6 + ix,
                   EYE_SIZE_H / 2 - 10 + iy);
    lv_obj_set_pos(d->hi2, EYE_SIZE_W / 2 + 3 + ix,
                   EYE_SIZE_H / 2 - 15 + iy);
}

void eye_set_iris_color(lv_obj_t *eye, lv_color_t color)
{
    eye_data_t *d = lv_obj_get_user_data(eye);
    if (!d) return;
    lv_obj_set_style_bg_color(d->iris, color, 0);
}

void eye_set_brow_angle(lv_obj_t *eye, int8_t angle)
{
    eye_data_t *d = lv_obj_get_user_data(eye);
    if (!d) return;
    int y_off = angle / 4;
    lv_obj_set_pos(d->brow, -10, -8 + y_off);
}

void eye_set_pupil_scale(lv_obj_t *eye, float scale)
{
    eye_data_t *d = lv_obj_get_user_data(eye);
    if (!d) return;
    int s = (int)(PUPIL_R * 2 * scale);
    if (s < 4) s = 4;
    if (s > PUPIL_R * 4) s = PUPIL_R * 4;
    lv_obj_set_size(d->pupil, s, s);
    lv_obj_set_style_radius(d->pupil, LV_RADIUS_CIRCLE, 0);
}
