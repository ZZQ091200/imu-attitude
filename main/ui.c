#include "ui.h"
#include "config.h"
#include <math.h>
#include <stdio.h>

// Board-shaped box in body frame: x = screen width, y = screen height, z = screen normal.
#define BX 0.82f
#define BY 1.00f
#define BZ 0.16f
#define SCALE 105.0f
#define CX (LCD_H_RES / 2)
#define CY 175

static const float V[8][3] = {
    {-BX, -BY, BZ}, {BX, -BY, BZ}, {BX, BY, BZ}, {-BX, BY, BZ},       // top (screen) face
    {-BX, -BY, -BZ}, {BX, -BY, -BZ}, {BX, BY, -BZ}, {-BX, BY, -BZ},   // bottom face
};
static const uint8_t E[12][2] = {
    {0, 1}, {1, 2}, {2, 3}, {3, 0},
    {4, 5}, {5, 6}, {6, 7}, {7, 4},
    {0, 4}, {1, 5}, {2, 6}, {3, 7},
};

static lv_obj_t *s_edges[12];
static lv_point_precise_t s_pts[12][2];
static lv_obj_t *s_arrow;
static lv_point_precise_t s_arrow_pts[2];
static lv_obj_t *s_lbl_roll, *s_lbl_pitch, *s_lbl_yaw, *s_lbl_status, *s_lbl_bat, *s_lbl_msg;

static lv_obj_t *make_line(lv_obj_t *parent, lv_color_t c, int w)
{
    lv_obj_t *l = lv_line_create(parent);
    lv_obj_set_style_line_color(l, c, 0);
    lv_obj_set_style_line_width(l, w, 0);
    lv_obj_set_style_line_rounded(l, true, 0);
    lv_obj_set_pos(l, 0, 0);
    return l;
}

static lv_obj_t *make_value(lv_obj_t *parent, const char *name, int x, lv_color_t c, lv_obj_t **val)
{
    lv_obj_t *n = lv_label_create(parent);
    lv_label_set_text(n, name);
    lv_obj_set_style_text_font(n, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(n, lv_color_hex(0x8a8f98), 0);
    lv_obj_set_pos(n, x, 330);
    *val = lv_label_create(parent);
    lv_label_set_text(*val, "--");
    lv_obj_set_style_text_font(*val, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(*val, c, 0);
    lv_obj_set_pos(*val, x, 350);
    return n;
}

void ui_init(void)
{
    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
    lv_obj_set_scrollbar_mode(scr, LV_SCROLLBAR_MODE_OFF);
    lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *title = lv_label_create(scr);
    lv_label_set_text(title, "IMU ATTITUDE");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(title, lv_color_white(), 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 14);

    for (int i = 0; i < 12; i++) {
        lv_color_t c = i < 4 ? lv_color_hex(0x35d0ff) : lv_color_hex(0x5a6070);
        s_edges[i] = make_line(scr, c, i < 4 ? 4 : 2);
    }
    s_arrow = make_line(scr, lv_color_hex(0xffa53a), 4);

    make_value(scr, "ROLL", 22, lv_color_hex(0xff6b6b), &s_lbl_roll);
    make_value(scr, "PITCH", 140, lv_color_hex(0x6bff9a), &s_lbl_pitch);
    make_value(scr, "YAW", 258, lv_color_hex(0x6bb6ff), &s_lbl_yaw);

    s_lbl_status = lv_label_create(scr);
    lv_obj_set_style_text_font(s_lbl_status, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_lbl_status, lv_color_hex(0xc0c4cc), 0);
    lv_obj_set_pos(s_lbl_status, 22, 388);

    s_lbl_bat = lv_label_create(scr);
    lv_obj_set_style_text_font(s_lbl_bat, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_lbl_bat, lv_color_hex(0xc0c4cc), 0);
    lv_obj_align(s_lbl_bat, LV_ALIGN_TOP_RIGHT, -22, 388);

    s_lbl_msg = lv_label_create(scr);
    lv_label_set_text(s_lbl_msg, "");
    lv_label_set_long_mode(s_lbl_msg, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(s_lbl_msg, 320);
    lv_obj_set_style_text_align(s_lbl_msg, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(s_lbl_msg, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_lbl_msg, lv_color_hex(0xffc857), 0);
    lv_obj_align(s_lbl_msg, LV_ALIGN_BOTTOM_MID, 0, -6);
}

static void rotate(quat_t q, const float v[3], float o[3])
{
    // o = R(q) * v
    float w = q.w, x = q.x, y = q.y, z = q.z;
    o[0] = (1 - 2 * (y * y + z * z)) * v[0] + 2 * (x * y - w * z) * v[1] + 2 * (x * z + w * y) * v[2];
    o[1] = 2 * (x * y + w * z) * v[0] + (1 - 2 * (x * x + z * z)) * v[1] + 2 * (y * z - w * x) * v[2];
    o[2] = 2 * (x * z - w * y) * v[0] + 2 * (y * z + w * x) * v[1] + (1 - 2 * (x * x + y * y)) * v[2];
}

// World (Z up) -> screen: viewer in front of the device, looking slightly down.
static void project(const float w[3], lv_point_precise_t *p)
{
    const float el = 0.55f;  // ~31 deg elevation
    float ce = cosf(el), se = sinf(el);
    float sx = w[0];
    float sy = -(w[2] * ce + w[1] * se);  // up on screen = world Z (tilted view)
    p->x = CX + sx * SCALE;
    p->y = CY + sy * SCALE;
}

void ui_update(quat_t q, float roll, float pitch, float yaw, int battery, bool charging,
               bool connected, bool streaming)
{
    lv_point_precise_t P[8];
    for (int i = 0; i < 8; i++) {
        float w[3];
        rotate(q, V[i], w);
        project(w, &P[i]);
    }
    for (int i = 0; i < 12; i++) {
        s_pts[i][0] = P[E[i][0]];
        s_pts[i][1] = P[E[i][1]];
        lv_line_set_points(s_edges[i], s_pts[i], 2);
    }
    // arrow: from screen centre towards body +Y (top edge of the screen)
    const float a0[3] = {0, 0, BZ}, a1[3] = {0, BY * 0.8f, BZ};
    float w0[3], w1[3];
    rotate(q, a0, w0);
    rotate(q, a1, w1);
    project(w0, &s_arrow_pts[0]);
    project(w1, &s_arrow_pts[1]);
    lv_line_set_points(s_arrow, s_arrow_pts, 2);

    char b[48];
    snprintf(b, sizeof(b), "%+.1f", roll);  lv_label_set_text(s_lbl_roll, b);
    snprintf(b, sizeof(b), "%+.1f", pitch); lv_label_set_text(s_lbl_pitch, b);
    snprintf(b, sizeof(b), "%+.1f", yaw);   lv_label_set_text(s_lbl_yaw, b);

    lv_label_set_text(s_lbl_status, connected ? (streaming ? "BLE: streaming" : "BLE: connected")
                                              : "BLE: advertising " DEV_NAME);
    if (battery < 0) snprintf(b, sizeof(b), "BAT --");
    else snprintf(b, sizeof(b), "%sBAT %d%%", charging ? LV_SYMBOL_CHARGE " " : "", battery);
    lv_label_set_text(s_lbl_bat, b);
}

void ui_message(const char *msg)
{
    lv_label_set_text(s_lbl_msg, msg);
}
