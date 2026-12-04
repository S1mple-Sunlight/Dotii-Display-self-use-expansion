#include "attitude_dial.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

enum { FACE_R = 233, BANK_R = 219 };
static const float rad = 0.01745329252f;
static lv_obj_t *face;
static bool valid;
static int pitch10, roll10;
static float sine, cosine;

static lv_point_t center_of(lv_obj_t *obj)
{
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    return (lv_point_t){(a.x1 + a.x2) / 2, (a.y1 + a.y2) / 2};
}

static lv_point_precise_t point(lv_point_t center, float x, float y)
{
    return (lv_point_precise_t){center.x + lroundf(x), center.y + lroundf(y)};
}

/* Coordinates along and perpendicular to the horizon, in screen pixels. */
static lv_point_precise_t bank_point(lv_point_t center, float across, float down)
{
    return point(center, across * cosine + down * sine, down * cosine - across * sine);
}

static void stroke(lv_layer_t *layer, lv_point_precise_t a, lv_point_precise_t b,
                   uint32_t rgb, unsigned width)
{
    lv_draw_line_dsc_t d;
    lv_draw_line_dsc_init(&d);
    d.p1 = a;
    d.p2 = b;
    d.width = width;
    d.color = lv_color_hex(rgb);
    d.round_start = d.round_end = 1;
    lv_draw_line(layer, &d);
}

static void triangle(lv_layer_t *layer, lv_point_precise_t a, lv_point_precise_t b,
                     lv_point_precise_t c, uint32_t rgb)
{
    lv_draw_triangle_dsc_t d;
    lv_draw_triangle_dsc_init(&d);
    d.p[0] = a;
    d.p[1] = b;
    d.p[2] = c;
    d.color = lv_color_hex(rgb);
    lv_draw_triangle(layer, &d);
}

/* One edge of an oversized triangle is the horizon. The other two edges
   stay outside the visible circle, so there are no internal fill seams. */
static void draw_world(lv_layer_t *layer, lv_point_t center, float horizon)
{
    const uint32_t sky = 0x2489BA, ground = 0x96613F;
    lv_area_t bounds = {center.x - FACE_R, center.y - FACE_R,
                        center.x + FACE_R - 1, center.y + FACE_R - 1};
    lv_draw_rect_dsc_t fill;
    lv_draw_rect_dsc_init(&fill);
    fill.bg_color = lv_color_hex(!valid ? 0x26333D : horizon <= -FACE_R ? ground : sky);
    lv_draw_rect(layer, &fill, &bounds);
    if (valid && fabsf(horizon) < FACE_R) {
        triangle(layer, bank_point(center, -4 * FACE_R, horizon),
                 bank_point(center, 4 * FACE_R, horizon),
                 bank_point(center, 0, horizon + 8 * FACE_R), ground);
        stroke(layer, bank_point(center, -FACE_R, horizon),
               bank_point(center, FACE_R, horizon), 0xFFFFFF, 3);
    }

    /* Clip the four bounding-box corners with an opaque annulus. This also
       reproduces the hardware viewport on rectangular desktop displays. */
    enum { OUTER_R = 331 };
    lv_draw_arc_dsc_t rim;
    lv_draw_arc_dsc_init(&rim);
    rim.center = center;
    rim.radius = OUTER_R;
    rim.width = OUTER_R - FACE_R;
    rim.start_angle = 0;
    rim.end_angle = 360;
    rim.color = lv_color_black();
    lv_draw_arc(layer, &rim);
}

static void draw_face(lv_event_t *event)
{
    lv_obj_t *obj = lv_event_get_target_obj(event);
    lv_layer_t *layer = lv_event_get_layer(event);
    lv_point_t center = center_of(obj);
    ++center.x;
    ++center.y;
    float horizon = pitch10 * 0.35f;
    draw_world(layer, center, horizon);
    if (valid) {
        for (int degrees = -85; degrees <= 85; degrees += 5) {
            float y = horizon - degrees * 3.5f;
            if (degrees == 0 || fabsf(y) > 82) continue;
            int half = degrees % 10 == 0 ? 23 : 11;
            stroke(layer, bank_point(center,-half,y), bank_point(center,half,y), 0xEAF4F5, 2);
            if (degrees % 10 == 0) {
                char text[6];
                snprintf(text, sizeof(text), "%d", degrees);
                lv_point_precise_t pos = bank_point(center, 43, y);
                lv_area_t box = {pos.x-15,pos.y-8,pos.x+15,pos.y+10};
                lv_draw_label_dsc_t label;
                lv_draw_label_dsc_init(&label);
                label.text = text;
                label.text_local = 1;
                label.align = LV_TEXT_ALIGN_CENTER;
                label.font = &lv_font_montserrat_14;
                label.color = lv_color_white();
                lv_draw_label(layer, &label, &box);
            }
        }
    }
    const int wing[][2] = {{-76,0},{-34,0},{-24,9},{-13,9}};
    for (int side = -1; side <= 1; side += 2) {
        for (int pass = 0; pass < 2; ++pass) {
            for (int i = 1; i < 4; ++i) {
                stroke(layer, point(center,side*wing[i-1][0],wing[i-1][1]),
                       point(center,side*wing[i][0],wing[i][1]),
                       pass ? 0xFFCE6B : 0x292623, pass ? 3 : 7);
            }
        }
    }
    stroke(layer,point(center,-2,0),point(center,2,0),0x292623,8);
    stroke(layer,point(center,-1,0),point(center,1,0),0xFFCE6B,4);
}

static void draw_bank_scale(lv_event_t *event)
{
    lv_point_t center = center_of(lv_event_get_target_obj(event));
    lv_layer_t *layer = lv_event_get_layer(event);
    ++center.x;
    ++center.y;
    lv_draw_arc_dsc_t rail;
    lv_draw_arc_dsc_init(&rail);
    rail.center = center;
    rail.radius = BANK_R + 6;
    rail.width = 21;
    rail.start_angle = 204;
    rail.end_angle = 336;
    rail.color = lv_color_hex(0x192D3B);
    lv_draw_arc(layer, &rail);
    const int ticks[] = {-60,-45,-30,-20,-10,0,10,20,30,45,60};
    for (unsigned i = 0; i < sizeof(ticks)/sizeof(ticks[0]); ++i) {
        float x = sinf(ticks[i]*rad), y = -cosf(ticks[i]*rad);
        int length = ticks[i] % 30 == 0 ? 11 : 6;
        stroke(layer,point(center,BANK_R*x,BANK_R*y),point(center,(BANK_R-length)*x,(BANK_R-length)*y),
               ticks[i] == 0 ? 0xFFCE6B : 0xD5E3EC, 2);
    }
    if (valid && abs(roll10) <= 650) {
        triangle(layer,point(center,208*sine,-208*cosine),
                 point(center,196*sine-5*cosine,-196*cosine-5*sine),
                 point(center,196*sine+5*cosine,-196*cosine+5*sine),0xFFCE6B);
    }
}

void attitude_dial_create(lv_obj_t *screen)
{
    face = lv_obj_create(screen);
    lv_obj_remove_style_all(face);
    lv_obj_remove_flag(face, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_size(face, 2 * FACE_R, 2 * FACE_R);
    lv_obj_center(face);
    lv_obj_add_event_cb(face, draw_face, LV_EVENT_DRAW_MAIN, NULL);
    lv_obj_add_event_cb(face, draw_bank_scale, LV_EVENT_DRAW_MAIN, NULL);
}

void attitude_dial_update(const board_imu_attitude_t *angles)
{
    bool usable = angles && angles->roll_valid && isfinite(angles->pitch_deg) &&
                  isfinite(angles->roll_deg) && fabsf(angles->pitch_deg) <= 90;
    if (usable) {
        int p = lroundf(angles->pitch_deg*10), r = lroundf(angles->roll_deg*10);
        if (valid && pitch10 == p && roll10 == r) return;
        pitch10 = p;
        roll10 = r;
        sine = sinf(r*0.1f*rad);
        cosine = cosf(r*0.1f*rad);
    } else if (!valid) return;
    valid = usable;
    lv_obj_invalidate(face);
}
