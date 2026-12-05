#include "attitude_dial.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

enum { FACE_R = 174, FACE_TOP = 32, BANK_R = 195, LADDER_EXTENT = 111 };
static const float rad = 0.01745329252f;
static lv_obj_t *face, *scale;
static bool valid;
static int pitch10, roll10;
static float sine, cosine;

static lv_point_t center_of(lv_obj_t *obj)
{
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    return (lv_point_t){a.x1 + lv_area_get_width(&a) / 2, a.y1 + lv_area_get_height(&a) / 2};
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
    enum { OUTER_R = 247 };
    lv_draw_arc_dsc_t rim;
    lv_draw_arc_dsc_init(&rim);
    rim.center = center;
    rim.radius = OUTER_R;
    rim.width = OUTER_R - FACE_R;
    rim.start_angle = 0;
    rim.end_angle = 360;
    rim.color = lv_color_black();
    lv_draw_arc(layer, &rim);
    rim.radius = FACE_R;
    rim.width = 2;
    rim.color = lv_color_hex(0x647681);
    lv_draw_arc(layer, &rim);
}

static void draw_face(lv_event_t *event)
{
    lv_obj_t *obj = lv_event_get_target_obj(event);
    lv_layer_t *layer = lv_event_get_layer(event);
    lv_point_t center = center_of(obj);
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

/* Pointer vertices are relative to the center of the moving field. */
typedef struct {
    lv_point_t tip, left, right;
    bool visible;
} bank_pointer_t;

static bank_pointer_t pointer;

static bank_pointer_t bank_pointer(void)
{
    if (!valid || abs(roll10) > 650) return (bank_pointer_t){0};
    const int tip = FACE_R + 9, base = FACE_R + 1;
    return (bank_pointer_t){
        .tip = {lroundf(tip * sine), lroundf(-tip * cosine)},
        .left = {lroundf(base * sine - 5 * cosine), lroundf(-base * cosine - 5 * sine)},
        .right = {lroundf(base * sine + 5 * cosine), lroundf(-base * cosine + 5 * sine)},
        .visible = true,
    };
}

static void invalidate_pointer(bank_pointer_t p)
{
    if (!p.visible) return;
    lv_point_t center = center_of(face);
    lv_area_t box = {
        LV_MIN3(p.tip.x, p.left.x, p.right.x), LV_MIN3(p.tip.y, p.left.y, p.right.y),
        LV_MAX3(p.tip.x, p.left.x, p.right.x), LV_MAX3(p.tip.y, p.left.y, p.right.y)
    };
    lv_area_increase(&box, 1, 1);
    lv_area_move(&box, center.x, center.y);
    lv_obj_invalidate_area(scale, &box);
}

static void draw_bank_scale(lv_event_t *event)
{
    lv_point_t center = center_of(face);
    lv_layer_t *layer = lv_event_get_layer(event);
    lv_draw_arc_dsc_t rail;
    lv_draw_arc_dsc_init(&rail);
    rail.center = center;
    rail.radius = BANK_R - 11;
    rail.width = 2;
    rail.start_angle = 205;
    rail.end_angle = 335;
    rail.color = lv_color_hex(0x566572);
    lv_draw_arc(layer, &rail);
    const int ticks[] = {-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60};
    for (unsigned i = 0; i < sizeof(ticks) / sizeof(ticks[0]); ++i) {
        float x = sinf(ticks[i] * rad), y = -cosf(ticks[i] * rad);
        int length = ticks[i] % 30 == 0 ? 12 : 6;
        stroke(layer, point(center, (BANK_R-11)*x, (BANK_R-11)*y),
               point(center, (BANK_R-11+length)*x, (BANK_R-11+length)*y),
               ticks[i] == 0 ? 0xFFCE6B : 0xD5E3EC, 2);
    }
    if (pointer.visible) {
        triangle(layer, point(center, pointer.tip.x, pointer.tip.y),
                 point(center, pointer.left.x, pointer.left.y),
                 point(center, pointer.right.x, pointer.right.y), 0xFFCE6B);
    }
}

void attitude_dial_create(lv_obj_t *screen)
{
    face = lv_obj_create(screen);
    lv_obj_remove_style_all(face);
    lv_obj_remove_flag(face, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_size(face, 2 * FACE_R, 2 * FACE_R);
    lv_obj_align(face, LV_ALIGN_TOP_MID, 0, FACE_TOP);
    lv_obj_add_event_cb(face, draw_face, LV_EVENT_DRAW_MAIN, NULL);

    scale = lv_obj_create(screen);
    lv_obj_remove_style_all(scale);
    lv_obj_remove_flag(scale, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_size(scale, 2 * BANK_R, 150);
    lv_obj_align(scale, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_add_event_cb(scale, draw_bank_scale, LV_EVENT_DRAW_MAIN, NULL);
}

/* Bound the old/new sky-ground difference without invalidating a whole screen.
   On a square tile the signed distance varies by half its size times |nx|+|ny|.
   Both frames also draw ladder labels within LADDER_EXTENT of the center. */
static void invalidate_motion(float old_sine, float old_cosine, float old_height)
{
    enum { TILE = 32 };
    const float old_margin = (fabsf(old_sine) + fabsf(old_cosine)) * (TILE / 2) + 4;
    const float margin = (fabsf(sine) + fabsf(cosine)) * (TILE / 2) + 4;
    lv_area_t bounds = {-LADDER_EXTENT, -LADDER_EXTENT, LADDER_EXTENT, LADDER_EXTENT};
    for (int y = -FACE_R; y < FACE_R; y += TILE) {
        for (int x = -FACE_R; x < FACE_R; x += TILE) {
            int cx = x + TILE / 2, cy = y + TILE / 2;
            float old_dist = cx * old_sine + cy * old_cosine - old_height;
            float dist = cx * sine + cy * cosine - pitch10 * 0.35f;
            if ((old_dist > old_margin && dist > margin) ||
                (old_dist < -old_margin && dist < -margin)) continue;
            bounds.x1 = LV_MIN(bounds.x1, x);
            bounds.y1 = LV_MIN(bounds.y1, y);
            bounds.x2 = LV_MAX(bounds.x2, LV_MIN(FACE_R-1, x + TILE-1));
            bounds.y2 = LV_MAX(bounds.y2, LV_MIN(FACE_R-1, y + TILE-1));
        }
    }
    lv_point_t center = center_of(face);
    lv_area_move(&bounds, center.x, center.y);
    lv_obj_invalidate_area(face, &bounds);
}

void attitude_dial_update(const board_imu_attitude_t *angles)
{
    bool usable = angles && angles->roll_valid && isfinite(angles->pitch_deg) &&
                  isfinite(angles->roll_deg) && fabsf(angles->pitch_deg) <= 90;
    float old_sine = sine, old_cosine = cosine, old_height = pitch10 * 0.35f;
    bool was_valid = valid;
    if (usable) {
        int p = lroundf(angles->pitch_deg * 10), r = lroundf(angles->roll_deg * 10);
        if (valid && pitch10 == p && roll10 == r) return;
        pitch10 = p;
        roll10 = r;
        sine = sinf(r * 0.1f * rad);
        cosine = cosf(r * 0.1f * rad);
    } else if (!valid) return;

    valid = usable;
    bank_pointer_t next = bank_pointer();
    if (pointer.visible != next.visible || pointer.tip.x != next.tip.x || pointer.tip.y != next.tip.y ||
        pointer.left.x != next.left.x || pointer.left.y != next.left.y ||
        pointer.right.x != next.right.x || pointer.right.y != next.right.y) {
        invalidate_pointer(pointer);
        pointer = next;
        invalidate_pointer(pointer);
    }
    if (was_valid != valid) lv_obj_invalidate(face);
    else invalidate_motion(old_sine, old_cosine, old_height);
}
