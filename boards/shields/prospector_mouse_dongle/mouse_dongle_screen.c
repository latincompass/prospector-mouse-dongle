/*
 * Mouse Dongle Screen - graphical ZMK mouse button display for Prospector
 *
 * Copyright (c) 2026
 * SPDX-License-Identifier: MIT
 *
 * Runs on the split CENTRAL (the dongle). Button state is tracked by directly
 * subscribing to the Zephyr input events emitted by the &mkp behaviour, so the
 * display never depends on the lifetime of the HID report (which is cleared
 * after every send). The live HID report is OR-ed in as a fallback.
 *
 *   &mkp LCLK/MCLK/RCLK/MB4/MB5 -> INPUT_BTN_0..4 -> this widget + HID report
 *
 * VISUAL REDESIGN (2026-12-21):
 *   Information-tiered "tech" layout inspired by the KUIKEY42 reference screen:
 *     tier 1 (top)    : device name + connection status + battery readout
 *     tier 2 (middle) : top-down mouse outline - L/R plates, wheel, 2 side keys
 *     tier 3 (bottom) : active layer number + 0-6 layer strip + battery bar
 *   Blue/white/green palette matched to the KUIKEY42 reference screen
 *   (deep blue-black ground, white name, blue L, green R, cyan wheel/highlight).
 *   All input/sleep/HID behaviour is UNCHANGED - only drawing + animation.
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/input/input.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <lvgl.h>
#include <zmk/display.h>
#include <zmk/display/status_screen.h>
#include <zmk/hid.h>
#include <zmk/keymap.h>
#include <zmk/battery.h>
#include <zmk/ble.h>
#if IS_ENABLED(CONFIG_USB_DEVICE_STACK)
#include <zmk/usb.h>
#endif
#include <string.h>
#include <stdio.h>

LOG_MODULE_REGISTER(mouse_dongle_screen, LOG_LEVEL_INF);

/* ---- Button bit definitions (match INPUT_BTN_0+n and pointing.h) --------- */
#define MDB_LEFT   BIT(0)  /* MB1 / LCLK / INPUT_BTN_0 */
#define MDB_RIGHT  BIT(1)  /* MB2 / RCLK / INPUT_BTN_1 */
#define MDB_MIDDLE BIT(2)  /* MB3 / MCLK / INPUT_BTN_2 */
#define MDB_BACK   BIT(3)  /* MB4 / back  / INPUT_BTN_3 */
#define MDB_FORWARD BIT(4) /* MB5 / fwd   / INPUT_BTN_4 */

/* Refresh period for label/connection fields. Buttons update via event. */
#define MOUSE_POLL_MS 50

/* ---- Event-driven button bitmap ----------------------------------------- */
/* Written from the input work queue, read from the LVGL thread. atomic keeps
 * the 32-bit bitmap transfer clean across the two threads. */
static atomic_t g_button_bits = ATOMIC_INIT(0);

/* Scroll-wheel feedback, written from the input callback, read by the LVGL
 * timer. g_wheel_delta accumulates signed ticks; g_wheel_time is the 32-bit
 * uptime of the last wheel event (0 = never). */
static atomic_t g_wheel_delta = ATOMIC_INIT(0);
static atomic_t g_wheel_time = ATOMIC_INIT(0);
#define WHEEL_ACTIVE_MS 400

/* ---- Screen sleep: draw a full black veil after inactivity ---------------
 * We deliberately do NOT touch the PWM backlight here. The backlight stays on
 * at its boot brightness (set by backlight_init.c); sleep is purely a LVGL
 * black overlay on top of the screen. This is safe across reboots - there is
 * no LED duty state that can survive a reset stuck at "off" (which previously
 * left the screen dark even after re-plugging USB). */
#define SLEEP_IDLE_MS (5 * 60 * 1000) /* 5 minutes of no mouse activity */

/* g_last_activity = 32-bit uptime of the last real mouse event (0 = never).
 * g_sleeping = 1 once the black veil is shown. Both are written from the
 * input callback / LVGL timer and read across threads, so use atomics. */
static atomic_t g_last_activity = ATOMIC_INIT(0);
static atomic_t g_sleeping = ATOMIC_INIT(0);
static lv_obj_t *sleep_veil; /* full-screen black overlay, hidden when awake */

static void mouse_input_cb(struct input_event *evt, void *user_data)
{
    ARG_UNUSED(user_data);

    /* ---- Sleep / wake ----------------------------------------------------
     * Any real mouse activity keeps the display awake, and wakes it from
     * sleep. Activity = a mouse button, the wheel, or pointer motion (X/Y).
     * Ignore the synthetic events our own widget never cares about. */
    bool activity = false;
    if (evt->type == INPUT_EV_KEY &&
        evt->code >= INPUT_BTN_0 && evt->code <= INPUT_BTN_4) {
        activity = true;
    } else if (evt->type == INPUT_EV_REL &&
               (evt->code == INPUT_REL_WHEEL || evt->code == INPUT_REL_HWHEEL ||
                evt->code == INPUT_REL_X || evt->code == INPUT_REL_Y)) {
        activity = true;
    }
    if (activity) {
        atomic_set(&g_last_activity, (atomic_val_t)k_uptime_get_32());
        if (atomic_get(&g_sleeping)) {
            /* Wake: only clear the flag here. The LVGL timer (next poll)
             * hides the veil on the display thread - LVGL objects must not
             * be touched from the input work-queue thread. */
            atomic_set(&g_sleeping, 0);
        }
    }

    /* Wheel scrolling: INPUT_REL_WHEEL / INPUT_REL_HWHEEL are emitted by the
     * &ec_s input-two-axis behaviour on the central. Accumulate for the
     * on-screen rolling animation. Clamp so the label stays short. */
    if (evt->type == INPUT_EV_REL &&
        (evt->code == INPUT_REL_WHEEL || evt->code == INPUT_REL_HWHEEL) &&
        evt->value != 0) {
        atomic_val_t d = atomic_get(&g_wheel_delta) + evt->value;
        if (d > 99) {
            d = 99;
        }
        if (d < -99) {
            d = -99;
        }
        atomic_set(&g_wheel_delta, d);
        atomic_set(&g_wheel_time, (atomic_val_t)k_uptime_get_32());
        return;
    }

    /* Mouse buttons arrive as KEY events in the INPUT_BTN_0..4 range. */
    if (evt->type != INPUT_EV_KEY) {
        return;
    }
    if (evt->code < INPUT_BTN_0 || evt->code > INPUT_BTN_4) {
        return;
    }

    uint32_t bit = BIT(evt->code - INPUT_BTN_0);
    if (evt->value) {
        atomic_or(&g_button_bits, bit);
    } else {
        atomic_and(&g_button_bits, ~bit);
    }
}

/* dev == NULL -> receive events from ALL input devices, including the &mkp
 * behaviour device on the central. This is the primary, zero-latency path. */
INPUT_CALLBACK_DEFINE(NULL, mouse_input_cb, NULL);

/* ---- Static text buffers: avoid LVGL heap churn -------------------------- */
static char stbuf_name[32] = "HASUobs";
static char stbuf_layer[24] = "L0";
static char stbuf_status[40] = "Waiting for mouse...";
static char stbuf_wheel[16] = "";

/* ---- LVGL objects -------------------------------------------------------- */
static lv_obj_t *screen;
static lv_obj_t *lbl_name;
static lv_obj_t *lbl_status;
static lv_obj_t *lbl_layer;

static lv_obj_t *mouse_body;
static lv_obj_t *btn_left;
static lv_obj_t *btn_right;
static lv_obj_t *btn_middle;
static lv_obj_t *btn_back;
static lv_obj_t *btn_forward;
static lv_obj_t *wheel_tick_up;   /* chevron above wheel, lights on scroll up */
static lv_obj_t *wheel_tick_down; /* chevron below wheel, lights on scroll down */
static lv_obj_t *wheel_inner;     /* the moving wheel treads */
static lv_obj_t *lbl_wheel;       /* scroll direction + tick count */

static lv_obj_t *batt_bar;        /* battery bar background */
static lv_obj_t *batt_bar_fill;   /* battery bar fill (width tracks SoC) */
static lv_obj_t *layer_digits[7]; /* 0..6 layer strip */

/* ---- Colours: blue/white/green, matched to the KUIKEY42 reference screen - */
/* Sampled from the reference photo: deep blue-black ground, white device name,
 * blue numerals, cyan highlight on the active layer, green status/battery.   */
#define C_BG         lv_color_hex(0x000C18)   /* deep blue-black background */
#define C_PANEL      lv_color_hex(0x0A1A2C)   /* mouse body - deep navy */
#define C_BORDER     lv_color_hex(0x1E3A5A)   /* body outline - steel blue */

/* Left = BLUE, Right = GREEN, wheel = CYAN (reference palette).
 * Idle stays visibly tinted; pressed goes bright with a white outline so
 * state is unmistakable on the small round LCD. */
#define C_LEFT_IDLE  lv_color_hex(0x1E5AA8)   /* reference blue   */
#define C_LEFT_ON    lv_color_hex(0x5BB8F5)   /* bright blue      */
#define C_RIGHT_IDLE lv_color_hex(0x2E7D32)   /* reference green  */
#define C_RIGHT_ON   lv_color_hex(0x7FC24A)   /* bright green     */
#define C_MID_IDLE   lv_color_hex(0x2A6E82)   /* teal-grey        */
#define C_MID_ON     lv_color_hex(0xA0F0F0)   /* bright cyan (ref)*/
#define C_SIDE_IDLE  lv_color_hex(0x3A5A80)   /* steel blue       */
#define C_SIDE_ON    lv_color_hex(0x90B0E0)   /* light blue       */

#define C_TEXT       lv_color_hex(0xF0F0F0)   /* white (reference)*/
#define C_MUTED      lv_color_hex(0x2E4A6A)   /* muted blue       */
#define C_ACCENT     lv_color_hex(0xA0F0F0)   /* cyan accent (ref)*/
#define C_GOOD       lv_color_hex(0x7FC24A)   /* green status (ref)*/

/* Helper: style a button plate with distinct idle/on colours. */
static void style_plate(lv_obj_t *obj, lv_color_t idle, lv_color_t on)
{
    lv_obj_set_style_bg_color(obj, idle, LV_STATE_DEFAULT);
    lv_obj_set_style_bg_color(obj, on, LV_STATE_CHECKED);
    lv_obj_set_style_bg_opa(obj, LV_OPA_COVER, LV_STATE_DEFAULT);
    lv_obj_set_style_radius(obj, 8, LV_STATE_DEFAULT);
    lv_obj_set_style_border_width(obj, 0, LV_STATE_DEFAULT);
    /* White outline when pressed makes the state pop. */
    lv_obj_set_style_border_width(obj, 3, LV_STATE_CHECKED);
    lv_obj_set_style_border_color(obj, C_TEXT, LV_STATE_CHECKED);
    lv_obj_set_style_pad_all(obj, 0, LV_STATE_DEFAULT);
    lv_obj_clear_flag(obj, LV_OBJ_FLAG_SCROLLABLE);
}

static void style_button_label(lv_obj_t *label, lv_color_t color)
{
    lv_obj_set_style_text_color(label, color, LV_STATE_DEFAULT);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_16, LV_STATE_DEFAULT);
    lv_obj_center(label);
}

/* ---- Build the mouse graphic --------------------------------------------- */
static void create_mouse_graphic(void)
{
    /* Body: rounded vertical oval, split visually into two click plates. */
    mouse_body = lv_obj_create(screen);
    lv_obj_set_size(mouse_body, 118, 110);
    lv_obj_align(mouse_body, LV_ALIGN_CENTER, 0, -8);
    lv_obj_set_style_bg_color(mouse_body, C_PANEL, LV_STATE_DEFAULT);
    lv_obj_set_style_bg_opa(mouse_body, LV_OPA_COVER, LV_STATE_DEFAULT);
    lv_obj_set_style_radius(mouse_body, 52, LV_STATE_DEFAULT);
    lv_obj_set_style_border_width(mouse_body, 2, LV_STATE_DEFAULT);
    lv_obj_set_style_border_color(mouse_body, C_BORDER, LV_STATE_DEFAULT);
    lv_obj_clear_flag(mouse_body, LV_OBJ_FLAG_SCROLLABLE);

    /* Left click plate - CYAN */
    btn_left = lv_obj_create(mouse_body);
    lv_obj_set_size(btn_left, 54, 50);
    lv_obj_align(btn_left, LV_ALIGN_TOP_LEFT, 4, 4);
    style_plate(btn_left, C_LEFT_IDLE, C_LEFT_ON);

    lv_obj_t *lbl_left = lv_label_create(btn_left);
    lv_label_set_text(lbl_left, "L");
    style_button_label(lbl_left, C_TEXT);

    /* Right click plate - GREEN */
    btn_right = lv_obj_create(mouse_body);
    lv_obj_set_size(btn_right, 54, 50);
    lv_obj_align(btn_right, LV_ALIGN_TOP_RIGHT, -4, 4);
    style_plate(btn_right, C_RIGHT_IDLE, C_RIGHT_ON);

    lv_obj_t *lbl_right = lv_label_create(btn_right);
    lv_label_set_text(lbl_right, "R");
    style_button_label(lbl_right, C_TEXT);

    /* Scroll wheel between the two plates - TEAL.
     * btn_middle doubles as the middle-click target and the wheel track;
     * wheel_inner slides up/down inside it to animate scrolling. */
    btn_middle = lv_obj_create(mouse_body);
    lv_obj_set_size(btn_middle, 14, 34);
    lv_obj_align(btn_middle, LV_ALIGN_TOP_MID, 0, 10);
    style_plate(btn_middle, C_MID_IDLE, C_MID_ON);
    lv_obj_set_style_radius(btn_middle, 7, LV_STATE_DEFAULT);
    lv_obj_set_style_pad_all(btn_middle, 0, LV_STATE_DEFAULT);

    wheel_inner = lv_obj_create(btn_middle);
    lv_obj_set_size(wheel_inner, 8, 11);
    lv_obj_align(wheel_inner, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(wheel_inner, C_MID_ON, LV_STATE_DEFAULT);
    lv_obj_set_style_bg_opa(wheel_inner, LV_OPA_COVER, LV_STATE_DEFAULT);
    lv_obj_set_style_radius(wheel_inner, 4, LV_STATE_DEFAULT);
    lv_obj_set_style_border_width(wheel_inner, 0, LV_STATE_DEFAULT);
    lv_obj_clear_flag(wheel_inner, LV_OBJ_FLAG_SCROLLABLE);

    /* Direction chevrons above/below the wheel (ASCII-safe glyphs). */
    wheel_tick_up = lv_label_create(mouse_body);
    lv_label_set_text_static(wheel_tick_up, "^");
    lv_obj_set_style_text_font(wheel_tick_up, &lv_font_montserrat_16, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(wheel_tick_up, C_MID_IDLE, LV_STATE_DEFAULT);
    lv_obj_align(wheel_tick_up, LV_ALIGN_TOP_MID, 0, -2);

    wheel_tick_down = lv_label_create(mouse_body);
    lv_label_set_text_static(wheel_tick_down, "v");
    lv_obj_set_style_text_font(wheel_tick_down, &lv_font_montserrat_16, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(wheel_tick_down, C_MID_IDLE, LV_STATE_DEFAULT);
    lv_obj_align(wheel_tick_down, LV_ALIGN_TOP_MID, 0, 45);

    /* Scroll amount / direction readout, sits just below the wheel. */
    lbl_wheel = lv_label_create(mouse_body);
    lv_label_set_text_static(lbl_wheel, "");
    lv_obj_set_style_text_font(lbl_wheel, &lv_font_montserrat_12, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(lbl_wheel, C_MID_ON, LV_STATE_DEFAULT);
    lv_obj_align(lbl_wheel, LV_ALIGN_TOP_MID, 0, 60);

    /* Side buttons: MB4 back (upper), MB5 forward (lower) on the left edge - STEEL */
    btn_back = lv_obj_create(mouse_body);
    lv_obj_set_size(btn_back, 16, 26);
    lv_obj_align(btn_back, LV_ALIGN_LEFT_MID, -6, -30);
    style_plate(btn_back, C_SIDE_IDLE, C_SIDE_ON);
    lv_obj_t *lbl_back = lv_label_create(btn_back);
    lv_label_set_text(lbl_back, "4");
    style_button_label(lbl_back, C_TEXT);
    lv_obj_set_style_text_font(lbl_back, &lv_font_montserrat_12, LV_STATE_DEFAULT);

    btn_forward = lv_obj_create(mouse_body);
    lv_obj_set_size(btn_forward, 16, 26);
    lv_obj_align(btn_forward, LV_ALIGN_LEFT_MID, -6, 4);
    style_plate(btn_forward, C_SIDE_IDLE, C_SIDE_ON);
    lv_obj_t *lbl_forward = lv_label_create(btn_forward);
    lv_label_set_text(lbl_forward, "5");
    style_button_label(lbl_forward, C_TEXT);
    lv_obj_set_style_text_font(lbl_forward, &lv_font_montserrat_12, LV_STATE_DEFAULT);
}

/* ---- Tier 3: layer strip + battery bar ----------------------------------- */
static void create_bottom_tier(void)
{
    /* Active layer number (large, cyan) - inside the mouse body, lower half,
     * so the round LCD's clipped bottom edge leaves it fully visible. */
    lbl_layer = lv_label_create(mouse_body);
    lv_label_set_text_static(lbl_layer, stbuf_layer);
    lv_obj_set_style_text_font(lbl_layer, &lv_font_montserrat_16, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(lbl_layer, C_ACCENT, LV_STATE_DEFAULT);
    lv_obj_align(lbl_layer, LV_ALIGN_BOTTOM_MID, 0, -4);

    /* 0..6 layer strip, evenly spaced around centre */
    for (int i = 0; i < 7; i++) {
        layer_digits[i] = lv_label_create(screen);
        /* set_text (not _static): t is a stack buffer, LVGL must copy it. */
        char t[2] = {(char)('0' + i), '\0'};
        lv_label_set_text(layer_digits[i], t);
        lv_obj_set_style_text_font(layer_digits[i], &lv_font_montserrat_12, LV_STATE_DEFAULT);
        lv_obj_set_style_text_color(layer_digits[i], C_MUTED, LV_STATE_DEFAULT);
        lv_obj_align(layer_digits[i], LV_ALIGN_BOTTOM_MID, (i - 3) * 20, -20);
    }

    /* Battery bar: background + fill, fill width tracks SoC. */
    batt_bar = lv_obj_create(screen);
    lv_obj_set_size(batt_bar, 150, 8);
    lv_obj_align(batt_bar, LV_ALIGN_BOTTOM_MID, 0, -4);
    lv_obj_set_style_bg_color(batt_bar, C_BORDER, LV_STATE_DEFAULT);
    lv_obj_set_style_bg_opa(batt_bar, LV_OPA_COVER, LV_STATE_DEFAULT);
    lv_obj_set_style_radius(batt_bar, 4, LV_STATE_DEFAULT);
    lv_obj_set_style_border_width(batt_bar, 0, LV_STATE_DEFAULT);
    lv_obj_set_style_pad_all(batt_bar, 0, LV_STATE_DEFAULT);
    lv_obj_clear_flag(batt_bar, LV_OBJ_FLAG_SCROLLABLE);

    batt_bar_fill = lv_obj_create(batt_bar);
    lv_obj_set_size(batt_bar_fill, 0, 8);
    lv_obj_align(batt_bar_fill, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_style_bg_color(batt_bar_fill, C_GOOD, LV_STATE_DEFAULT);
    lv_obj_set_style_bg_opa(batt_bar_fill, LV_OPA_COVER, LV_STATE_DEFAULT);
    lv_obj_set_style_radius(batt_bar_fill, 4, LV_STATE_DEFAULT);
    lv_obj_set_style_border_width(batt_bar_fill, 0, LV_STATE_DEFAULT);
    lv_obj_set_style_pad_all(batt_bar_fill, 0, LV_STATE_DEFAULT);
    lv_obj_clear_flag(batt_bar_fill, LV_OBJ_FLAG_SCROLLABLE);
}

/* ---- Poll: combine event bitmap + HID report, update widgets ------------- */
static void mouse_poll_cb(lv_timer_t *timer)
{
    ARG_UNUSED(timer);

    /* ---- Sleep: black veil after 5 min of no activity -------------------
     * Wake-up is handled in mouse_input_cb (clears g_sleeping); this LVGL
     * thread then hides the veil and resumes painting. The backlight is never
     * touched, so a reboot always comes back with a visible screen. */
    uint32_t last_act = (uint32_t)atomic_get(&g_last_activity);
    uint32_t now = k_uptime_get_32();
    bool sleeping = atomic_get(&g_sleeping) != 0;

    if (!sleeping && last_act != 0 &&
        (now - last_act) >= SLEEP_IDLE_MS) {
        atomic_set(&g_sleeping, 1);
        sleeping = true;
        /* Snap the wheel animation home before blanking so the frozen frame
         * never shows a stuck offset when the screen is later woken. */
        if (wheel_inner) {
            lv_obj_align(wheel_inner, LV_ALIGN_CENTER, 0, 0);
        }
        atomic_set(&g_wheel_time, 0);
        atomic_set(&g_wheel_delta, 0);
        LOG_INF("Screen sleep: veil after %u ms idle", (now - last_act));
    }

    if (sleep_veil) {
        if (sleeping) {
            lv_obj_clear_flag(sleep_veil, LV_OBJ_FLAG_HIDDEN); /* show veil */
            lv_obj_move_foreground(sleep_veil);                /* on top */
        } else {
            lv_obj_add_flag(sleep_veil, LV_OBJ_FLAG_HIDDEN);   /* hide veil */
        }
    }
    if (sleeping) {
        return; /* asleep: nothing else to repaint */
    }

    uint32_t buttons = atomic_get(&g_button_bits);

    /* Fallback: OR in the live HID report in case input events were missed. */
    if (IS_ENABLED(CONFIG_ZMK_POINTING)) {
        struct zmk_hid_mouse_report *report = zmk_hid_get_mouse_report();
        if (report != NULL) {
            buttons |= report->body.buttons;
        }
    }

    if (btn_left) {
        if (buttons & MDB_LEFT) lv_obj_add_state(btn_left, LV_STATE_CHECKED);
        else lv_obj_clear_state(btn_left, LV_STATE_CHECKED);
    }
    if (btn_right) {
        if (buttons & MDB_RIGHT) lv_obj_add_state(btn_right, LV_STATE_CHECKED);
        else lv_obj_clear_state(btn_right, LV_STATE_CHECKED);
    }
    if (btn_middle) {
        if (buttons & MDB_MIDDLE) lv_obj_add_state(btn_middle, LV_STATE_CHECKED);
        else lv_obj_clear_state(btn_middle, LV_STATE_CHECKED);
    }
    if (btn_back) {
        if (buttons & MDB_BACK) lv_obj_add_state(btn_back, LV_STATE_CHECKED);
        else lv_obj_clear_state(btn_back, LV_STATE_CHECKED);
    }
    if (btn_forward) {
        if (buttons & MDB_FORWARD) lv_obj_add_state(btn_forward, LV_STATE_CHECKED);
        else lv_obj_clear_state(btn_forward, LV_STATE_CHECKED);
    }

    /* ---- Scroll-wheel animation -----------------------------------------
     * While wheel events are arriving, slide the inner tread toward the
     * scroll direction and light the matching chevron. After WHEEL_ACTIVE_MS
     * of inactivity, snap back to centre and dim. This is pure visual
     * feedback - the real wheel report is produced by the pointing listener. */
    {
        uint32_t last = (uint32_t)atomic_get(&g_wheel_time);
        bool active = (last != 0) && ((now - last) < WHEEL_ACTIVE_MS);
        int32_t delta = (int32_t)atomic_get(&g_wheel_delta);

        if (active && delta != 0) {
            /* y offset: negative = scroll up, positive = scroll down.
             * Clamp to +/-8 px so the tread stays inside the 34px track. */
            int32_t yoff = delta > 0 ? 8 : -8;
            if (wheel_inner) {
                lv_obj_align(wheel_inner, LV_ALIGN_CENTER, 0, yoff);
            }
            if (wheel_tick_up) {
                lv_obj_set_style_text_color(wheel_tick_up,
                                            delta < 0 ? C_MID_ON : C_MID_IDLE,
                                            LV_STATE_DEFAULT);
            }
            if (wheel_tick_down) {
                lv_obj_set_style_text_color(wheel_tick_down,
                                            delta > 0 ? C_MID_ON : C_MID_IDLE,
                                            LV_STATE_DEFAULT);
            }
            if (lbl_wheel) {
                snprintf(stbuf_wheel, sizeof(stbuf_wheel), "%s %u",
                         delta < 0 ? "UP" : "DN", (unsigned)(delta < 0 ? -delta : delta));
                lv_label_set_text_static(lbl_wheel, stbuf_wheel);
            }
        } else {
            if (wheel_inner) {
                lv_obj_align(wheel_inner, LV_ALIGN_CENTER, 0, 0);
            }
            if (wheel_tick_up) {
                lv_obj_set_style_text_color(wheel_tick_up, C_MID_IDLE, LV_STATE_DEFAULT);
            }
            if (wheel_tick_down) {
                lv_obj_set_style_text_color(wheel_tick_down, C_MID_IDLE, LV_STATE_DEFAULT);
            }
            if (lbl_wheel) {
                lv_label_set_text_static(lbl_wheel, "");
            }
            /* Reset the accumulator once idle so each gesture starts fresh. */
            if (last != 0) {
                atomic_set(&g_wheel_time, 0);
                atomic_set(&g_wheel_delta, 0);
            }
        }
    }

    /* ---- Tier 3: active layer number + 0..6 strip ----------------------- */
    zmk_keymap_layer_index_t idx = zmk_keymap_highest_layer_active();
    snprintf(stbuf_layer, sizeof(stbuf_layer), "L%u", idx);
    if (lbl_layer) {
        lv_label_set_text_static(lbl_layer, stbuf_layer);
    }
    for (int i = 0; i < 7; i++) {
        if (layer_digits[i] == NULL) {
            continue;
        }
        if ((zmk_keymap_layer_index_t)i == idx) {
            lv_obj_set_style_text_color(layer_digits[i], C_ACCENT, LV_STATE_DEFAULT);
        } else {
            lv_obj_set_style_text_color(layer_digits[i], C_MUTED, LV_STATE_DEFAULT);
        }
    }

    /* ---- Tier 1: connection / battery line ------------------------------ */
    bool connected = false;
#if IS_ENABLED(CONFIG_USB_DEVICE_STACK)
    connected = connected || zmk_usb_is_hid_ready();
#endif
#if IS_ENABLED(CONFIG_ZMK_BLE)
    for (int p = 0; p < ZMK_BLE_PROFILE_COUNT; p++) {
        if (zmk_ble_profile_is_connected(p)) {
            connected = true;
            break;
        }
    }
#endif
    uint8_t soc = 0;
    if (IS_ENABLED(CONFIG_ZMK_BATTERY_REPORTING)) {
        soc = zmk_battery_state_of_charge();
    }
    if (lbl_status) {
        if (connected) {
            snprintf(stbuf_status, sizeof(stbuf_status), "LINK OK  |  %u%%", soc);
        } else {
            snprintf(stbuf_status, sizeof(stbuf_status), "WAITING  |  %u%%", soc);
        }
        lv_label_set_text_static(lbl_status, stbuf_status);
    }
    if (batt_bar_fill) {
        lv_obj_set_width(batt_bar_fill, (lv_coord_t)((150 * soc) / 100));
    }
}

/* ---- ZMK custom status screen entry point -------------------------------- */
lv_obj_t *zmk_display_status_screen(void)
{
    screen = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(screen, C_BG, LV_STATE_DEFAULT);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, LV_STATE_DEFAULT);
    lv_obj_clear_flag(screen, LV_OBJ_FLAG_SCROLLABLE);

    /* Tier 1: device name (white, per reference) + status (green) */
    lbl_name = lv_label_create(screen);
    lv_label_set_text_static(lbl_name, stbuf_name);
    lv_obj_set_style_text_font(lbl_name, &lv_font_montserrat_20, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(lbl_name, C_TEXT, LV_STATE_DEFAULT);
    lv_obj_align(lbl_name, LV_ALIGN_TOP_MID, 0, 8);

    lbl_status = lv_label_create(screen);
    lv_label_set_text_static(lbl_status, stbuf_status);
    lv_obj_set_style_text_font(lbl_status, &lv_font_montserrat_12, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(lbl_status, C_GOOD, LV_STATE_DEFAULT);
    lv_obj_align(lbl_status, LV_ALIGN_TOP_MID, 0, 34);

    /* Tier 2: mouse graphic */
    create_mouse_graphic();

    /* Tier 3: layer strip + battery bar */
    create_bottom_tier();

    /* Full-screen black veil for sleep. Created last so it sits above every
     * other widget. Hidden at boot; the poll timer shows/hides it as needed. */
    sleep_veil = lv_obj_create(screen);
    lv_obj_set_size(sleep_veil, lv_pct(100), lv_pct(100));
    lv_obj_align(sleep_veil, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(sleep_veil, lv_color_black(), LV_STATE_DEFAULT);
    lv_obj_set_style_bg_opa(sleep_veil, LV_OPA_COVER, LV_STATE_DEFAULT);
    lv_obj_set_style_border_width(sleep_veil, 0, LV_STATE_DEFAULT);
    lv_obj_set_style_pad_all(sleep_veil, 0, LV_STATE_DEFAULT);
    lv_obj_clear_flag(sleep_veil, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(sleep_veil, LV_OBJ_FLAG_HIDDEN);

    /* Seed the activity clock so sleep works even with zero input events. */
    atomic_set(&g_last_activity, (atomic_val_t)k_uptime_get_32());
    atomic_set(&g_sleeping, 0);

    lv_timer_create(mouse_poll_cb, MOUSE_POLL_MS, NULL);
    mouse_poll_cb(NULL);

    return screen;
}
