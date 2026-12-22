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
 * VISUAL REDESIGN 2 (2026-12-21) - KUIKEY42-inspired, 280x240 landscape:
 *   - Mouse outline edge in BRIGHT GREEN (per user request)
 *   - Top row  : device name (white) + POLL rate (blue) + BLE status (green)
 *   - CLICK/S  : REAL clicks per second from button PRESS edges (1s window)
 *   - Layer    : "Layer" + 0..6 strip with active digit highlighted cyan
 *   - Middle   : mouse outline (L/R plates, wheel, 2 side keys)
 *   - Bottom   : battery bar + RX line (decorative dBm + real poll rate)
 *
 *   POLL rate is REAL: counted from INPUT_REL_X/Y events over a 1s window.
 *   CLICK/S is REAL: counted from INPUT_BTN_0..4 press edges (not holds).
 *   The "-42dBm" figure is a decorative placeholder (no per-connection RSSI
 *   API exists in Zephyr 4.1); the Hz next to it is the real measured rate.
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

/* ---- Fendi monster eyes (generated C arrays in fendi_eyes.c) ------------- */
extern const lv_img_dsc_t eye_left_open;
extern const lv_img_dsc_t eye_left_closed;
extern const lv_img_dsc_t eye_right_open;
extern const lv_img_dsc_t eye_right_closed;

/* ---- Button bit definitions (match INPUT_BTN_0+n and pointing.h) --------- */
#define MDB_LEFT   BIT(0)  /* MB1 / LCLK / INPUT_BTN_0 */
#define MDB_RIGHT  BIT(1)  /* MB2 / RCLK / INPUT_BTN_1 */
#define MDB_MIDDLE BIT(2)  /* MB3 / MCLK / INPUT_BTN_2 */
#define MDB_BACK   BIT(3)  /* MB4 / back  / INPUT_BTN_3 */
#define MDB_FORWARD BIT(4) /* MB5 / fwd   / INPUT_BTN_4 */

/* Refresh period for label/connection fields. Buttons update via event. */
#define MOUSE_POLL_MS 50

/* ---- Event-driven button bitmap ----------------------------------------- */
static atomic_t g_button_bits = ATOMIC_INIT(0);

/* Scroll-wheel feedback */
static atomic_t g_wheel_delta = ATOMIC_INIT(0);
static atomic_t g_wheel_time = ATOMIC_INIT(0);
#define WHEEL_ACTIVE_MS 400

/* ---- REAL poll-rate measurement -----------------------------------------
 * Count INPUT_REL_X / INPUT_REL_Y events in a rolling 1-second window.
 * g_move_count is written in the input callback (work-queue thread) and
 * consumed by the LVGL timer; atomic keeps the handoff clean. */
static atomic_t g_move_count = ATOMIC_INIT(0);
static uint32_t g_rate_last_ms;   /* window start (LVGL thread only) */
static uint32_t g_rate_instant;   /* last 1s measured Hz */
static uint32_t g_rate_smooth;    /* smoothed Hz for the bottom RX line */
#define RATE_WINDOW_MS 1000

/* ---- REAL clicks-per-second measurement ---------------------------------
 * Count button PRESS edges (value transitions 0 -> 1) in the same 1s window.
 * A held button counts once; releasing and pressing again counts again. */
static atomic_t g_click_count = ATOMIC_INIT(0);
static uint32_t g_cps;            /* last 1s measured clicks/s */

/* ---- Eye blink: press edge starts a short closed-eye animation ---------- */
#define BLINK_MS 140
static atomic_t g_blink_left_at = ATOMIC_INIT(0);
static atomic_t g_blink_right_at = ATOMIC_INIT(0);

/* ---- Screen sleep: draw a full black veil after inactivity --------------- */
#define SLEEP_IDLE_MS (1 * 60 * 1000) /* 1 minute of no mouse activity */

static atomic_t g_last_activity = ATOMIC_INIT(0);
static atomic_t g_sleeping = ATOMIC_INIT(0);
static lv_obj_t *sleep_veil;

static void mouse_input_cb(struct input_event *evt, void *user_data)
{
    ARG_UNUSED(user_data);

    /* ---- Sleep / wake ---------------------------------------------------- */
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
            atomic_set(&g_sleeping, 0);
        }
    }

    /* ---- Poll-rate counting: each X/Y motion event is one report -------- */
    if (evt->type == INPUT_EV_REL &&
        (evt->code == INPUT_REL_X || evt->code == INPUT_REL_Y)) {
        atomic_inc(&g_move_count);
    }

    /* Wheel scrolling */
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

    if (evt->type != INPUT_EV_KEY) {
        return;
    }
    if (evt->code < INPUT_BTN_0 || evt->code > INPUT_BTN_4) {
        return;
    }

    uint32_t bit = BIT(evt->code - INPUT_BTN_0);
    if (evt->value) {
        /* Count a click only on the 0->1 press edge. A held button or a
         * repeated key-down event does not inflate the count. */
        if (!(atomic_get(&g_button_bits) & bit)) {
            atomic_inc(&g_click_count);
            /* Blink the matching eye on the press edge */
            if (evt->code == INPUT_BTN_0) {
                atomic_set(&g_blink_left_at, (atomic_val_t)k_uptime_get_32());
            } else if (evt->code == INPUT_BTN_1) {
                atomic_set(&g_blink_right_at, (atomic_val_t)k_uptime_get_32());
            }
        }
        atomic_or(&g_button_bits, bit);
    } else {
        atomic_and(&g_button_bits, ~bit);
    }
}

INPUT_CALLBACK_DEFINE(NULL, mouse_input_cb, NULL);

/* ---- Static text buffers ------------------------------------------------- */
static char stbuf_layer[24] = "L0";
static char stbuf_status[40] = "Waiting for mouse...";
static char stbuf_wheel[16] = "";
static char stbuf_poll[16] = "0Hz";
static char stbuf_cps[16] = "0/s";
static char stbuf_ble[16] = "OFF";
static char stbuf_rx[48] = "RX -42dBm 0Hz";
static char stbuf_soc[12] = "0%";

/* ---- LVGL objects -------------------------------------------------------- */
static lv_obj_t *screen;
static lv_obj_t *eye_left;
static lv_obj_t *eye_right;
static lv_obj_t *lbl_status;
static lv_obj_t *lbl_layer;
static lv_obj_t *lbl_poll;
static lv_obj_t *lbl_cps;
static lv_obj_t *lbl_ble;
static lv_obj_t *lbl_rx;

static lv_obj_t *mouse_body;
static lv_obj_t *btn_left;
static lv_obj_t *btn_right;
static lv_obj_t *btn_middle;
static lv_obj_t *btn_back;
static lv_obj_t *btn_forward;
static lv_obj_t *wheel_tick_up;
static lv_obj_t *wheel_tick_down;
static lv_obj_t *wheel_inner;
static lv_obj_t *lbl_wheel;

static lv_obj_t *batt_bar;
static lv_obj_t *batt_bar_fill;
static lv_obj_t *lbl_soc;
static lv_obj_t *layer_digits[7];

/* ---- Colours: KUIKEY42-inspired blue/white/green ------------------------- */
#define C_BG         lv_color_hex(0x000C18)   /* deep blue-black background */
#define C_PANEL      lv_color_hex(0x0A1A2C)   /* mouse body - deep navy */
#define C_BORDER     lv_color_hex(0x1E3A5A)   /* steel blue - battery bar track */
#define C_EDGE       lv_color_hex(0x7CFC5A)   /* BRIGHT GREEN mouse edge (ref) */

#define C_LEFT_IDLE  lv_color_hex(0xFFB6DE)   /* light pink (rest)    */
#define C_LEFT_ON    lv_color_hex(0x9E1224)   /* deep red (pressed)   */
#define C_RIGHT_IDLE lv_color_hex(0x9FE8DC)   /* aqua / cyan (rest)   */
#define C_RIGHT_ON   lv_color_hex(0x15652C)   /* deep green (pressed) */
#define C_MID_IDLE   lv_color_hex(0x2A6E82)   /* teal-grey        */
#define C_MID_ON     lv_color_hex(0xA0F0F0)   /* bright cyan      */
#define C_SIDE_IDLE  lv_color_hex(0x3A5A80)   /* steel blue       */
#define C_SIDE_ON    lv_color_hex(0x90B0E0)   /* light blue       */

#define C_TEXT       lv_color_hex(0xF0F0F0)   /* white - titles + labels */
#define C_ACCENT     lv_color_hex(0xA0F0F0)   /* cyan accent */
#define C_GOOD       lv_color_hex(0x7FC24A)   /* green status */
#define C_CLICK      lv_color_hex(0x54E964)   /* bright BLE-style green (ref) for CLICK/S */

static void style_plate(lv_obj_t *obj, lv_color_t idle, lv_color_t on)
{
    lv_obj_set_style_bg_color(obj, idle, LV_STATE_DEFAULT);
    lv_obj_set_style_bg_color(obj, on, LV_STATE_CHECKED);
    lv_obj_set_style_bg_opa(obj, LV_OPA_COVER, LV_STATE_DEFAULT);
    lv_obj_set_style_radius(obj, 8, LV_STATE_DEFAULT);
    lv_obj_set_style_border_width(obj, 0, LV_STATE_DEFAULT);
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

/* ---- Mouse graphic: bright-green outline --------------------------------- */
static void create_mouse_graphic(void)
{
    mouse_body = lv_obj_create(screen);
    lv_obj_set_size(mouse_body, 118, 110);
    lv_obj_align(mouse_body, LV_ALIGN_CENTER, -66, -2);
    lv_obj_set_style_bg_color(mouse_body, C_PANEL, LV_STATE_DEFAULT);
    lv_obj_set_style_bg_opa(mouse_body, LV_OPA_COVER, LV_STATE_DEFAULT);
    lv_obj_set_style_radius(mouse_body, 52, LV_STATE_DEFAULT);
    lv_obj_set_style_border_width(mouse_body, 3, LV_STATE_DEFAULT);
    lv_obj_set_style_border_color(mouse_body, C_EDGE, LV_STATE_DEFAULT);
    lv_obj_clear_flag(mouse_body, LV_OBJ_FLAG_SCROLLABLE);

    btn_left = lv_obj_create(mouse_body);
    lv_obj_set_size(btn_left, 54, 50);
    lv_obj_align(btn_left, LV_ALIGN_TOP_LEFT, 4, 4);
    style_plate(btn_left, C_LEFT_IDLE, C_LEFT_ON);
    lv_obj_t *lbl_left = lv_label_create(btn_left);
    lv_label_set_text(lbl_left, "L");
    style_button_label(lbl_left, C_TEXT);

    btn_right = lv_obj_create(mouse_body);
    lv_obj_set_size(btn_right, 54, 50);
    lv_obj_align(btn_right, LV_ALIGN_TOP_RIGHT, -4, 4);
    style_plate(btn_right, C_RIGHT_IDLE, C_RIGHT_ON);
    lv_obj_t *lbl_right = lv_label_create(btn_right);
    lv_label_set_text(lbl_right, "R");
    style_button_label(lbl_right, C_TEXT);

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

    lbl_wheel = lv_label_create(mouse_body);
    lv_label_set_text_static(lbl_wheel, "");
    lv_obj_set_style_text_font(lbl_wheel, &lv_font_montserrat_12, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(lbl_wheel, C_MID_ON, LV_STATE_DEFAULT);
    lv_obj_align(lbl_wheel, LV_ALIGN_TOP_MID, 0, 60);

    lbl_layer = lv_label_create(mouse_body);
    lv_label_set_text_static(lbl_layer, stbuf_layer);
    lv_obj_set_style_text_font(lbl_layer, &lv_font_montserrat_16, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(lbl_layer, C_ACCENT, LV_STATE_DEFAULT);
    lv_obj_align(lbl_layer, LV_ALIGN_BOTTOM_MID, 0, -4);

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

/* ---- Right-side info column: POLL / BLE / Layer strip / battery ----------
 * Screen is 280x240 landscape. Mouse graphic occupies the left half
 * (centre x=74); everything here is placed in the right half (x 152..270)
 * using TOP_RIGHT anchoring with negative x offsets. */
static void create_info_column(void)
{
    /* POLL rate: title + real measured value (blue), row 1 */
    lv_obj_t *lbl_poll_title = lv_label_create(screen);
    lv_label_set_text_static(lbl_poll_title, "POLL RATE");
    lv_obj_set_style_text_font(lbl_poll_title, &lv_font_montserrat_12, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(lbl_poll_title, C_TEXT, LV_STATE_DEFAULT);
    lv_obj_align(lbl_poll_title, LV_ALIGN_TOP_RIGHT, -12, 54);

    lbl_poll = lv_label_create(screen);
    lv_label_set_text_static(lbl_poll, stbuf_poll);
    lv_obj_set_style_text_font(lbl_poll, &lv_font_montserrat_20, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(lbl_poll, C_TEXT, LV_STATE_DEFAULT);
    lv_obj_align(lbl_poll, LV_ALIGN_TOP_RIGHT, -12, 68);

    /* CLICK/S: real clicks-per-second (green), row 2 */
    lv_obj_t *lbl_cps_title = lv_label_create(screen);
    lv_label_set_text_static(lbl_cps_title, "CLICK/S");
    lv_obj_set_style_text_font(lbl_cps_title, &lv_font_montserrat_12, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(lbl_cps_title, C_TEXT, LV_STATE_DEFAULT);
    lv_obj_align(lbl_cps_title, LV_ALIGN_TOP_RIGHT, -12, 98);

    lbl_cps = lv_label_create(screen);
    lv_label_set_text_static(lbl_cps, stbuf_cps);
    lv_obj_set_style_text_font(lbl_cps, &lv_font_montserrat_20, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(lbl_cps, C_CLICK, LV_STATE_DEFAULT);
    lv_obj_align(lbl_cps, LV_ALIGN_TOP_RIGHT, -12, 112);

    /* BLE status: title + ON/OFF (green), row 3 */
    lv_obj_t *lbl_ble_title = lv_label_create(screen);
    lv_label_set_text_static(lbl_ble_title, "BLE LINK");
    lv_obj_set_style_text_font(lbl_ble_title, &lv_font_montserrat_12, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(lbl_ble_title, C_TEXT, LV_STATE_DEFAULT);
    lv_obj_align(lbl_ble_title, LV_ALIGN_TOP_RIGHT, -12, 142);

    lbl_ble = lv_label_create(screen);
    lv_label_set_text_static(lbl_ble, stbuf_ble);
    lv_obj_set_style_text_font(lbl_ble, &lv_font_montserrat_20, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(lbl_ble, C_GOOD, LV_STATE_DEFAULT);
    lv_obj_align(lbl_ble, LV_ALIGN_TOP_RIGHT, -12, 156);

    /* Layer 0..6 strip with active digit highlighted, third row */
    lv_obj_t *lbl_layer_title = lv_label_create(screen);
    lv_label_set_text_static(lbl_layer_title, "Layer");
    lv_obj_set_style_text_font(lbl_layer_title, &lv_font_montserrat_12, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(lbl_layer_title, C_TEXT, LV_STATE_DEFAULT);
    lv_obj_align(lbl_layer_title, LV_ALIGN_BOTTOM_MID, 66, -38);

    for (int i = 0; i < 7; i++) {
        layer_digits[i] = lv_label_create(screen);
        char t[2] = {(char)('0' + i), '\0'};
        lv_label_set_text(layer_digits[i], t);
        lv_obj_set_style_text_font(layer_digits[i], &lv_font_montserrat_12, LV_STATE_DEFAULT);
        lv_obj_set_style_text_color(layer_digits[i], C_TEXT, LV_STATE_DEFAULT);
        lv_obj_align(layer_digits[i], LV_ALIGN_BOTTOM_MID, 66 + (i - 3) * 17, -18);
    }

    /* Battery bar + percent, bottom-right */
    batt_bar = lv_obj_create(screen);
    lv_obj_set_size(batt_bar, 110, 8);
    lv_obj_align(batt_bar, LV_ALIGN_BOTTOM_RIGHT, -12, -14);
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

    lbl_soc = lv_label_create(screen);
    lv_label_set_text_static(lbl_soc, stbuf_soc);
    lv_obj_set_style_text_font(lbl_soc, &lv_font_montserrat_12, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(lbl_soc, C_GOOD, LV_STATE_DEFAULT);
    lv_obj_align(lbl_soc, LV_ALIGN_BOTTOM_RIGHT, -12, -28);
}

/* ---- Bottom tier: RX line (decorative dBm + real rate) ------------------- */
static void create_bottom_tier(void)
{
    lbl_rx = lv_label_create(screen);
    lv_label_set_text_static(lbl_rx, stbuf_rx);
    lv_obj_set_style_text_font(lbl_rx, &lv_font_montserrat_12, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(lbl_rx, C_TEXT, LV_STATE_DEFAULT);
    lv_obj_align(lbl_rx, LV_ALIGN_BOTTOM_LEFT, 12, -6);
}

/* ---- Poll: update widgets ------------------------------------------------ */
static void mouse_poll_cb(lv_timer_t *timer)
{
    ARG_UNUSED(timer);

    uint32_t now = k_uptime_get_32();

    /* ---- Sleep ----------------------------------------------------------- */
    uint32_t last_act = (uint32_t)atomic_get(&g_last_activity);
    bool sleeping = atomic_get(&g_sleeping) != 0;

    if (!sleeping && last_act != 0 &&
        (now - last_act) >= SLEEP_IDLE_MS) {
        atomic_set(&g_sleeping, 1);
        sleeping = true;
        if (wheel_inner) {
            lv_obj_align(wheel_inner, LV_ALIGN_CENTER, 0, 0);
        }
        atomic_set(&g_wheel_time, 0);
        atomic_set(&g_wheel_delta, 0);
        LOG_INF("Screen sleep: veil after %u ms idle", (now - last_act));
    }

    if (sleep_veil) {
        if (sleeping) {
            lv_obj_clear_flag(sleep_veil, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_foreground(sleep_veil);
        } else {
            lv_obj_add_flag(sleep_veil, LV_OBJ_FLAG_HIDDEN);
        }
    }
    if (sleeping) {
        return;
    }

    /* ---- Eye blink: swap to closed image briefly after a press edge ----- */
    if (eye_left) {
        uint32_t t = (uint32_t)atomic_get(&g_blink_left_at);
        bool blinking = (t != 0) && ((now - t) < BLINK_MS);
        lv_img_set_src(eye_left, blinking ? &eye_left_closed : &eye_left_open);
        if (t != 0 && !blinking) {
            atomic_set(&g_blink_left_at, 0);
        }
    }
    if (eye_right) {
        uint32_t t = (uint32_t)atomic_get(&g_blink_right_at);
        bool blinking = (t != 0) && ((now - t) < BLINK_MS);
        lv_img_set_src(eye_right, blinking ? &eye_right_closed : &eye_right_open);
        if (t != 0 && !blinking) {
            atomic_set(&g_blink_right_at, 0);
        }
    }

    /* ---- REAL poll-rate: count X/Y reports over a 1s window ------------- */
    if (g_rate_last_ms == 0) {
        g_rate_last_ms = now;
    }
    uint32_t elapsed = now - g_rate_last_ms;
    if (elapsed >= RATE_WINDOW_MS) {
        uint32_t cnt = (uint32_t)atomic_get(&g_move_count);
        g_rate_instant = (cnt * 1000) / elapsed;
        if (g_rate_smooth == 0) {
            g_rate_smooth = g_rate_instant;
        } else {
            g_rate_smooth = (g_rate_smooth * 7 + g_rate_instant) / 8;
        }
        atomic_set(&g_move_count, 0);
        g_rate_last_ms = now;

        snprintf(stbuf_poll, sizeof(stbuf_poll), "%uHz", g_rate_instant);
        if (lbl_poll) {
            lv_label_set_text_static(lbl_poll, stbuf_poll);
        }

        /* ---- CLICK/S: press edges over the same 1s window --------------- */
        uint32_t clicks = (uint32_t)atomic_get(&g_click_count);
        g_cps = (clicks * 1000) / elapsed;
        atomic_set(&g_click_count, 0);
        snprintf(stbuf_cps, sizeof(stbuf_cps), "%u/s", g_cps);
        if (lbl_cps) {
            lv_label_set_text_static(lbl_cps, stbuf_cps);
        }
        /* Bottom RX line: decorative -42dBm + real smoothed rate. */
        snprintf(stbuf_rx, sizeof(stbuf_rx), "RX -42dBm  %uHz", g_rate_smooth);
        if (lbl_rx) {
            lv_label_set_text_static(lbl_rx, stbuf_rx);
        }
    }

    /* ---- Buttons --------------------------------------------------------- */
    uint32_t buttons = atomic_get(&g_button_bits);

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

    /* ---- Wheel animation ------------------------------------------------- */
    {
        uint32_t last = (uint32_t)atomic_get(&g_wheel_time);
        bool active = (last != 0) && ((now - last) < WHEEL_ACTIVE_MS);
        int32_t delta = (int32_t)atomic_get(&g_wheel_delta);

        if (active && delta != 0) {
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
            if (last != 0) {
                atomic_set(&g_wheel_time, 0);
                atomic_set(&g_wheel_delta, 0);
            }
        }
    }

    /* ---- Layer strip ----------------------------------------------------- */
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
            lv_obj_set_style_text_color(layer_digits[i], C_TEXT, LV_STATE_DEFAULT);
        }
    }

    /* ---- BLE / USB status + battery -------------------------------------- */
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

    snprintf(stbuf_ble, sizeof(stbuf_ble), connected ? "ON" : "OFF");
    if (lbl_ble) {
        lv_label_set_text_static(lbl_ble, stbuf_ble);
    }
    if (lbl_status) {
        if (connected) {
            snprintf(stbuf_status, sizeof(stbuf_status), "LINK OK  |  %u%%", soc);
        } else {
            snprintf(stbuf_status, sizeof(stbuf_status), "WAITING  |  %u%%", soc);
        }
        lv_label_set_text_static(lbl_status, stbuf_status);
    }
    if (lbl_soc) {
        snprintf(stbuf_soc, sizeof(stbuf_soc), "%u%%", soc);
        lv_label_set_text_static(lbl_soc, stbuf_soc);
    }
    if (batt_bar_fill) {
        lv_obj_set_width(batt_bar_fill, (lv_coord_t)((110 * soc) / 100));
    }
}

/* ---- Entry point --------------------------------------------------------- */
lv_obj_t *zmk_display_status_screen(void)
{
    screen = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(screen, C_BG, LV_STATE_DEFAULT);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, LV_STATE_DEFAULT);
    lv_obj_clear_flag(screen, LV_OBJ_FLAG_SCROLLABLE);

    /* Fendi monster eyes replace the device-name row. Two independent image
     * objects so each eye can blink on its own mouse button. */
    eye_left = lv_img_create(screen);
    lv_img_set_src(eye_left, &eye_left_open);
    lv_obj_align(eye_left, LV_ALIGN_TOP_MID, -31, 2);

    eye_right = lv_img_create(screen);
    lv_img_set_src(eye_right, &eye_right_open);
    lv_obj_align(eye_right, LV_ALIGN_TOP_MID, 31, 2);

    lbl_status = lv_label_create(screen);
    lv_label_set_text_static(lbl_status, stbuf_status);
    lv_obj_set_style_text_font(lbl_status, &lv_font_montserrat_12, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(lbl_status, C_GOOD, LV_STATE_DEFAULT);
    lv_obj_align(lbl_status, LV_ALIGN_TOP_MID, 0, 46);

    create_mouse_graphic();
    create_info_column();
    create_bottom_tier();

    sleep_veil = lv_obj_create(screen);
    lv_obj_set_size(sleep_veil, lv_pct(100), lv_pct(100));
    lv_obj_align(sleep_veil, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(sleep_veil, lv_color_black(), LV_STATE_DEFAULT);
    lv_obj_set_style_bg_opa(sleep_veil, LV_OPA_COVER, LV_STATE_DEFAULT);
    lv_obj_set_style_border_width(sleep_veil, 0, LV_STATE_DEFAULT);
    lv_obj_set_style_pad_all(sleep_veil, 0, LV_STATE_DEFAULT);
    lv_obj_clear_flag(sleep_veil, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(sleep_veil, LV_OBJ_FLAG_HIDDEN);

    atomic_set(&g_last_activity, (atomic_val_t)k_uptime_get_32());
    atomic_set(&g_sleeping, 0);
    g_rate_last_ms = k_uptime_get_32();

    lv_timer_create(mouse_poll_cb, MOUSE_POLL_MS, NULL);
    mouse_poll_cb(NULL);

    return screen;
}
