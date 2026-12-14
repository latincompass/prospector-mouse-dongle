/*
 * Mouse Dongle Screen - graphical ZMK mouse button display for Prospector
 *
 * Copyright (c) 2026
 * SPDX-License-Identifier: MIT
 *
 * Runs on the split CENTRAL (the dongle). Reads the live HID mouse report that
 * the central itself generates from the peripheral's key events, so there is
 * no extra protocol, no polling of BLE advertisements, and no noticeable lag:
 *
 *   zmk_hid_get_mouse_report()->body.buttons  bits:
 *     BIT(0) MB1 / LCLK    BIT(1) MB2 / RCLK    BIT(2) MB3 / MCLK
 *     BIT(3) MB4 (back)    BIT(4) MB5 (forward)
 *
 * The widget draws a top-down mouse: left / right click plates, scroll wheel,
 * and the two side buttons, each lighting up while held.
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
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

/* ---- Button bit definitions (match dt-bindings/zmk/pointing.h) ------------ */
#define MDB_LEFT   BIT(0)  /* MB1 / LCLK */
#define MDB_RIGHT  BIT(1)  /* MB2 / RCLK */
#define MDB_MIDDLE BIT(2)  /* MB3 / MCLK */
#define MDB_BACK   BIT(3)  /* MB4 */
#define MDB_FORWARD BIT(4) /* MB5 */

/* Refresh period. 25 ms = 40 Hz: fast enough that a click is never missed
 * visually (typical click > 50 ms), while LVGL work stays trivial. */
#define MOUSE_POLL_MS 25

/* ---- Static text buffers: avoid LVGL heap churn -------------------------- */
static char stbuf_name[32] = "HASUobs";
static char stbuf_layer[24] = "DEF";
static char stbuf_status[40] = "Waiting for mouse...";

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

static lv_obj_t *lbl_left;
static lv_obj_t *lbl_right;
static lv_obj_t *lbl_back;
static lv_obj_t *lbl_forward;

static lv_timer_t *poll_timer;

/* Colours - flat, high contrast on the round LCD */
#define C_BG        lv_color_hex(0x101418)
#define C_PANEL     lv_color_hex(0x2A3038)
#define C_IDLE      lv_color_hex(0x3C444E)
#define C_LEFT_ON   lv_color_hex(0x4A90E2)  /* blue   */
#define C_RIGHT_ON  lv_color_hex(0xE24A4A)  /* red    */
#define C_MID_ON    lv_color_hex(0x50C878)  /* green  */
#define C_SIDE_ON   lv_color_hex(0xF0A500)  /* amber  */
#define C_TEXT      lv_color_white()
#define C_MUTED     lv_color_hex(0x9AA4B0)

static void style_button(lv_obj_t *obj, lv_color_t on_color)
{
    lv_obj_set_style_bg_color(obj, C_IDLE, LV_STATE_DEFAULT);
    lv_obj_set_style_bg_color(obj, on_color, LV_STATE_CHECKED);
    lv_obj_set_style_bg_opa(obj, LV_OPA_COVER, LV_STATE_DEFAULT);
    lv_obj_set_style_radius(obj, 8, LV_STATE_DEFAULT);
    lv_obj_set_style_border_width(obj, 0, LV_STATE_DEFAULT);
    lv_obj_set_style_pad_all(obj, 0, LV_STATE_DEFAULT);
}

static void style_button_label(lv_obj_t *label)
{
    lv_obj_set_style_text_color(label, C_MUTED, LV_STATE_DEFAULT);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_16, LV_STATE_DEFAULT);
    lv_obj_center(label);
}

/* ---- Build the mouse graphic --------------------------------------------- */
static void create_mouse_graphic(void)
{
    /* Body: rounded vertical oval, split visually into two click plates. */
    mouse_body = lv_obj_create(screen);
    lv_obj_set_size(mouse_body, 132, 168);
    lv_obj_align(mouse_body, LV_ALIGN_CENTER, 0, 6);
    lv_obj_set_style_bg_color(mouse_body, C_PANEL, LV_STATE_DEFAULT);
    lv_obj_set_style_bg_opa(mouse_body, LV_OPA_COVER, LV_STATE_DEFAULT);
    lv_obj_set_style_radius(mouse_body, 60, LV_STATE_DEFAULT);
    lv_obj_set_style_border_width(mouse_body, 2, LV_STATE_DEFAULT);
    lv_obj_set_style_border_color(mouse_body, lv_color_hex(0x505A66), LV_STATE_DEFAULT);
    lv_obj_clear_flag(mouse_body, LV_OBJ_FLAG_SCROLLABLE);

    /* Left click plate */
    btn_left = lv_obj_create(mouse_body);
    lv_obj_set_size(btn_left, 60, 62);
    lv_obj_align(btn_left, LV_ALIGN_TOP_LEFT, 4, 4);
    style_button(btn_left, C_LEFT_ON);

    lbl_left = lv_label_create(btn_left);
    lv_label_set_text(lbl_left, "L");
    style_button_label(lbl_left);

    /* Right click plate */
    btn_right = lv_obj_create(mouse_body);
    lv_obj_set_size(btn_right, 60, 62);
    lv_obj_align(btn_right, LV_ALIGN_TOP_RIGHT, -4, 4);
    style_button(btn_right, C_RIGHT_ON);

    lbl_right = lv_label_create(btn_right);
    lv_label_set_text(lbl_right, "R");
    style_button_label(lbl_right);

    /* Scroll wheel between the two plates */
    btn_middle = lv_obj_create(mouse_body);
    lv_obj_set_size(btn_middle, 14, 30);
    lv_obj_align(btn_middle, LV_ALIGN_TOP_MID, 0, 20);
    style_button(btn_middle, C_MID_ON);
    lv_obj_set_style_radius(btn_middle, 7, LV_STATE_DEFAULT);

    /* Side buttons: MB4 back (upper), MB5 forward (lower) on the left edge */
    btn_back = lv_obj_create(mouse_body);
    lv_obj_set_size(btn_back, 18, 30);
    lv_obj_align(btn_back, LV_ALIGN_LEFT_MID, -6, -34);
    style_button(btn_back, C_SIDE_ON);

    lbl_back = lv_label_create(btn_back);
    lv_label_set_text(lbl_back, "4");
    style_button_label(lbl_back);
    lv_obj_set_style_text_font(lbl_back, &lv_font_montserrat_12, LV_STATE_DEFAULT);

    btn_forward = lv_obj_create(mouse_body);
    lv_obj_set_size(btn_forward, 18, 30);
    lv_obj_align(btn_forward, LV_ALIGN_LEFT_MID, -6, 4);
    style_button(btn_forward, C_SIDE_ON);

    lbl_forward = lv_label_create(btn_forward);
    lv_label_set_text(lbl_forward, "5");
    style_button_label(lbl_forward);
    lv_obj_set_style_text_font(lbl_forward, &lv_font_montserrat_12, LV_STATE_DEFAULT);
}

/* ---- Poll HID report and update the widget -------------------------------- */
static void mouse_poll_cb(lv_timer_t *timer)
{
    ARG_UNUSED(timer);

    uint8_t buttons = 0;
    if (IS_ENABLED(CONFIG_ZMK_POINTING)) {
        struct zmk_hid_mouse_report *report = zmk_hid_get_mouse_report();
        if (report != NULL) {
            buttons = report->body.buttons;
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

    /* Layer name from the central's own keymap */
    if (lbl_layer) {
        zmk_keymap_layer_index_t idx = zmk_keymap_highest_layer_active();
        const char *name = zmk_keymap_layer_name(zmk_keymap_layer_index_to_id(idx));
        if (name == NULL || name[0] == '\0') {
            snprintf(stbuf_layer, sizeof(stbuf_layer), "Layer %u", idx);
        } else {
            strncpy(stbuf_layer, name, sizeof(stbuf_layer) - 1);
            stbuf_layer[sizeof(stbuf_layer) - 1] = '\0';
        }
        lv_label_set_text_static(lbl_layer, stbuf_layer);
    }

    /* Connection / battery line */
    if (lbl_status) {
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
        if (connected) {
            snprintf(stbuf_status, sizeof(stbuf_status), "Connected  |  %u%%", soc);
        } else {
            snprintf(stbuf_status, sizeof(stbuf_status), "Waiting for mouse...  %u%%", soc);
        }
        lv_label_set_text_static(lbl_status, stbuf_status);
    }
}

/* ---- ZMK custom status screen entry point -------------------------------- */
lv_obj_t *zmk_display_status_screen(void)
{
    screen = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(screen, C_BG, LV_STATE_DEFAULT);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, LV_STATE_DEFAULT);
    lv_obj_clear_flag(screen, LV_OBJ_FLAG_SCROLLABLE);

    lbl_name = lv_label_create(screen);
    lv_label_set_text_static(lbl_name, stbuf_name);
    lv_obj_set_style_text_font(lbl_name, &lv_font_montserrat_20, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(lbl_name, C_TEXT, LV_STATE_DEFAULT);
    lv_obj_align(lbl_name, LV_ALIGN_TOP_MID, 0, 10);

    lbl_status = lv_label_create(screen);
    lv_label_set_text_static(lbl_status, stbuf_status);
    lv_obj_set_style_text_font(lbl_status, &lv_font_montserrat_12, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(lbl_status, C_MUTED, LV_STATE_DEFAULT);
    lv_obj_align(lbl_status, LV_ALIGN_TOP_MID, 0, 36);

    create_mouse_graphic();

    lbl_layer = lv_label_create(screen);
    lv_label_set_text_static(lbl_layer, stbuf_layer);
    lv_obj_set_style_text_font(lbl_layer, &lv_font_montserrat_16, LV_STATE_DEFAULT);
    lv_obj_set_style_text_color(lbl_layer, C_TEXT, LV_STATE_DEFAULT);
    lv_obj_align(lbl_layer, LV_ALIGN_BOTTOM_MID, 0, -12);

    poll_timer = lv_timer_create(mouse_poll_cb, MOUSE_POLL_MS, NULL);
    mouse_poll_cb(NULL);

    return screen;
}
