/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: MIT
 *
 * Auto re-pair after a dongle firmware update.
 *
 * Problem
 * -------
 * A bonded split peripheral (the mouse) only advertises *directed* packets
 * to the central address it remembers. When the dongle is reflashed and its
 * BLE bond / peripheral address settings no longer match the mouse, the
 * mouse keeps calling the old address and appears dead. Until now the only
 * workaround was to reflash the mouse too.
 *
 * Solution
 * --------
 * Every firmware build is stamped with a compile-time ID (DONGLE_FW_ID).
 * On boot we compare it with the ID stored in NVS from the previous boot:
 *
 *   - Same ID    -> do nothing. Normal instant reconnect is preserved.
 *   - New ID     -> this is the first boot of a freshly flashed firmware:
 *                   drop all BLE bonds (including split peripheral bonds),
 *                   delete the persisted profile/peripheral addresses,
 *                   store the new ID, and reboot once into a clean state.
 *
 * The dongle then scans normally. ZMK's central accepts directed advertising
 * (BT_GAP_ADV_TYPE_ADV_DIRECT_IND), so the mouse's old bond does not prevent
 * discovery; the central simply re-pairs with it.
 *
 * All work runs 2 seconds after boot, i.e. after ZMK's main.c has called
 * settings_load() and after zmk_ble_init() has called bt_enable().
 */

#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/logging/log.h>

#include <stdio.h>
#include <string.h>

#if IS_ENABLED(CONFIG_SETTINGS)
#include <zephyr/settings/settings.h>
#endif

LOG_MODULE_REGISTER(pair_repair, LOG_LEVEL_INF);

#ifndef DONGLE_FW_ID
#define DONGLE_FW_ID "unknown"
#endif

#define FW_ID_KEY     "dongle_pair_repair/fw_id"
#define FW_ID_PREFIX  "dongle_pair_repair"
#define FW_ID_MAX_LEN 64

#if IS_ENABLED(CONFIG_SETTINGS)

static char stored_fw_id[FW_ID_MAX_LEN];
static bool fw_id_loaded;

/* settings handler callback: read the ID saved by the previous firmware. */
static int fw_id_handle_set(const char *name, size_t len, settings_read_cb read_cb,
                            void *cb_arg) {
    ARG_UNUSED(name);

    if (len >= sizeof(stored_fw_id)) {
        LOG_WRN("Stored firmware ID is too long (%u bytes), ignoring", len);
        return 0;
    }

    int rc = read_cb(stored_fw_id, len, cb_arg);
    if (rc < 0) {
        LOG_ERR("Failed to read firmware ID (%d)", rc);
        return rc;
    }

    stored_fw_id[rc] = '\0';
    fw_id_loaded = true;
    return 0;
}

/* Static handler is registered with the settings subsystem automatically. */
SETTINGS_STATIC_HANDLER_DEFINE(dongle_pair_repair, FW_ID_PREFIX, NULL,
                               fw_id_handle_set, NULL, NULL);

static void do_reboot(struct k_work *work) {
    ARG_UNUSED(work);
    sys_reboot(SYS_REBOOT_COLD);
}

static K_WORK_DELAYABLE_DEFINE(reboot_work, do_reboot);

static void clear_bonds_and_reboot(struct k_work *work) {
    ARG_UNUSED(work);

    /* Run 2s after boot: ZMK's main.c has called settings_load() and
     * zmk_ble_init() has called bt_enable() by then. Loading our subtree
     * here (rather than in SYS_INIT) keeps the timing robust. */
    (void)settings_load_subtree(FW_ID_PREFIX);

    if (fw_id_loaded && strcmp(stored_fw_id, DONGLE_FW_ID) == 0) {
        LOG_INF("Firmware ID %s unchanged - keeping existing bonds", DONGLE_FW_ID);
        return;
    }

    LOG_WRN("New firmware detected (stored=%s, current=%s) - clearing bonds for auto re-pair",
            fw_id_loaded ? stored_fw_id : "<none>", DONGLE_FW_ID);

    /* This is the one API that clears *all* bonds, including the bond the
     * split central holds for the mouse. zmk_ble_clear_all_bonds() only
     * walks HID profiles and is not enough here. */
    int err = bt_unpair(BT_ID_DEFAULT, NULL);
    if (err != 0) {
        LOG_ERR("bt_unpair failed (%d)", err);
    }

    /* Remove the persisted copies. ZMK uses hardcoded counts here, mirror
     * the same approach as CONFIG_ZMK_BLE_CLEAR_BONDS_ON_START. */
    for (int i = 0; i < 8; i++) {
        char key[32];

        snprintf(key, sizeof(key), "ble/profiles/%d", i);
        (void)settings_delete(key);

        snprintf(key, sizeof(key), "ble/peripheral_addresses/%d", i);
        (void)settings_delete(key);
    }

    /* Stamp the new firmware so this runs exactly once per build. */
    err = settings_save_one(FW_ID_KEY, DONGLE_FW_ID, strlen(DONGLE_FW_ID) + 1);
    if (err != 0) {
        LOG_ERR("Failed to save firmware ID (%d)", err);
    }

    /* Reboot from a separate delayed work: do not block the system work
     * queue with k_msleep(), and give settings/NVS time to flush first. */
    LOG_WRN("Rebooting once into a clean pairing state");
    k_work_schedule(&reboot_work, K_SECONDS(1));
}

static K_WORK_DELAYABLE_DEFINE(pair_repair_work, clear_bonds_and_reboot);

static int pair_repair_init(void) {
    (void)k_work_schedule(&pair_repair_work, K_SECONDS(2));
    return 0;
}

#else /* !CONFIG_SETTINGS */

static int pair_repair_init(void) {
    LOG_WRN("Settings disabled - auto re-pair unavailable");
    return 0;
}

#endif /* CONFIG_SETTINGS */

SYS_INIT(pair_repair_init, APPLICATION, CONFIG_ZMK_BLE_INIT_PRIORITY);
