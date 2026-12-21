# Prospector Mouse Dongle shield sources
# Copyright (c) 2026
# SPDX-License-Identifier: MIT

if(CONFIG_SHIELD_PROSPECTOR_MOUSE_DONGLE)
    target_sources(app PRIVATE backlight_init.c)
    target_sources(app PRIVATE fault_recovery.c)
    target_sources(app PRIVATE mouse_dongle_screen.c)
    target_sources(app PRIVATE pair_repair.c)

    # Stamp every build with a unique firmware ID. pair_repair.c stores this
    # in NVS and clears stale BLE bonds on the first boot of a new build, so
    # reflashing the dongle no longer requires reflashing the mouse.
    string(TIMESTAMP DONGLE_FW_BUILD_ID "%Y%m%d%H%M%S")
    target_compile_definitions(app PRIVATE DONGLE_FW_ID="${DONGLE_FW_BUILD_ID}")
endif()
