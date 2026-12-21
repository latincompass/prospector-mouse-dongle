# Prospector Mouse Dongle shield sources
# Copyright (c) 2026
# SPDX-License-Identifier: MIT

if(CONFIG_SHIELD_PROSPECTOR_MOUSE_DONGLE)
    target_sources(app PRIVATE backlight_init.c)
    target_sources(app PRIVATE fault_recovery.c)
    target_sources(app PRIVATE mouse_dongle_screen.c)
    target_sources(app PRIVATE fendi_eyes.c)
endif()
