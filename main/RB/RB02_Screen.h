#pragma once
/**
 * This file is part of RB.
 *
 * Copyright (C) 2025 XIAPROJECTS SRL
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as published
 * by the Free Software Foundation, version 3.
 *
 * Single source of truth for the LVGL screen geometry of every supported panel.
 * Drivers (LVGL_Driver) and UI code (the RB .c files) shall use these macros instead of 480 / 240.
 */
#include "RB02_Defines.h"

// A template (or the host simulator, simulator/) may set the panel size itself,
// to lay out a display that has no driver yet
#if defined(RB_SCREEN_WIDTH) != defined(RB_SCREEN_HEIGHT)
#error Define both RB_SCREEN_WIDTH and RB_SCREEN_HEIGHT, or neither
#endif
#ifndef RB_SCREEN_WIDTH
#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_17
// ESP32-S3-Touch-AMOLED-1.75: CO5300 466x466 round AMOLED
#define RB_SCREEN_WIDTH  466
#define RB_SCREEN_HEIGHT 466
#elif RB_02_DISPLAY_SIZE == RB_02_DISPLAY_146
// ESP32-S3-Touch-LCD-1.46: canvas reduced 7:6 on the 412x412 round glass (RB_PanelScale76.h)
#define RB_SCREEN_WIDTH  476
#define RB_SCREEN_HEIGHT 476
#else
// 2.1 / 2.8 round and 4.0 square RGB panels; 3.5: canvas reduced 3:2 on the 320x480 glass (RB_PanelScale.h)
#define RB_SCREEN_WIDTH  480
#define RB_SCREEN_HEIGHT 480
#endif
#endif

#define RB_SCREEN_HALF_WIDTH  (RB_SCREEN_WIDTH / 2)
#define RB_SCREEN_HALF_HEIGHT (RB_SCREEN_HEIGHT / 2)
// Full-screen image assets are authored for 480x480
#define RB_SCREEN_ASSET_SIZE  480
