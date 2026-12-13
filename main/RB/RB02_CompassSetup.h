/**
 * This file is part of RB.
 *
 * Copyright (C) 2026 XIAPROJECTS SRL
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as published
 * by the Free Software Foundation, version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU Affero General Public License for more details.
 *
 * You should have received a copy of the GNU Affero General Public License
 * along with this program. If not, see <https://www.gnu.org/licenses/>.
 *
 * RB02_CompassSetup.h
 * Settings -> Compass (RB_ENABLE_MAG).
 */
#ifndef RB02_COMPASS_SETUP_H
#define RB02_COMPASS_SETUP_H

#include "RB02_Defines.h"
#ifdef RB_ENABLE_MAG
#include "lvgl.h"
#include "esp_timer.h"

void RB02_CompassSetup_Create(lv_obj_t *parent, int *lineY);
/* From the settings tab tick: refreshes the labels a few times a second */
void RB02_CompassSetup_Tick(void);
#endif

#endif
