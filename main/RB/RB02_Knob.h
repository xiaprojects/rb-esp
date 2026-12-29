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
 * RB02_Knob.h
 * RBP-015: a knob and four buttons in place of the finger. The keys come from RB_Nav.c.
 */
#ifndef RB02_KNOB_H
#define RB02_KNOB_H
#include <stdbool.h>
#include "RB02_Defines.h"
#ifdef RB_ENABLE_NAV
/* At each display tick, in the LVGL task. ready: the boot is over and the instruments are shown; until
 * then the keys are thrown away */
void RB02_Knob_Tick(bool ready);
#endif
#endif
