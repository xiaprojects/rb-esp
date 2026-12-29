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
 * RB02_SharedSettings.h
 * RBP-008: the settings that both a button and a remote command change. The value, its limits and the
 * storage are here once; the widgets are not. LVGL task only.
 */
#ifndef RB02_SHARED_SETTINGS_H
#define RB02_SHARED_SETTINGS_H
#include <stdint.h>

/* Each one stores only when what is stored would change */
void RB02_Shared_SetSpeedUnit(uint8_t kmh);
void RB02_Shared_SetQNHUnit(uint8_t inches);
/* The altimeter setting by hand turns the automatic one off in RAM only, so this looks at the flash */
void RB02_Shared_SetAutoQNH(uint8_t on);
void RB02_Shared_SetNMEAOutput(uint8_t on);
/* Degrees: PanelAlignment.x, .y, .z */
void RB02_Shared_SetPanelAlignment(float roll, float pitch, float yaw);

/*
 * The speed dial. It is drawn once, at power-on, but the needle uses degreeStart .. speedRed at once.
 * A new dial from a command must not move the needle over the old numbers: that is a wrong air speed.
 * It is kept beside the globals, stored, and used from the next power-on.
 */
enum
{
    RB02_DIAL_DEGREE_START = 0,
    RB02_DIAL_DEGREE_END,
    RB02_DIAL_SPEED_START,
    RB02_DIAL_SPEED_END,
    RB02_DIAL_WHITE,
    RB02_DIAL_GREEN,
    RB02_DIAL_YELLOW,
    RB02_DIAL_RED,
    RB02_DIAL_VALUES
};
/* Keeps and stores the dial of the next power-on. The globals do not change */
void RB02_SpeedDial_SetNext(const int16_t dial[RB02_DIAL_VALUES]);
/* The dial that is stored: the one of the next power-on if there is one, else the one in use */
void RB02_SpeedDial_Get(uint16_t dial[RB02_DIAL_VALUES]);
/* A slider was moved: dial is where all of them stand. In use at once, as always; but while a dial waits for the
 * next power-on, only the value of that slider changes, and it waits too */
void RB02_SpeedDial_FromSliders(const uint16_t dial[RB02_DIAL_VALUES], int moved);
/* Back to defaults: the dial that waits is forgotten */
void RB02_SpeedDial_DropNext(void);
/* Stores the speed unit and RB02_SpeedDial_Get() */
void nvsStoreSpeedArc(void);
#endif
