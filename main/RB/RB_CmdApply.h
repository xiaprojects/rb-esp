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
 * RB_CmdApply.h
 * RBP-008: obeys the $RBCMD lines that arrive on USB.
 *
 *  USB task:  line -> RB_Cmd_Receive(): parse, confirm, queue
 *  LVGL task: RB_Cmd_Process(): the queue -> RB_Cmd_Apply() -> the function of the button
 *
 * Nothing is applied in the USB task: neither LVGL nor the globals may be used from two tasks.
 */
#ifndef RB_CMD_APPLY_H
#define RB_CMD_APPLY_H
#include "RB_Cmd.h"

#define RB_CMD_QUEUE_SIZE 8

/* RB_CmdGroups.c. A command this variant does not obey is an unknown one: silence */
bool RB_Cmd_Obeys(RB_CmdId id);
uint16_t RB_Cmd_Groups(void);

/* USB task. One line without its line ending; one that is not a command is ignored */
void RB_Cmd_Receive(const uint8_t *line, uint16_t len);
/* LVGL task, once the screens are built */
void RB_Cmd_Process(void);
void RB_Cmd_Apply(const RB_Cmd *cmd);
/* LVGL task: a gyro calibration ended. Says so if a command started it. reason: why it gave up */
void RB_Cmd_CageEnded(bool accepted, const char *reason);

/* ---- what the application does for a button and for a command: RB02.c ---- */
bool RB02_ShowScreen(const char *code); /* false: this variant has no such screen */
void RB02_SetBacklight(uint8_t percent);
void RB02_SetQNH(float hPa); /* and the automatic one off, as N and S */
void RB02_QNHUnitChanged(void);
void RB02_CageStart(void);
/* Moves the widgets of the settings screen to the values in use, or the next touch writes the old ones */
void RB02_ShowSettings(void);
#endif
