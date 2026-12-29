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
 * RB_Cmd.h
 * RBP-008: reads one $RBCMD line, and writes the $RBDIA that answers it. It does nothing with it.
 *
 *   $RBCMD,<command>[,<value>...]*hh
 *
 * Specified in rb-platform docs/remote-commands.md: the rows with priority P1. This header is
 * frozen in docs/rbp-008/interfaces.md. Pure: no LVGL, no NVS, no FreeRTOS.
 */
#ifndef RB_CMD_H
#define RB_CMD_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum
{
    RB_CMD_NONE = 0,
    RB_CMD_SCR,           /* code */
    RB_CMD_LIGHT,         /* i[0] 0..100 */
    RB_CMD_UNITSPD,       /* i[0] 0 KT, 1 KMH */
    RB_CMD_UNITQNH,       /* i[0] 0 HPA, 1 INHG */
    RB_CMD_QNH,           /* f, hPa, 850..1100 */
    RB_CMD_QNHAUTO,       /* i[0] 0, 1 */
    RB_CMD_ARC,           /* i[0..7] degStart degEnd spdStart spdEnd white green yellow red; limits: remote-commands.md */
    RB_CMD_HDG,           /* i[0] an RB02_HeadingSourceMode: 0 MAG, 1 TRK, 2 GYR */
    RB_CMD_CAGE,
    RB_CMD_PANEL,         /* v[0..2] roll, pitch, yaw, degrees */
    RB_CMD_MAGCAL_START,
    RB_CMD_MAGCAL_GROUND,
    RB_CMD_MAGCAL_LEVEL,
    RB_CMD_MAGCAL_ACCEPT,
    RB_CMD_MAGCAL_CANCEL,
    RB_CMD_MAGMOUNT,      /* i[0] 0..47 */
    RB_CMD_NMEAOUT,       /* i[0] 0, 1 */
    RB_CMD_EMSBAR,        /* i[0] 0 CHT, 1 EGT; i[1..5] bottom top green yellow red, C; limits: remote-commands.md */
    RB_CMD_EMSNUM,        /* i[0] an RB04_EmsGauge; i[1..4] low red, low yellow, high yellow, high red; VOLT in tenths */
} RB_CmdId;

typedef struct
{
    RB_CmdId id;
    int16_t i[8];
    float f;
    float v[3];
    char code[4];         /* screen code, three letters and the end */
} RB_Cmd;

/* The groups of remote-commands.md, field 16 of the hello */
#define RB_CMD_GROUP_DISPLAY    0x0001
#define RB_CMD_GROUP_ALTIMETER  0x0002
#define RB_CMD_GROUP_INSTRUMENT 0x0004
#define RB_CMD_GROUP_HEADING    0x0008
#define RB_CMD_GROUP_ATTITUDE   0x0010
#define RB_CMD_GROUP_COMPASS    0x0020
#define RB_CMD_GROUP_LINK       0x0200
#define RB_CMD_GROUP_ENGINE     0x1000
#define RB_CMD_GROUP_GAUGES     0x4000
#define RB_CMD_PROTOCOL_VERSION 1

/* One received line, without its line ending. true: a P1 command, whole and in range. false: cmd->id is RB_CMD_NONE. */
bool RB_Cmd_Parse(const uint8_t *line, uint16_t len, RB_Cmd *cmd);
/* The one group a command belongs to */
uint16_t RB_Cmd_Group(RB_CmdId id);
/* "$RBDIA,0,SYS,<line cleaned>*hh" into buf. Returns its length, 0 if it does not fit. */
int RB_Cmd_Confirm(char *buf, size_t size, const uint8_t *line, uint16_t len);
/* "$RBDIA,1,<component>,<reason>*hh", cleaned the same way */
int RB_Cmd_Refuse(char *buf, size_t size, const char *component, const char *reason);
#endif
