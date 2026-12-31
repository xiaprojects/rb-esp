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
 * RB04_EmsBand.h
 * RBP-008: the limits and the colours of the RB-04 engine screen, set with $RBCMD,EMSBAR and EMSNUM.
 * Specified in rb-platform docs/remote-commands.md, frozen in docs/rbp-008/interfaces.md.
 * Pure: no LVGL, no NVS. In every build, as the command parser (RB_Cmd.c) needs it.
 */
#ifndef RB04_EMS_BAND_H
#define RB04_EMS_BAND_H
#include <stdbool.h>
#include <stdint.h>

typedef enum { RB04_EMS_CHT = 0, RB04_EMS_EGT = 1 } RB04_EmsBarKind;
typedef struct { int16_t bottom, top, green, yellow, red; } RB04_EmsScale; /* C */
typedef enum { RB04_BAND_WHITE = 0, RB04_BAND_GREEN, RB04_BAND_YELLOW, RB04_BAND_RED } RB04_EmsBand;

/* The one place with the limits of EMSBAR: for a received line and for a stored scale */
bool RB04_EmsScale_Valid(RB04_EmsBarKind kind, const RB04_EmsScale *scale);
/* A value at a limit is still inside it. WHITE: not warm yet, only when green is above the bottom */
RB04_EmsBand RB04_EmsScale_Band(const RB04_EmsScale *scale, int16_t celsius);
/* Of no engine: gives every whole degree the colour it had when the limits were fixed, in Fahrenheit */
void RB04_EmsScale_Default(RB04_EmsBarKind kind, RB04_EmsScale *scale);

/* RB04_EMS.c, LVGL task only. Uses and stores the scale. false: not valid, or not stored (then the old one stays in use). */
bool RB04_EMS_SetScale(RB04_EmsBarKind kind, const RB04_EmsScale *scale);

/* The numbers, EMSNUM */
typedef enum { RB04_OILT = 0, RB04_OILP, RB04_RPM, RB04_MAP, RB04_VOLT, RB04_GAUGES } RB04_EmsGauge;
typedef struct { int16_t lowRed, lowYellow, highYellow, highRed; } RB04_EmsLimits; /* VOLT in tenths */

bool RB04_EmsLimits_Valid(RB04_EmsGauge gauge, const RB04_EmsLimits *limits);
/* WHITE: no limits (all four at the ends of the range), or not available */
RB04_EmsBand RB04_EmsLimits_Band(RB04_EmsGauge gauge, const RB04_EmsLimits *limits, bool available, int16_t value);
/* No limits: the ends of the range */
void RB04_EmsLimits_None(RB04_EmsGauge gauge, RB04_EmsLimits *limits);

/* RB04_EMS.c, LVGL task only. */
/* NOT_SHOWN: this software cannot show the gauge. One that is only not selected now is stored: OK. */
typedef enum { RB04_SET_OK = 0, RB04_SET_NOT_SHOWN, RB04_SET_NOT_STORED } RB04_SetResult;
RB04_SetResult RB04_EMS_SetLimits(RB04_EmsGauge gauge, const RB04_EmsLimits *limits);
#endif
