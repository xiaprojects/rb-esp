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
 * RB04_EmsBand.c - see RB04_EmsBand.h
 */
#include "RB04_EmsBand.h"
#include <stddef.h>

#define SCALE_MIN_SPAN 40

typedef struct
{
    int16_t min, max;
} Range;

static const Range GAUGE_RANGE[RB04_GAUGES] = {
    [RB04_OILT] = {-50, 200},
    [RB04_OILP] = {0, 255},
    [RB04_RPM] = {0, 9999},
    [RB04_MAP] = {0, 255},
    [RB04_VOLT] = {0, 400},
};

bool RB04_EmsScale_Valid(RB04_EmsBarKind kind, const RB04_EmsScale *scale)
{
    if (scale == NULL || (kind != RB04_EMS_CHT && kind != RB04_EMS_EGT))
        return false;
    int max = kind == RB04_EMS_CHT ? 400 : 1000;
    return scale->bottom >= 0 && scale->top <= max && scale->top - scale->bottom >= SCALE_MIN_SPAN &&
           scale->bottom <= scale->green && scale->green <= scale->yellow && scale->yellow <= scale->red &&
           scale->red <= scale->top;
}

RB04_EmsBand RB04_EmsScale_Band(const RB04_EmsScale *scale, int16_t celsius)
{
    if (celsius > scale->red)
        return RB04_BAND_RED;
    if (celsius > scale->yellow)
        return RB04_BAND_YELLOW;
    if (celsius <= scale->green && scale->green > scale->bottom)
        return RB04_BAND_WHITE;
    return RB04_BAND_GREEN;
}

void RB04_EmsScale_Default(RB04_EmsBarKind kind, RB04_EmsScale *scale)
{
    static const RB04_EmsScale CHT = {.bottom = 38, .top = 204, .green = 38, .yellow = 165, .red = 183};
    static const RB04_EmsScale EGT = {.bottom = 399, .top = 788, .green = 399, .yellow = 732, .red = 788};
    *scale = kind == RB04_EMS_EGT ? EGT : CHT;
}

bool RB04_EmsLimits_Valid(RB04_EmsGauge gauge, const RB04_EmsLimits *limits)
{
    if (limits == NULL || (unsigned)gauge >= RB04_GAUGES)
        return false;
    return limits->lowRed >= GAUGE_RANGE[gauge].min && limits->lowRed <= limits->lowYellow &&
           limits->lowYellow <= limits->highYellow && limits->highYellow <= limits->highRed &&
           limits->highRed <= GAUGE_RANGE[gauge].max;
}

void RB04_EmsLimits_None(RB04_EmsGauge gauge, RB04_EmsLimits *limits)
{
    Range r = GAUGE_RANGE[gauge];
    *limits = (RB04_EmsLimits){.lowRed = r.min, .lowYellow = r.min, .highYellow = r.max, .highRed = r.max};
}

RB04_EmsBand RB04_EmsLimits_Band(RB04_EmsGauge gauge, const RB04_EmsLimits *limits, bool available, int16_t value)
{
    if (!available || !RB04_EmsLimits_Valid(gauge, limits))
        return RB04_BAND_WHITE;
    // Valid, so in order: these two at the ends put the other two there
    if (limits->lowYellow == GAUGE_RANGE[gauge].min && limits->highYellow == GAUGE_RANGE[gauge].max)
        return RB04_BAND_WHITE;
    if (value < limits->lowRed || value > limits->highRed)
        return RB04_BAND_RED;
    if (value < limits->lowYellow || value > limits->highYellow)
        return RB04_BAND_YELLOW;
    return RB04_BAND_GREEN;
}
