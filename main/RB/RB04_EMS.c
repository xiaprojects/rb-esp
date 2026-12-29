/**
 * This file is part of RB.
 *
 * Copyright (C) 2025 XIAPROJECTS SRL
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

 * This source is part of the project RB:
 * 01 -> Display with Synthetic vision, Autopilot and ADSB
 * 02 -> Display with SixPack
 * 03 -> Display with Autopilot, ADSB, Radio, Flight Computer
 * 04 -> Display with EMS: Engine monitoring system
 * 05 -> Display with Stratux BLE Traffic
 *
 * Community edition will be free for all builders and personal use as defined by the licensing model
 * Dual licensing for commercial agreement is available
 *
*/
#include "RB04_EMS.h"
#ifdef RB_ENABLE_EMS
#include "RB02_GUIHelpers.h"
#include <stdio.h>
#include "RB04_NMEA_Parser.c"

#define RB_EMS_VERTICAL_BAR_WIDTH 38
#define RB_EMS_VERTICAL_BAR_HEIGHT 260
#define RB_EMS_VERTICAL_BAR_SPACE 2

#define RB_EMS_TICKS RB_EMS_VERTICAL_BARS_NUMBER

#define RB04_EMS_VALUE_NONE -9999 /* nothing drawn yet */
/* A gauge whose sensor sent an empty field: shows "---", never 0 or the last value */
#define RB04_EMS_VALUE_INOP INT16_MIN

typedef struct
{
    lv_obj_t *label;
    lv_obj_t *labelContainer;
    lv_obj_t *display;
    lv_obj_t *barFill;
    lv_obj_t *triangleDirection;
    lv_obj_t *maxLine;
    int16_t maxValue;  /* C */
    int16_t celsius;   /* the last reading of a bar, also when it was not drawn */
    RB04_EmsBand band; /* the colour drawn */
    int16_t value;
    float valueAverage;

} RB04_EMSSWidget;

typedef struct
{
    RB04_EMSSWidget topLeft;
    RB04_EMSSWidget topRight;
    RB04_EMSSWidget bottomLeft;
    RB04_EMSSWidget bottomRight;
    RB04_EMSSWidget verticalBars[RB_EMS_VERTICAL_BARS_NUMBER * 2];
    lv_obj_t *unit;
    lv_obj_t *ticks[2][RB_EMS_TICKS]; /* the scale numbers, per RB04_EmsBarKind, from the top */
    uint8_t fahrenheit;               /* the unit they are written in */

} RB04_EMSStatus;

/* In use, per RB04_EmsBarKind */
static RB04_EmsScale emsScale[2];

/* We display pairs: CHT1, EGT1, CHT2, EGT2, ... so even indexes are CHTs. */
static RB04_EmsBarKind RB04_EMS_KindOfBar(int index)
{
    return (index % 2) == 0 ? RB04_EMS_CHT : RB04_EMS_EGT;
}

static lv_coord_t RB04_EMS_BarX(int index)
{
    const int pitch = RB_EMS_VERTICAL_BAR_WIDTH + RB_EMS_VERTICAL_BAR_SPACE;
    return (lv_coord_t)(index * pitch - RB_EMS_VERTICAL_BARS_NUMBER * pitch + pitch / 2);
}

static int16_t RB04_EMS_Fahrenheit(int16_t celsius)
{
    return (int16_t)(celsius * 9.0f / 5.0f + 32.0f + 0.5f);
}

/* Pixels above the bottom of the bars. The fill, the maximum and the scale numbers all use it */
static lv_coord_t RB04_EMS_Height(const RB04_EmsScale *scale, float celsius)
{
    float normalized = (celsius - scale->bottom) / (float)(scale->top - scale->bottom);
    if (normalized < 0)
        normalized = 0;
    if (normalized > 1)
        normalized = 1;
    return (lv_coord_t)(normalized * (float)RB_EMS_VERTICAL_BAR_HEIGHT);
}

static lv_color_t RB04_EMS_BandColor(RB04_EmsBand band)
{
    switch (band)
    {
    case RB04_BAND_GREEN:
        return lv_color_make(0, 255, 0);
    case RB04_BAND_YELLOW:
        return lv_color_make(255, 255, 0);
    case RB04_BAND_RED:
        return lv_color_make(255, 0, 0);
    case RB04_BAND_WHITE:
        break;
    }
    return lv_color_make(255, 255, 255);
}

/* The numbers beside the bars of one kind, in the unit shown */
static void RB04_EMS_DrawTicks(RB04_EMSStatus *emsStatus, RB04_EmsBarKind kind)
{
    /* The default scale keeps the numbers it always had: round in Fahrenheit, down to tens in Celsius */
    static const int16_t DEFAULT_TICKS_F[2][RB_EMS_TICKS] = {
        [RB04_EMS_CHT] = {400, 300, 200, 100}, [RB04_EMS_EGT] = {1450, 1220, 990, 760}};
    const RB04_EmsScale *scale = &emsScale[kind];
    RB04_EmsScale def;
    RB04_EmsScale_Default(kind, &def);
    int isDefault = memcmp(scale, &def, sizeof(def)) == 0;

    /* Any other: from the top down, in steps rounded to tens */
    int step = ((scale->top - scale->bottom) / (float)(RB_EMS_TICKS - 1) / 10.0f + 0.5f);
    step *= 10; /* 10 or more: a valid scale spans at least 40 */

    for (int i = 0; i < RB_EMS_TICKS; i++)
    {
        lv_obj_t *l = emsStatus->ticks[kind][i];
        if (l == NULL)
            continue;
        float celsius;
        int shown;
        if (isDefault)
        {
            int tickF = DEFAULT_TICKS_F[kind][i];
            celsius = (tickF - 32) * 5.0f / 9.0f;
            shown = emsStatus->fahrenheit ? tickF : ((int)((tickF - 32.5) * 5.0f / 9.0f)) / 10 * 10;
        }
        else
        {
            int tick = scale->top - i * step;
            if (tick < scale->bottom)
                tick = scale->bottom;
            celsius = tick;
            shown = emsStatus->fahrenheit ? RB04_EMS_Fahrenheit(tick) : tick;
        }
        char buf[20];
        snprintf(buf, sizeof(buf), "%d°", shown);
        lv_label_set_text(l, buf);
        lv_obj_align(l, LV_ALIGN_CENTER, kind == RB04_EMS_CHT ? -180 : 180,
                     RB_EMS_VERTICAL_BAR_HEIGHT / 2 - RB04_EMS_Height(scale, celsius));
    }
}

/* The line at the highest temperature of a bar */
static void RB04_EMS_DrawMaximum(RB04_EMSStatus *emsStatus, int index)
{
    RB04_EMSSWidget *w = &emsStatus->verticalBars[index];
    if (w->maxLine == NULL || w->maxValue == RB04_EMS_VALUE_NONE)
        return;
    lv_coord_t height = RB04_EMS_Height(&emsScale[RB04_EMS_KindOfBar(index)], w->maxValue);
    lv_obj_clear_flag(w->maxLine, LV_OBJ_FLAG_HIDDEN);
    lv_obj_align(w->maxLine, LV_ALIGN_CENTER, RB04_EMS_BarX(index), RB_EMS_VERTICAL_BAR_HEIGHT / 2 - height);
}

/* The last reading of a bar: fill, colour, number, and the places of the trend and of the maximum */
static void RB04_EMS_DrawBar(RB04_EMSStatus *emsStatus, int index)
{
    RB04_EMSSWidget *w = &emsStatus->verticalBars[index];
    const RB04_EmsScale *scale = &emsScale[RB04_EMS_KindOfBar(index)];
    const lv_coord_t bar_h = RB_EMS_VERTICAL_BAR_HEIGHT;
    int16_t tempF = RB04_EMS_Fahrenheit(w->celsius);

    lv_coord_t fillH = RB04_EMS_Height(scale, w->celsius);
    lv_obj_set_size(w->barFill, RB_EMS_VERTICAL_BAR_WIDTH, fillH);
    lv_obj_align(w->barFill, LV_ALIGN_CENTER, 0, bar_h / 2 - fillH / 2);

    w->band = RB04_EmsScale_Band(scale, w->celsius);
    lv_obj_set_style_bg_color(w->barFill, RB04_EMS_BandColor(w->band), 0);

    if (w->label)
    {
        char buf[24];
        snprintf(buf, sizeof(buf), "%d°", emsStatus->fahrenheit ? tempF : w->celsius);
        lv_label_set_text(w->label, buf);
    }
    if (w->triangleDirection)
        lv_obj_align(w->triangleDirection, LV_ALIGN_CENTER, RB04_EMS_BarX(index), (bar_h / 2) - fillH + 12);

    if (w->celsius > w->maxValue)
        w->maxValue = w->celsius;
    RB04_EMS_DrawMaximum(emsStatus, index);
    w->value = tempF;
}

/* Everything that depends on the scale of one kind, at once: old numbers beside new bars are a wrong reading */
static void RB04_EMS_DrawKind(RB04_EMSStatus *emsStatus, RB04_EmsBarKind kind)
{
    RB04_EMS_DrawTicks(emsStatus, kind);
    for (int i = 0; i < RB_EMS_VERTICAL_BARS_NUMBER * 2; i++)
    {
        RB04_EMSSWidget *w = &emsStatus->verticalBars[i];
        if (RB04_EMS_KindOfBar(i) != kind || w->barFill == NULL)
            continue;
        if (w->value == RB04_EMS_VALUE_INOP || w->value == RB04_EMS_VALUE_NONE)
            RB04_EMS_DrawMaximum(emsStatus, i); /* a lost probe keeps its "---" */
        else
            RB04_EMS_DrawBar(emsStatus, i);
    }
}

bool RB04_EMS_SetScale(RB04_EmsBarKind kind, const RB04_EmsScale *scale)
{
    if (!RB04_EmsScale_Valid(kind, scale))
        return false;
    if (memcmp(&emsScale[kind], scale, sizeof(*scale)) == 0)
        return true;
    if (!nvsStoreEmsScale(kind, scale))
        return false;
    emsScale[kind] = *scale;
    RB04_EMSStatus *emsStatus = (RB04_EMSStatus *)singletonConfig()->ui.ems;
    if (emsStatus != NULL)
        RB04_EMS_DrawKind(emsStatus, kind);
    return true;
}

lv_obj_t *RB04_EMS_DrawLine(lv_obj_t *parent, lv_coord_t width, lv_coord_t height, lv_coord_t x, lv_coord_t y)
{
    lv_obj_t *line = lv_obj_create(parent);
    lv_obj_set_scrollbar_mode(line, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_size(line, width, height);
    lv_obj_set_style_bg_color(line, lv_color_make(45, 45, 45), 0);
    lv_obj_set_style_border_width(line, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(line, 0, LV_PART_MAIN);
    lv_obj_align(line, LV_ALIGN_CENTER, x, y);
    lv_obj_clear_flag(line, LV_OBJ_FLAG_CLICKABLE);
    return line;
}
/*
lv_obj_t *RB04_EMS_CreateHorizontalThresholds(lv_obj_t *parent, RB04_EMSStatus *emsStatus)
{
    const int temps[] = {100, 200, 300, 350, 400};
    const lv_coord_t bar_h = RB_EMS_VERTICAL_BAR_HEIGHT;
    for (size_t i = 0; i < (sizeof(temps) / sizeof(temps[0])); i++)
    {
        int t = temps[i];
        float normalized = (t - 100) / 300.0f;
        if (normalized < 0) normalized = 0;
        if (normalized > 1) normalized = 1;
        lv_coord_t heightFromBottom = (lv_coord_t)(normalized * (float)bar_h);
        lv_coord_t y = (bar_h / 2) - heightFromBottom;
        RB04_EMS_DrawLine(parent, 440, 2, 0, y);
    }

    return NULL;
}
*/

lv_obj_t *RB04_EMS_CreateVerticalBar(lv_obj_t *parent, RB04_EMSSWidget *widget, uint8_t index)
{
    lv_coord_t x = 0;
    lv_coord_t y = 0;
    lv_coord_t w = RB_EMS_VERTICAL_BAR_WIDTH;
    lv_coord_t h = RB_EMS_VERTICAL_BAR_HEIGHT;
    lv_coord_t xpos = (lv_coord_t)(x + (index * (w + RB_EMS_VERTICAL_BAR_SPACE)) - (RB_EMS_VERTICAL_BARS_NUMBER * 2 / 2.0 * (w + RB_EMS_VERTICAL_BAR_SPACE)) + (w + RB_EMS_VERTICAL_BAR_SPACE) / 2.0);
    widget->display = RB04_EMS_DrawLine(parent, w, h, xpos, y);

    if (widget->display)
    {
        /* colored fill inside the white bar */
        lv_obj_t *barFill = lv_obj_create(widget->display);
        lv_obj_set_size(barFill, w, 0);
        lv_obj_set_style_bg_color(barFill, lv_color_make(0, 200, 0), 0);
        lv_obj_set_style_border_width(barFill, 0, LV_PART_MAIN);
        lv_obj_set_style_radius(barFill, 0, LV_PART_MAIN);
        lv_obj_align(barFill, LV_ALIGN_BOTTOM_MID, 0, 0);
        lv_obj_clear_flag(barFill, LV_OBJ_FLAG_CLICKABLE);
        widget->barFill = barFill;

        /* value label below each bar */
        widget->label = lv_label_create(parent);
        lv_label_set_text(widget->label, "--");
        lv_obj_set_style_text_color(widget->label, lv_color_make(255, 255, 255), 0);
        lv_obj_align(widget->label, LV_ALIGN_CENTER, xpos, -y - h / 2 - 14);

        /* Determine logical sensor for this position and label appropriately. */
        int sensorIndex = index / 2; /* 0-based */
        int isCHT = RB04_EMS_KindOfBar(index) == RB04_EMS_CHT;

        lv_obj_t *title = lv_label_create(parent);
        char titleString[10];
        if (isCHT)
        {
            snprintf(titleString, sizeof(titleString), "CHT%d", sensorIndex + 1);
        }
        else
        {
            snprintf(titleString, sizeof(titleString), "EGT%d", sensorIndex + 1);
        }
        lv_label_set_text(title, titleString);
        lv_obj_set_style_text_color(title, lv_color_make(255, 255, 255), 0);
        lv_obj_align(title, LV_ALIGN_CENTER, xpos, y + h / 2 + 14);

        widget->value = RB04_EMS_VALUE_NONE; /* sentinel: force first update */

        /* triangle indicator above current value */
        widget->triangleDirection = lv_label_create(parent);

        lv_obj_set_style_text_color(widget->triangleDirection, lv_color_make(255, 255, 255), 0);
        lv_obj_set_style_text_font(widget->triangleDirection, &lv_font_montserrat_32, 0);
        lv_obj_clear_flag(widget->triangleDirection, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_align(widget->triangleDirection, LV_ALIGN_CENTER, xpos, -(h / 2));

        /* per-bar max indicator (hidden initially) */
        widget->maxLine = lv_obj_create(parent);
        lv_obj_set_size(widget->maxLine, w, 3);
        lv_obj_set_style_bg_color(widget->maxLine, lv_color_make(255, 255, 255), 0);
        lv_obj_set_style_border_width(widget->maxLine, 0, LV_PART_MAIN);
        lv_obj_set_style_radius(widget->maxLine, 0, LV_PART_MAIN);
        lv_obj_clear_flag(widget->maxLine, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_flag(widget->maxLine, LV_OBJ_FLAG_HIDDEN);
        lv_obj_align(widget->maxLine, LV_ALIGN_CENTER, xpos, -(h / 2));
        widget->maxValue = RB04_EMS_VALUE_NONE;
    }

    return widget->display;
}

lv_obj_t *RB04_EMS_CreateScreen(lv_obj_t *parent, RB02_Status *status)
{
    // RB02_GUIHelpers_CreateBase(parent, &EMSBackground); // DEMO
    // return NULL;

    if (status->ui.ems == NULL)
    {
        status->ui.ems = lv_mem_alloc(sizeof(RB04_EMSStatus));
        if (status->ui.ems != NULL)
        {
            lv_memset_00(status->ui.ems, sizeof(RB04_EMSStatus));
        }
    }

    RB04_EMSStatus *emsStatus = (RB04_EMSStatus *)status->ui.ems;

    nvsRestoreEmsScale(RB04_EMS_CHT, &emsScale[RB04_EMS_CHT]);
    nvsRestoreEmsScale(RB04_EMS_EGT, &emsScale[RB04_EMS_EGT]);
    emsStatus->fahrenheit = status->ui.displayFarenheit;

    /* Use the embedded EMS background image as the base to be pixel-perfect */

    /* Header text on top of background */
    lv_obj_t *title = lv_label_create(parent);
    lv_label_set_text(title, "RB-04");
    lv_obj_set_style_text_color(title, lv_color_make(255, 255, 255), 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, -6);

    lv_obj_t *unit = lv_label_create(parent);
    emsStatus->unit = unit;
    lv_label_set_text(unit, emsStatus->fahrenheit ? "FAHRENHEIT" : "CELSIUS");
    lv_obj_set_style_text_color(unit, lv_color_make(255, 255, 255), 0);
    lv_obj_align(unit, LV_ALIGN_TOP_MID, 0, 6);

    emsStatus->topLeft.display = lv_label_create(parent);
    lv_label_set_text(emsStatus->topLeft.display, "0°");
    lv_obj_set_style_text_font(emsStatus->topLeft.display, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(emsStatus->topLeft.display, lv_color_make(255, 255, 255), 0);
    lv_obj_align(emsStatus->topLeft.display, LV_ALIGN_TOP_MID, -65, 14);

    emsStatus->topLeft.label = lv_label_create(parent);
    lv_label_set_text(emsStatus->topLeft.label, "OIL");
    lv_obj_set_style_text_color(emsStatus->topLeft.label, lv_color_make(255, 255, 255), 0);
    lv_obj_align(emsStatus->topLeft.label, LV_ALIGN_TOP_MID, -65, 2);

    emsStatus->topRight.display = lv_label_create(parent);
    lv_label_set_text(emsStatus->topRight.display, "0");
    lv_obj_set_style_text_font(emsStatus->topRight.display, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(emsStatus->topRight.display, lv_color_make(255, 255, 255), 0);
    lv_obj_align(emsStatus->topRight.display, LV_ALIGN_TOP_MID, 65, 14);

    emsStatus->topRight.label = lv_label_create(parent);
    lv_label_set_text(emsStatus->topRight.label, "MAP");
    lv_obj_set_style_text_color(emsStatus->topRight.label, lv_color_make(255, 255, 255), 0);
    lv_obj_align(emsStatus->topRight.label, LV_ALIGN_TOP_MID, 65, 2);

    emsStatus->bottomLeft.display = lv_label_create(parent);
    lv_label_set_text(emsStatus->bottomLeft.display, "0°");
    lv_obj_set_style_text_font(emsStatus->bottomLeft.display, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(emsStatus->bottomLeft.display, lv_color_make(255, 255, 255), 0);
    lv_obj_align(emsStatus->bottomLeft.display, LV_ALIGN_BOTTOM_MID, -65, -2);

    emsStatus->bottomLeft.label = lv_label_create(parent);
    lv_label_set_text(emsStatus->bottomLeft.label, "OUT TEMP.");
    lv_obj_set_style_text_color(emsStatus->bottomLeft.label, lv_color_make(255, 255, 255), 0);
    lv_obj_align(emsStatus->bottomLeft.label, LV_ALIGN_BOTTOM_MID, -65, -48);

    emsStatus->bottomRight.display = lv_label_create(parent);
    lv_label_set_text(emsStatus->bottomRight.display, "0");
    lv_obj_set_style_text_font(emsStatus->bottomRight.display, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(emsStatus->bottomRight.display, lv_color_make(255, 255, 255), 0);
    lv_obj_align(emsStatus->bottomRight.display, LV_ALIGN_BOTTOM_MID, 65, -2);

    emsStatus->bottomRight.label = lv_label_create(parent);
    lv_label_set_text(emsStatus->bottomRight.label, "RPM");
    lv_obj_set_style_text_color(emsStatus->bottomRight.label, lv_color_make(255, 255, 255), 0);
    lv_obj_align(emsStatus->bottomRight.label, LV_ALIGN_BOTTOM_MID, 65, -48);

    /* Create the 8 vertical bars as children of the background so they align
     * directly over the artwork. */
    for (uint8_t x = 0; x < RB_EMS_VERTICAL_BARS_NUMBER * 2; x++)
    {
        RB04_EMS_CreateVerticalBar(parent, &(emsStatus->verticalBars[x]), x);
    }

    /* The scale labels: CHT on the left, EGT on the right */
    for (int kind = RB04_EMS_CHT; kind <= RB04_EMS_EGT; kind++)
    {
        for (int i = 0; i < RB_EMS_TICKS; i++)
        {
            lv_obj_t *l = lv_label_create(parent);
            lv_obj_set_style_text_color(l, lv_color_make(255, 255, 255), 0);
            emsStatus->ticks[kind][i] = l;
        }
        RB04_EMS_DrawTicks(emsStatus, (RB04_EmsBarKind)kind);
    }

    return parent;
}

/* One of the four numbers, redrawn only when it changes */
static void RB04_EMS_SetNumber(RB04_EMSSWidget *w, uint8_t available, int32_t value, uint8_t isTemperature, uint8_t fahrenheit)
{
    if (w->display == NULL)
        return;
    if (!available)
    {
        if (w->value != RB04_EMS_VALUE_INOP)
        {
            lv_label_set_text(w->display, "---");
            w->value = RB04_EMS_VALUE_INOP;
        }
        return;
    }
    if (w->value == (int16_t)value)
        return;
    char buf[24];
    if (isTemperature && fahrenheit)
        snprintf(buf, sizeof(buf), "%d°", (int)(value * 9.0f / 5.0f + 32.0f + 0.5f));
    else if (isTemperature)
        snprintf(buf, sizeof(buf), "%d°", (int)value);
    else
        snprintf(buf, sizeof(buf), "%d", (int)value);
    lv_label_set_text(w->display, buf);
    w->value = (int16_t)value;
}

void RB04_EMS_Tick(RB02_Status *status, RB04_EMSData *newEmsData)
{
    if (status == NULL || newEmsData == NULL)
        return;

    RB04_EMSStatus *emsStatus = (RB04_EMSStatus *)status->ui.ems;
    if (emsStatus == NULL)
        return;
    uint8_t fahrenheit = status->ui.displayFarenheit;
    if (fahrenheit != emsStatus->fahrenheit)
    {
        /* Changed in the settings: no number may stay in the other unit */
        emsStatus->fahrenheit = fahrenheit;
        if (emsStatus->unit)
            lv_label_set_text(emsStatus->unit, fahrenheit ? "FAHRENHEIT" : "CELSIUS");
        emsStatus->topLeft.value = RB04_EMS_VALUE_NONE;
        emsStatus->bottomLeft.value = RB04_EMS_VALUE_NONE;
        RB04_EMS_DrawKind(emsStatus, RB04_EMS_CHT);
        RB04_EMS_DrawKind(emsStatus, RB04_EMS_EGT);
    }
    uint16_t available = newEmsData->emsAvailable;
    RB04_EMS_SetNumber(&emsStatus->topLeft, RB04_EMS_AVAILABLE(available, RB04_EMS_FIELD_OIL_T), newEmsData->oilTemperature, 1, fahrenheit);
    RB04_EMS_SetNumber(&emsStatus->topRight, RB04_EMS_AVAILABLE(available, RB04_EMS_FIELD_MAP), newEmsData->manifoldPressure, 0, fahrenheit);
    RB04_EMS_SetNumber(&emsStatus->bottomLeft, RB04_EMS_AVAILABLE(available, RB04_EMS_FIELD_OUT_T), newEmsData->outTemperature, 1, fahrenheit);
    RB04_EMS_SetNumber(&emsStatus->bottomRight, RB04_EMS_AVAILABLE(available, RB04_EMS_FIELD_RPM), newEmsData->rpm, 0, fahrenheit);

    for (int i = 0; i < RB_EMS_VERTICAL_BARS_NUMBER * 2; i++)
    {
        RB04_EMSSWidget *w = &emsStatus->verticalBars[i];
        if (w == NULL || w->barFill == NULL)
            continue;

        int sensor = i / 2; /* logical sensor index 0..(N-1) */
        RB04_EmsBarKind kind = RB04_EMS_KindOfBar(i);
        int isCHT = kind == RB04_EMS_CHT;
        int16_t tempC;
        if (isCHT)
            tempC = newEmsData->chtCelsius[sensor];
        else
            tempC = newEmsData->egtCelsius[sensor];
        uint8_t probeAvailable = RB04_EMS_AVAILABLE(isCHT ? newEmsData->chtAvailable : newEmsData->egtAvailable, sensor);

        /* Lost probe: an empty bar, "---" and no trend, kept until it reads again.
         * The maximum line stays: it is what the probe saw before. */
        if (!probeAvailable)
        {
            if (w->value != RB04_EMS_VALUE_INOP)
            {
                lv_obj_set_size(w->barFill, RB_EMS_VERTICAL_BAR_WIDTH, 0);
                if (w->label)
                    lv_label_set_text(w->label, "---");
                if (w->triangleDirection)
                    lv_label_set_text(w->triangleDirection, "");
                w->value = RB04_EMS_VALUE_INOP;
            }
            continue;
        }

        int16_t tempF = RB04_EMS_Fahrenheit(tempC);
        w->celsius = tempC;

        /* Optimization: skip redraw for small fluctuations (<4°F), never for another colour */
        if (w->value != 0 && w->value != RB04_EMS_VALUE_INOP && w->band == RB04_EmsScale_Band(&emsScale[kind], tempC))
        {
            int16_t d = tempF - w->value;
            if (d < 0)
                d = -d;
            if (d < 4)
            {
                w->valueAverage = (w->valueAverage * 10 + tempF) / 11.0f;
                continue; /* no significant change */
            }
        }

        RB04_EMS_DrawBar(emsStatus, i);
        if (w->triangleDirection)
        {
            if (w->valueAverage > tempF + 10)
                lv_label_set_text(w->triangleDirection, LV_SYMBOL_DOWN);
            else if (w->valueAverage < tempF - 10)
                lv_label_set_text(w->triangleDirection, LV_SYMBOL_UP);
            else
                lv_label_set_text(w->triangleDirection, "="); /* hide if no change */
        }

        w->valueAverage = (w->valueAverage * 10 + tempF) / 11.0f;
    }
}
void RB04_EMS_Touch_N(void *status)
{
}
void RB04_EMS_Touch_S(void *status)
{
}
void RB04_EMS_Touch_W(void *status)
{
}
void RB04_EMS_Touch_E(void *status)
{
}
#endif