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
 * RB02_CompassSetup.c
 * Settings -> Compass (RB_ENABLE_MAG): diagnostics and the calibration,
 * alignment, mounting and offset buttons. The buttons send commands to the
 * compass service; the labels show its snapshot, refreshed a few times a
 * second while the settings page is open. The procedure is in
 * docs/compass-calibration.md.
 */
#include "RB02_CompassSetup.h"
#ifdef RB_ENABLE_MAG
#include "RB02_CompassService.h"
#include <math.h>
#include <stdio.h>

#define RB02_COMPASS_SETUP_REFRESH_US 300000

static lv_obj_t *labelChip;
static lv_obj_t *labelRaw;
static lv_obj_t *labelCalOffset;
static lv_obj_t *labelCalScale;
static lv_obj_t *labelCalInfo;
static lv_obj_t *labelHeading;
static lv_obj_t *labelGate;
static lv_obj_t *labelCalStatus;
static lv_obj_t *labelCalButton;
static lv_obj_t *buttonAccept;
static lv_obj_t *labelMounting;
static lv_obj_t *labelOffset;
static lv_obj_t *labelVariation;
static int64_t lastRefresh = 0;

static void command_clicked(lv_event_t *e)
{
    RB02_CompassService_Command((RB02_CompassCommand)(uintptr_t)lv_event_get_user_data(e));
}

static void calibrate_clicked(lv_event_t *e)
{
    (void)e;
    RB02_CompassSnapshot s;
    RB02_CompassService_Snapshot(&s);
    /* One button: start, or cancel/reject whatever is in progress */
    if (s.calState == RB02_COMPASS_CAL_IDLE)
        RB02_CompassService_Command(RB02_COMPASS_CMD_CAL_START);
    else
        RB02_CompassService_Command(RB02_COMPASS_CMD_CAL_CANCEL);
}

static lv_obj_t *info_label(lv_obj_t *parent, int *lineY)
{
    lv_obj_t *label = lv_label_create(parent);
    lv_obj_set_size(label, 320, 20);
    lv_obj_align(label, LV_ALIGN_CENTER, 0, *lineY);
    lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(label, lv_color_white(), 0);
    lv_label_set_text(label, "");
    *lineY += 24;
    return label;
}

static lv_obj_t *button(lv_obj_t *parent, int x, int lineY, const char *text, lv_event_cb_t cb, uintptr_t cmd,
                        lv_obj_t **labelOut)
{
    lv_obj_t *btn = lv_btn_create(parent);
    lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, (void *)cmd);
    lv_obj_align(btn, LV_ALIGN_CENTER, x, lineY);
    lv_obj_t *label = lv_label_create(btn);
    lv_label_set_text(label, text);
    lv_obj_center(label);
    if (labelOut)
        *labelOut = label;
    return btn;
}

void RB02_CompassSetup_Create(lv_obj_t *parent, int *lineY)
{
    lv_obj_t *title = info_label(parent, lineY);
    lv_label_set_text(title, "COMPASS");
    *lineY += 8;

    labelChip = info_label(parent, lineY);
    labelRaw = info_label(parent, lineY);
    labelCalOffset = info_label(parent, lineY);
    labelCalScale = info_label(parent, lineY);
    labelCalInfo = info_label(parent, lineY);
    labelHeading = info_label(parent, lineY);
    labelGate = info_label(parent, lineY);
    labelCalStatus = info_label(parent, lineY);
    *lineY += 20;

    button(parent, 0, *lineY, "CALIBRATE", calibrate_clicked, 0, &labelCalButton);
    *lineY += 60;
    buttonAccept = button(parent, 0, *lineY, "ACCEPT CALIBRATION", command_clicked, RB02_COMPASS_CMD_CAL_ACCEPT, NULL);
    lv_obj_add_flag(buttonAccept, LV_OBJ_FLAG_HIDDEN);
    *lineY += 60;
    button(parent, 0, *lineY, "ALIGN TO GPS", command_clicked, RB02_COMPASS_CMD_ALIGN_GPS, NULL);
    *lineY += 60;
    button(parent, 0, *lineY, "RESET CALIBRATION", command_clicked, RB02_COMPASS_CMD_CAL_RESET, NULL);
    *lineY += 60;
    button(parent, 0, *lineY, "MOUNTING", command_clicked, RB02_COMPASS_CMD_MOUNT_NEXT, &labelMounting);
    *lineY += 60;

    labelOffset = info_label(parent, lineY);
    *lineY += 16;
    button(parent, -60, *lineY, "-1", command_clicked, RB02_COMPASS_CMD_OFFSET_MINUS, NULL);
    button(parent, 60, *lineY, "+1", command_clicked, RB02_COMPASS_CMD_OFFSET_PLUS, NULL);
    *lineY += 60;

    labelVariation = info_label(parent, lineY);
    *lineY += 16;
    button(parent, -60, *lineY, "-0.5", command_clicked, RB02_COMPASS_CMD_VAR_MINUS, NULL);
    button(parent, 60, *lineY, "+0.5", command_clicked, RB02_COMPASS_CMD_VAR_PLUS, NULL);
    *lineY += 60;

    lastRefresh = 0;
    RB02_CompassSetup_Tick();
}

void RB02_CompassSetup_Tick(void)
{
    if (labelChip == NULL)
        return;
    int64_t now = esp_timer_get_time();
    if (lastRefresh != 0 && now - lastRefresh < RB02_COMPASS_SETUP_REFRESH_US)
        return;
    lastRefresh = now;

    RB02_CompassSnapshot s;
    RB02_CompassService_Snapshot(&s);
    char buf[64];

    if (s.chipName == NULL)
        snprintf(buf, sizeof(buf), "Chip: NO CHIP");
    else
        snprintf(buf, sizeof(buf), "Chip: %s @0x%02X %s err %lu", s.chipName, s.chipAddr,
                 s.chipPresent ? "" : "LOST", (unsigned long)s.readErrors);
    lv_label_set_text(labelChip, buf);

    if (s.haveRaw)
        snprintf(buf, sizeof(buf), "Raw uT %.1f %.1f %.1f |B| %.1f", s.raw[0], s.raw[1], s.raw[2], s.rawNorm);
    else
        snprintf(buf, sizeof(buf), "Raw uT ---");
    lv_label_set_text(labelRaw, buf);

    const RB02_CompassSettings *st = &s.settings;
    if (st->cal.valid)
    {
        snprintf(buf, sizeof(buf), "Offset %.1f %.1f %.1f", st->cal.offset[0], st->cal.offset[1], st->cal.offset[2]);
        lv_label_set_text(labelCalOffset, buf);
        snprintf(buf, sizeof(buf), "Scale %.1f %.1f %.1f", st->cal.scale[0], st->cal.scale[1], st->cal.scale[2]);
        lv_label_set_text(labelCalScale, buf);
        if (st->calDate != 0)
            snprintf(buf, sizeof(buf), "Residual %.1f%% n %u %04lu-%02lu-%02lu", st->calResidualPct, st->calSamples,
                     (unsigned long)(st->calDate / 10000), (unsigned long)(st->calDate / 100 % 100),
                     (unsigned long)(st->calDate % 100));
        else
            snprintf(buf, sizeof(buf), "Residual %.1f%% n %u", st->calResidualPct, st->calSamples);
        lv_label_set_text(labelCalInfo, buf);
    }
    else
    {
        lv_label_set_text(labelCalOffset, "NOT CALIBRATED");
        lv_label_set_text(labelCalScale, "");
        lv_label_set_text(labelCalInfo, "");
    }

    if (s.valid)
        snprintf(buf, sizeof(buf), "MAG %03.0f  P %.0f R %.0f", s.heading, s.pitch, s.roll);
    else
        snprintf(buf, sizeof(buf), "MAG ---  P %.0f R %.0f", s.pitch, s.roll);
    lv_label_set_text(labelHeading, buf);
    snprintf(buf, sizeof(buf), "%s  drops %lu  %s", s.valid ? "VALID" : "INVALID", (unsigned long)s.gateDrops,
             RB02_Compass_GateName(s.lastGate));
    lv_label_set_text(labelGate, buf);

    switch (s.calState)
    {
    case RB02_COMPASS_CAL_COLLECTING:
        if (s.calSamples == 0 && s.calOnGround > 0)
            snprintf(buf, sizeof(buf), "CAL: NEED GPS > %.0f KM/H", RB02_COMPASS_CAL_MIN_SPEED_KMH);
        else
            snprintf(buf, sizeof(buf), "CAL: coverage %u%%  samples %u", s.calCoverage, s.calSamples);
        lv_label_set_text(labelCalButton, "CANCEL CALIBRATION");
        lv_obj_add_flag(buttonAccept, LV_OBJ_FLAG_HIDDEN);
        break;
    case RB02_COMPASS_CAL_FIT_READY:
        snprintf(buf, sizeof(buf), "FIT OK residual %.1f%%  n %u", s.fitResidual, s.calSamples);
        lv_label_set_text(labelCalButton, "REJECT");
        lv_obj_clear_flag(buttonAccept, LV_OBJ_FLAG_HIDDEN);
        break;
    case RB02_COMPASS_CAL_FIT_REJECTED:
        if (isnan(s.fitResidual))
            snprintf(buf, sizeof(buf), "FIT REJECTED: %s", RB02_Compass_FitName(s.fitResult));
        else
            snprintf(buf, sizeof(buf), "FIT REJECTED: %s %.1f%%", RB02_Compass_FitName(s.fitResult), s.fitResidual);
        lv_label_set_text(labelCalButton, "CLOSE");
        lv_obj_add_flag(buttonAccept, LV_OBJ_FLAG_HIDDEN);
        break;
    case RB02_COMPASS_CAL_IDLE:
    default:
        snprintf(buf, sizeof(buf), "%s", s.alignRefused ? "ALIGN REFUSED: level, GPS, MAG valid" : "");
        lv_label_set_text(labelCalButton, "CALIBRATE");
        lv_obj_add_flag(buttonAccept, LV_OBJ_FLAG_HIDDEN);
        break;
    }
    lv_label_set_text(labelCalStatus, buf);

    snprintf(buf, sizeof(buf), "MOUNTING: %s", RB02_Compass_MountName(st->mounting));
    lv_label_set_text(labelMounting, buf);
    snprintf(buf, sizeof(buf), "Heading offset %+.0f", st->headingOffset);
    lv_label_set_text(labelOffset, buf);
    snprintf(buf, sizeof(buf), "Variation %.1f %s", fabsf(st->variationEast), st->variationEast < 0 ? "W" : "E");
    lv_label_set_text(labelVariation, buf);
}
#endif
