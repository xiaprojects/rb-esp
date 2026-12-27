/**
 * This file is part of RB.
 *
 * Copyright (C) 2024 XIAPROJECTS SRL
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
/*
 * The console: one list with the $RBDIA messages of the connected nodes and this
 * device's own log, both kept in RB02_RBDia.c. For a person only.
 *
 * One row per line, last changed first: who (the node's component, MAIN or BLE for
 * this device), the text, and how long ago it was last heard.
 */
#include "RB02_Console.h"
#ifdef RB_ENABLE_CONSOLE
#include <stdio.h>
#include "esp_timer.h"
#include "RB02_RBDia.h"
#include "RB02_Screen.h"

#define CONSOLE_ROWS (2 * RB02_RBDIA_COMPONENTS)
#define CONSOLE_GAP 6
#define CONSOLE_LIST_Y 82

#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_35
// Drawn reduced 3:2, so larger here
#define CONSOLE_FONT &lv_font_montserrat_24
#define CONSOLE_WHO_WIDTH 84
#define CONSOLE_AGE_WIDTH 60
#else
#define CONSOLE_FONT &lv_font_montserrat_16
#define CONSOLE_WHO_WIDTH 56
#define CONSOLE_AGE_WIDTH 42
#endif

#ifdef RB_02_DISPLAY_IS_SQUARE
#define CONSOLE_LIST_WIDTH (RB_SCREEN_WIDTH - 40)
#define CONSOLE_LIST_HEIGHT (RB_SCREEN_HEIGHT - CONSOLE_LIST_Y - 20)
#else
// Inside a round panel from its first row to its last
#define CONSOLE_LIST_WIDTH 340
#define CONSOLE_LIST_HEIGHT (RB_SCREEN_HEIGHT - CONSOLE_LIST_Y - 78)
#endif
// Right of the rows, for the scroll bar
#define CONSOLE_SCROLLBAR 14
#define CONSOLE_TEXT_WIDTH (CONSOLE_LIST_WIDTH - CONSOLE_WHO_WIDTH - CONSOLE_AGE_WIDTH - 2 * CONSOLE_GAP)

typedef struct
{
    lv_obj_t *row;
    lv_obj_t *who;
    lv_obj_t *text;
    lv_obj_t *age;
} ConsoleRow;

static RB02_RBDiaLog consoleLog;
static ConsoleRow consoleRows[CONSOLE_ROWS];
static lv_obj_t *consoleSummary = NULL;
static uint32_t consoleShownVersion[2];
static int64_t consoleShownTick = 0;

/* From any task: it only stores the line, RB02_Console_Tick() draws it */
void RB02_Console_AppendLog(uint8_t sourceId, uint8_t logLevel, const char *string)
{
    RB02_RBDia_Append(&consoleLog, logLevel, sourceId == RB02_LOG_BLE ? "BLE" : "MAIN", string, esp_timer_get_time());
}

static lv_obj_t *RB02_Console_Label(lv_obj_t *parent, const lv_font_t *font, lv_text_align_t align)
{
    lv_obj_t *label = lv_label_create(parent);
    lv_obj_set_style_text_font(label, font, 0);
    lv_obj_set_style_text_align(label, align, 0);
    lv_obj_set_style_text_color(label, lv_color_white(), 0);
    lv_label_set_text(label, "");
    return label;
}

lv_obj_t *RB02_Console_CreateScreen(lv_obj_t *parent)
{
    if (parent == NULL)
        return NULL;
    // The positions below are from the edge of the panel
    lv_obj_set_style_pad_all(parent, 0, 0);

    lv_obj_t *label = RB02_Console_Label(parent, &lv_font_montserrat_14, LV_TEXT_ALIGN_CENTER);
    lv_label_set_text(label, RB_PRODUCT_TITLE);
    lv_obj_align(label, LV_ALIGN_TOP_MID, 0, 8);

    label = RB02_Console_Label(parent, &lv_font_montserrat_24, LV_TEXT_ALIGN_CENTER);
    lv_label_set_text(label, "CONSOLE");
    lv_obj_align(label, LV_ALIGN_TOP_MID, 0, 26);

    consoleSummary = RB02_Console_Label(parent, CONSOLE_FONT, LV_TEXT_ALIGN_CENTER);
    lv_obj_align(consoleSummary, LV_ALIGN_TOP_MID, 0, 54);

    lv_obj_t *list = lv_obj_create(parent);
    lv_obj_set_size(list, CONSOLE_LIST_WIDTH + CONSOLE_SCROLLBAR, CONSOLE_LIST_HEIGHT);
    lv_obj_align(list, LV_ALIGN_TOP_MID, CONSOLE_SCROLLBAR / 2, CONSOLE_LIST_Y);
    lv_obj_set_style_bg_opa(list, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(list, 0, 0);
    lv_obj_set_style_radius(list, 0, 0);
    lv_obj_set_style_pad_all(list, 0, 0);
    lv_obj_set_style_pad_right(list, 2, LV_PART_SCROLLBAR);
    lv_obj_set_style_pad_row(list, CONSOLE_GAP, 0);
    lv_obj_set_flex_flow(list, LV_FLEX_FLOW_COLUMN);
    // A drag scrolls the list; a tap goes on to the tab, which changes screen
    lv_obj_set_scroll_dir(list, LV_DIR_VER);
    lv_obj_clear_flag(list, LV_OBJ_FLAG_SCROLL_CHAIN);
    lv_obj_add_flag(list, LV_OBJ_FLAG_EVENT_BUBBLE);

    for (int i = 0; i < CONSOLE_ROWS; i++)
    {
        ConsoleRow *r = &consoleRows[i];
        r->row = lv_obj_create(list);
        lv_obj_remove_style_all(r->row);
        lv_obj_set_size(r->row, CONSOLE_LIST_WIDTH, LV_SIZE_CONTENT);
        lv_obj_clear_flag(r->row, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(r->row, LV_OBJ_FLAG_HIDDEN);

        r->who = RB02_Console_Label(r->row, CONSOLE_FONT, LV_TEXT_ALIGN_LEFT);
        lv_obj_set_width(r->who, CONSOLE_WHO_WIDTH);

        r->text = RB02_Console_Label(r->row, CONSOLE_FONT, LV_TEXT_ALIGN_LEFT);
        lv_label_set_long_mode(r->text, LV_LABEL_LONG_WRAP);
        lv_obj_set_width(r->text, CONSOLE_TEXT_WIDTH);
        lv_obj_set_x(r->text, CONSOLE_WHO_WIDTH + CONSOLE_GAP);

        r->age = RB02_Console_Label(r->row, CONSOLE_FONT, LV_TEXT_ALIGN_RIGHT);
        lv_obj_set_width(r->age, CONSOLE_AGE_WIDTH);
        lv_obj_set_x(r->age, CONSOLE_LIST_WIDTH - CONSOLE_AGE_WIDTH);
        lv_obj_set_style_text_color(r->age, lv_color_make(150, 150, 150), 0);
    }
    return list;
}

static lv_color_t RB02_Console_LevelColor(uint8_t level)
{
    if (level == RB02_RBDIA_ERROR)
        return lv_color_make(255, 70, 70);
    if (level == RB02_RBDIA_WARNING)
        return lv_color_make(255, 190, 0);
    return lv_color_make(220, 220, 220);
}

/* While its tab is shown: redraws on a new line, and each second for the ages */
void RB02_Console_Tick(void)
{
    if (consoleSummary == NULL)
        return;
    int64_t now = esp_timer_get_time();
    // Read before the copy: a line stored in between is drawn again, never missed
    uint32_t nodes = RB02_RBDia_Log()->version;
    uint32_t device = consoleLog.version;
    if (consoleShownTick != 0 && nodes == consoleShownVersion[0] && device == consoleShownVersion[1] &&
        now - consoleShownTick < 1000000)
        return;

    static RB02_RBDiaEntry entries[CONSOLE_ROWS]; // 1.5 KB: not on the LVGL task's stack
    int count = RB02_RBDia_SnapshotBoth(RB02_RBDia_Log(), &consoleLog, entries);
    if (count < 0)
        return; // a line is being stored: next tick
    consoleShownVersion[0] = nodes;
    consoleShownVersion[1] = device;
    consoleShownTick = now;

    int warnings = 0;
    int errors = 0;
    char buf[RB02_RBDIA_TEXT_MAX + 16];
    for (int i = 0; i < CONSOLE_ROWS; i++)
    {
        const ConsoleRow *r = &consoleRows[i];
        if (i >= count)
        {
            lv_obj_add_flag(r->row, LV_OBJ_FLAG_HIDDEN);
            continue;
        }
        const RB02_RBDiaEntry *e = &entries[i];
        warnings += e->level == RB02_RBDIA_WARNING;
        errors += e->level == RB02_RBDIA_ERROR;

        lv_color_t color = RB02_Console_LevelColor(e->level);
        lv_obj_set_style_text_color(r->who, color, 0);
        lv_obj_set_style_text_color(r->text, color, 0);
        lv_label_set_text(r->who, e->component);
        // The level in words as well: colour alone is not enough to read
        snprintf(buf, sizeof(buf), "%s%s",
                 e->level == RB02_RBDIA_ERROR ? "ERROR " : e->level == RB02_RBDIA_WARNING ? "WARN " : "", e->text);
        lv_label_set_text(r->text, buf);

        long age = (long)((now - e->tickUs) / 1000000);
        if (age < 0)
            age = 0;
        if (age < 100)
            snprintf(buf, sizeof(buf), "%lds", age);
        else if (age < 6000)
            snprintf(buf, sizeof(buf), "%ldm", age / 60);
        else
            snprintf(buf, sizeof(buf), "%ldh", age / 3600);
        lv_label_set_text(r->age, buf);
        lv_obj_clear_flag(r->row, LV_OBJ_FLAG_HIDDEN);
    }

    // Rows below the end of the list count too
    if (errors + warnings == 0)
        snprintf(buf, sizeof(buf), "No warnings");
    else
        snprintf(buf, sizeof(buf), "Errors %d  Warnings %d", errors, warnings);
    lv_label_set_text(consoleSummary, buf);
    lv_obj_set_style_text_color(consoleSummary,
                                RB02_Console_LevelColor(errors ? RB02_RBDIA_ERROR : warnings ? RB02_RBDIA_WARNING : RB02_RBDIA_INFO), 0);
}
#endif
