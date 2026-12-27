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

 * This source is part of the project RB:
 * 01 -> Display with Synthetic vision, Autopilot and ADSB
 * 02 -> Display with SixPack
 * 03 -> Display with Autopilot, ADSB, Radio, Flight Computer
 * 04 -> Display with EMS: Engine monitoring system
 * 05 -> Display with Stratux BLE Traffic
 * 06 -> Display with Android 6.25" 7" 8" 10" 10.2"
 * 07 -> Display with Stratux BLE Traffic composed by RB-05 + RB-03 in the same box
 * 08 -> Voice Recognition Box with LLM and Natural speaking and Voice Recorder
 * 09 -> Remote display SLAVE: attitude and air data from RB-Sim or RB-01 over USB
 * Cloud -> Cloud services for RB devices, including flight data recording, flight data analysis, flight sharing and more
 *
 * Community edition will be free for all builders and personal use as defined by the licensing model
 * Dual licensing for commercial agreement is available
 *
 * More about in https://www.rbavionics.com and Discord community
 *
 */

#pragma once
/*
 * What the console screen shows (RB02_Console.c), behind RB_ENABLE_CONSOLE:
 * the $RBDIA messages of the connected nodes and this device's own log.
 *
 * $RBDIA,<level>,<component>,<text>*hh   (rb-remote-sensor docs/protocol.md)
 *   level      0 info, 1 warning, 2 error
 *   component  1 to 5 of [A-Z0-9]: SYS, I2C, ACC, MAG, BARO, PITOT, ATT, GNSS, EGT1...
 *   text       up to 62 characters, a comma sent as ';'
 *   checksum   mandatory
 *
 * One row per component keeps its latest line; RB02_RBDIA_COMPONENTS rows at
 * most, the one not heard for longest makes way for a new component. The device's
 * log (RB02_RBDia_Append()) keeps its last RB02_RBDIA_COMPONENTS lines instead.
 *
 * A node repeats its whole report every 10 s: a repeated line only renews its
 * age, it does not count as a change, so it does not push the others down.
 *
 * Nothing may decide whether data is valid from these: that is the presence of
 * the data sentences.
 *
 * The parser and the store have no LVGL, so the host tests compile them alone.
 */
#include <stdint.h>
#include <stddef.h>
#include "RB02_Defines.h"
#ifdef RB_ENABLE_CONSOLE

#define RB02_RBDIA_COMPONENTS 8
#define RB02_RBDIA_COMPONENT_MAX 5
#define RB02_RBDIA_TEXT_MAX 62

#define RB02_RBDIA_INFO 0
#define RB02_RBDIA_WARNING 1
#define RB02_RBDIA_ERROR 2

typedef struct
{
    char component[RB02_RBDIA_COMPONENT_MAX + 1];
    char text[RB02_RBDIA_TEXT_MAX + 1];
    uint8_t level;
    uint32_t sequence; /* 0: empty slot; higher was heard later */
    uint32_t changed;  /* sequence when the level or the text last changed */
    int64_t tickUs;    /* when it was last heard, esp_timer_get_time() */
    int64_t changedUs; /* when the level or the text last changed */
} RB02_RBDiaEntry;

typedef struct
{
    RB02_RBDiaEntry entry[RB02_RBDIA_COMPONENTS];
    uint32_t sequence;
    /* Even when the entries are stable, odd while a line is being stored: the
     * USB or Bluetooth task writes, the LVGL task reads with RB02_RBDia_Snapshot() */
    volatile uint32_t version;
} RB02_RBDiaLog;

/* Every valid $RBDIA in data[0..len), which need not be NUL terminated. A bad
 * checksum, level, component or an empty text drops that sentence. Returns the
 * number stored. */
uint8_t RB02_RBDia_Parse(RB02_RBDiaLog *log, const uint8_t *data, size_t len, int64_t nowUs);

/* One line of the device's own log, always a row of its own unless it repeats the
 * last one. component and text are NUL terminated and cut to their maximum. */
void RB02_RBDia_Append(RB02_RBDiaLog *log, uint8_t level, const char *component, const char *text, int64_t nowUs);

/* A consistent copy of the stored lines, last changed first. Returns how many, 0 to
 * max, or -1 when a line was being stored all along: try again next tick.
 * *version, if not NULL, is the store version the copy is of. */
int RB02_RBDia_Snapshot(const RB02_RBDiaLog *log, RB02_RBDiaEntry *out, uint8_t max, uint32_t *version);

/* Both logs in one list, last changed first. out holds 2 * RB02_RBDIA_COMPONENTS.
 * Returns how many, or -1 as RB02_RBDia_Snapshot(). */
int RB02_RBDia_SnapshotBoth(const RB02_RBDiaLog *a, const RB02_RBDiaLog *b, RB02_RBDiaEntry *out);

/* The nodes' messages, fed by RB_Usb.c and NMEA_ParseSentences() */
RB02_RBDiaLog *RB02_RBDia_Log(void);
#endif
