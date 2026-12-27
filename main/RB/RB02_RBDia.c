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

/*
 * $RBDIA parser and store, see RB02_RBDia.h. Empty without RB_ENABLE_CONSOLE.
 */
#include "RB02_RBDia.h"
#ifdef RB_ENABLE_CONSOLE
#include <string.h>

static RB02_RBDiaLog rbDiaLog;

RB02_RBDiaLog *RB02_RBDia_Log(void)
{
    return &rbDiaLog;
}

static int8_t RB02_RBDia_Hex(uint8_t c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    return -1;
}

static uint8_t RB02_RBDia_Same(const RB02_RBDiaEntry *e, uint8_t level, const char *component, const char *text)
{
    return e->sequence != 0 && e->level == level && strcmp(e->component, component) == 0 && strcmp(e->text, text) == 0;
}

/* slot: the row to write, -1 for an empty one, else the one not heard for longest */
static void RB02_RBDia_Store(RB02_RBDiaLog *log, int slot, uint8_t level, const char *component,
                             const char *text, int64_t nowUs)
{
    for (int i = 0; i < RB02_RBDIA_COMPONENTS && slot < 0; i++)
    {
        if (log->entry[i].sequence == 0)
            slot = i;
    }
    if (slot < 0)
    {
        slot = 0;
        for (int i = 1; i < RB02_RBDIA_COMPONENTS; i++)
        {
            if (log->entry[i].sequence < log->entry[slot].sequence)
                slot = i;
        }
    }

    // A second writer (the UART path or the device's log on the LVGL task, with
    // the USB or Bluetooth task at the same moment) can only garble one row until
    // its next line: display only. The two additions are atomic, or a lost one
    // would leave the version odd and the screen frozen for good
    __atomic_fetch_add(&log->version, 1, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    RB02_RBDiaEntry *e = &log->entry[slot];
    if (++log->sequence == 0)
        log->sequence = 1;
    if (!RB02_RBDia_Same(e, level, component, text))
    {
        strcpy(e->component, component);
        strcpy(e->text, text);
        e->level = level;
        e->changed = log->sequence;
        e->changedUs = nowUs;
    }
    e->tickUs = nowUs;
    e->sequence = log->sequence;
    __atomic_fetch_add(&log->version, 1, __ATOMIC_RELEASE);
}

/* out holds max + 1 */
static void RB02_RBDia_Copy(char *out, const uint8_t *in, size_t len, size_t max)
{
    if (len > max)
        len = max;
    for (size_t i = 0; i < len; i++)
    {
        // Printable ASCII only: the label font has nothing else
        out[i] = (in[i] >= 0x20 && in[i] <= 0x7E) ? (char)in[i] : '?';
    }
    out[len] = '\0';
}

/* The sentence at s[0] == '$', with at least 7 bytes "$RBDIA," before end */
static uint8_t RB02_RBDia_ParseOne(RB02_RBDiaLog *log, const uint8_t *s, const uint8_t *end, int64_t nowUs)
{
    // Up to the '*': a line end, another '$' or the end first means it was cut
    const uint8_t *star = s + 1;
    uint8_t checksum = 0;
    while (star < end && *star != '*' && *star != '\r' && *star != '\n' && *star != '$' && *star != '\0')
        checksum ^= *star++;
    // The '*' and its two hex digits inside the buffer
    if (end - star < 3 || *star != '*')
        return 0;
    int8_t high = RB02_RBDia_Hex(star[1]);
    int8_t low = RB02_RBDia_Hex(star[2]);
    if (high < 0 || low < 0 || checksum != (uint8_t)((high << 4) | low))
        return 0;

    const uint8_t *p = s + 7; /* after "$RBDIA," */
    if (p + 2 > star || *p < '0' || *p > '2' || p[1] != ',')
        return 0;
    uint8_t level = *p - '0';
    p += 2;

    const uint8_t *component = p;
    while (p < star && ((*p >= 'A' && *p <= 'Z') || (*p >= '0' && *p <= '9')))
        p++;
    size_t componentLen = (size_t)(p - component);
    if (componentLen == 0 || componentLen > RB02_RBDIA_COMPONENT_MAX || p >= star || *p != ',')
        return 0;
    p++;

    // The rest is the text, blanks around it dropped; none left is no message
    const uint8_t *textEnd = star;
    while (p < textEnd && *p == ' ')
        p++;
    while (textEnd > p && textEnd[-1] == ' ')
        textEnd--;
    if (textEnd == p)
        return 0;

    char name[RB02_RBDIA_COMPONENT_MAX + 1];
    char line[RB02_RBDIA_TEXT_MAX + 1];
    RB02_RBDia_Copy(name, component, componentLen, RB02_RBDIA_COMPONENT_MAX);
    RB02_RBDia_Copy(line, p, (size_t)(textEnd - p), RB02_RBDIA_TEXT_MAX);

    // The row of that component
    int slot = -1;
    for (int i = 0; i < RB02_RBDIA_COMPONENTS && slot < 0; i++)
    {
        if (log->entry[i].sequence != 0 && strcmp(log->entry[i].component, name) == 0)
            slot = i;
    }
    RB02_RBDia_Store(log, slot, level, name, line, nowUs);
    return 1;
}

void RB02_RBDia_Append(RB02_RBDiaLog *log, uint8_t level, const char *component, const char *text, int64_t nowUs)
{
    if (log == NULL || component == NULL || text == NULL)
        return;
    if (level > RB02_RBDIA_ERROR)
        level = RB02_RBDIA_ERROR;
    char name[RB02_RBDIA_COMPONENT_MAX + 1];
    char line[RB02_RBDIA_TEXT_MAX + 1];
    RB02_RBDia_Copy(name, (const uint8_t *)component, strlen(component), RB02_RBDIA_COMPONENT_MAX);
    RB02_RBDia_Copy(line, (const uint8_t *)text, strlen(text), RB02_RBDIA_TEXT_MAX);

    // The last line again renews its row
    int slot = -1;
    for (int i = 0; i < RB02_RBDIA_COMPONENTS && slot < 0; i++)
    {
        if (log->entry[i].sequence != 0 && log->entry[i].sequence == log->sequence &&
            RB02_RBDia_Same(&log->entry[i], level, name, line))
            slot = i;
    }
    RB02_RBDia_Store(log, slot, level, name, line, nowUs);
}

uint8_t RB02_RBDia_Parse(RB02_RBDiaLog *log, const uint8_t *data, size_t len, int64_t nowUs)
{
    if (log == NULL || data == NULL)
        return 0;
    const uint8_t *end = data + len;
    uint8_t stored = 0;
    for (const uint8_t *p = data; p + 7 <= end; p++)
    {
        if (*p == '$' && memcmp(p + 1, "RBDIA,", 6) == 0)
            stored += RB02_RBDia_ParseOne(log, p, end, nowUs);
    }
    return stored;
}

int RB02_RBDia_Snapshot(const RB02_RBDiaLog *log, RB02_RBDiaEntry *out, uint8_t max, uint32_t *version)
{
    RB02_RBDiaEntry copy[RB02_RBDIA_COMPONENTS];
    uint32_t before = 0;
    uint8_t consistent = 0;
    for (int attempt = 0; attempt < 4 && !consistent; attempt++)
    {
        before = __atomic_load_n(&log->version, __ATOMIC_ACQUIRE);
        if (before & 1)
            continue;
        memcpy(copy, (const void *)log->entry, sizeof(copy));
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        consistent = __atomic_load_n(&log->version, __ATOMIC_RELAXED) == before;
    }
    if (!consistent)
        return -1;
    if (version != NULL)
        *version = before;

    // Last changed first: insertion sort of at most RB02_RBDIA_COMPONENTS
    uint8_t count = 0;
    for (int i = 0; i < RB02_RBDIA_COMPONENTS; i++)
    {
        if (copy[i].sequence == 0)
            continue;
        int j = count < max ? count : max;
        while (j > 0 && out[j - 1].changed < copy[i].changed)
        {
            if (j < max)
                out[j] = out[j - 1];
            j--;
        }
        if (j < max)
        {
            out[j] = copy[i];
            if (count < max)
                count++;
        }
    }
    return count;
}

int RB02_RBDia_SnapshotBoth(const RB02_RBDiaLog *a, const RB02_RBDiaLog *b, RB02_RBDiaEntry *out)
{
    int count = RB02_RBDia_Snapshot(a, out, RB02_RBDIA_COMPONENTS, NULL);
    if (count < 0)
        return -1;
    int more = RB02_RBDia_Snapshot(b, out + count, RB02_RBDIA_COMPONENTS, NULL);
    if (more < 0)
        return -1;
    // The two logs share only the clock
    for (int i = count; i < count + more; i++)
    {
        RB02_RBDiaEntry e = out[i];
        int j = i;
        while (j > 0 && out[j - 1].changedUs < e.changedUs)
        {
            out[j] = out[j - 1];
            j--;
        }
        out[j] = e;
    }
    return count + more;
}
#endif
