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
 * RB_Nav.h
 * RBP-015: the keys of a remote knob, from USB or from the GPS port.
 *
 *   $RBCMD,NAV,<display name>,<key>*hh
 *
 * Specified in rb-platform docs/display-control/interfaces.md. Only an empty name is for this unit.
 * A line is never confirmed: the pilot sees the result. What a key does: RB02_Knob.c.
 */
#ifndef RB_NAV_H
#define RB_NAV_H
#include <stdint.h>

typedef enum
{
    RB_NAV_NONE = 0,
    RB_NAV_UP,
    RB_NAV_DOWN,
    RB_NAV_PUSH,
    RB_NAV_A,
    RB_NAV_B,
    RB_NAV_C,
    RB_NAV_D,
} RB_NavKey;

typedef enum
{
    RB_NAV_PORT_USB,
    RB_NAV_PORT_UART,
    RB_NAV_PORTS
} RB_NavPort;

#define RB_NAV_QUEUE_SIZE 8
#define RB_NAV_LINES_PER_SECOND 40 /* from one port; the others are dropped */

/* One line without its line ending; text before the last '$' is skipped. RB_NAV_NONE: not a whole, good NAV for this unit */
RB_NavKey RB_Nav_Parse(const uint8_t *line, uint16_t len);
/* From the task that reads the port: puts the key in the queue, or drops it when the queue is full */
void RB_Nav_Receive(RB_NavPort port, const uint8_t *line, uint16_t len, int64_t nowUs);
/* The bytes of a port as they come, cut anywhere: the GPS port, and the USB of an image that is the host */
void RB_Nav_Feed(RB_NavPort port, const uint8_t *data, int len, int64_t nowUs);
/* LVGL task: the oldest key, RB_NAV_NONE when there is none */
RB_NavKey RB_Nav_Take(void);
#endif
