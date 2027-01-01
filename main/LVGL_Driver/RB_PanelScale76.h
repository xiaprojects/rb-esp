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
 * 06 -> Display with Android 6.25" 7" 8" 10" 10.2"
 *
 * Community edition will be free for all builders and personal use as defined by the licensing model
 * Dual licensing for commercial agreement is available
 *
*/
#pragma once

/*
 * 7:6 downscale between a 476x476 canvas and the 412x412 round glass of the Waveshare
 * ESP32-S3-Touch-LCD-1.46 (RB_02_DISPLAY_146).
 *
 * The screens are drawn for 480 pixels and lay out correctly down to 466; at 412 the dial images, which
 * are bitmaps, would be cropped. LVGL therefore renders 476x476 and the flush reduces every 7x7 pixel
 * block to 6x6 (area average): 408x408 on the glass.
 *
 * The SPD2010 only takes windows whose first column and width are multiples of 4, so the width goes by
 * pairs of blocks (14 to 12 pixels) and the image starts at column 0: 4 black columns on the right.
 *
 * Pure C, tested in test/host/test_panelscale76.c.
 */

#include <stdbool.h>
#include <stdint.h>

#define RB_PANELSCALE76_CANVAS      476     // LVGL canvas, both directions
#define RB_PANELSCALE76_IMAGE       408     // the canvas on the glass, both directions
#define RB_PANELSCALE76_PANEL       412     // the glass, both directions
#define RB_PANELSCALE76_OFFSET_X    0
#define RB_PANELSCALE76_OFFSET_Y    ((RB_PANELSCALE76_PANEL - RB_PANELSCALE76_IMAGE) / 2)

// Grow an inclusive range [*first, *last] of canvas columns to whole pairs of 7 pixel blocks
void RB_PanelScale76_RoundColumns(int16_t *first, int16_t *last);

// Grow an inclusive range [*first, *last] of canvas rows to whole 7 pixel blocks
void RB_PanelScale76_RoundRows(int16_t *first, int16_t *last);

// Canvas column or row, a multiple of 7, to image column or row
static inline int RB_PanelScale76_ToImage(int canvas)
{
    return canvas / 7 * 6;
}

// Reduce width x height RGB565 pixels (multiples of 7, width up to RB_PANELSCALE76_CANVAS) in place to
// width * 6 / 7 x height * 6 / 7, packed at the start of the buffer, in the byte order the panel takes
// (big endian). Not reentrant: called only by the LVGL task.
void RB_PanelScale76_Shrink(uint16_t *pixels, uint32_t width, uint32_t height);

// Panel pixel to canvas pixel. False outside the image, on the black border: no touch there.
bool RB_PanelScale76_PanelToCanvas(uint16_t panelX, uint16_t panelY, uint16_t *canvasX, uint16_t *canvasY);
