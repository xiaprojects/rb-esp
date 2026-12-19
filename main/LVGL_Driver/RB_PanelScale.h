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
 * 3:2 downscale between the 480x480 canvas every screen is drawn for and a 320 pixel wide panel
 * (Waveshare ESP32-S3-Touch-LCD-3.5, RB_02_DISPLAY_35, 320x480).
 *
 * Laid out natively, 320 pixels cut the speed and altitude tapes, the dial numbers and the digital
 * altimeter. LVGL therefore keeps rendering 480x480 and the flush reduces every 3x3 pixel block to 2x2
 * (area average), centred on the glass: 320x320, 49 mm wide, about the size of the 2.1" round panel.
 *
 * Pure C, tested in test/host/test_panelscale.c.
 */

#include <stdbool.h>
#include <stdint.h>

#define RB_PANELSCALE_CANVAS        480     // LVGL canvas, both directions
#define RB_PANELSCALE_IMAGE         320     // the canvas on the glass, both directions
#define RB_PANELSCALE_PANEL_WIDTH   320
#define RB_PANELSCALE_PANEL_HEIGHT  480
#define RB_PANELSCALE_OFFSET_X      ((RB_PANELSCALE_PANEL_WIDTH - RB_PANELSCALE_IMAGE) / 2)
#define RB_PANELSCALE_OFFSET_Y      ((RB_PANELSCALE_PANEL_HEIGHT - RB_PANELSCALE_IMAGE) / 2)

// Grow an inclusive range [*first, *last] of canvas pixels to whole 3 pixel blocks
void RB_PanelScale_RoundRange(int16_t *first, int16_t *last);

// Reduce width x height RGB565 pixels (multiples of 3, width up to RB_PANELSCALE_CANVAS) in place to
// width * 2 / 3 x height * 2 / 3, packed at the start of the buffer, in the byte order the panel takes
// (big endian). Not reentrant: called only by the LVGL task.
void RB_PanelScale_Shrink(uint16_t *pixels, uint32_t width, uint32_t height);

// Panel pixel to canvas pixel. False outside the image, on the black bands: no touch there.
bool RB_PanelScale_PanelToCanvas(uint16_t panelX, uint16_t panelY, uint16_t *canvasX, uint16_t *canvasY);
