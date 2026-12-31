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
 */
#include "RB02_GpsRate.h"

#include <string.h>

#define DAY_MS 86400000

static int32_t step(int32_t from, int32_t to)
{
  int32_t d = to - from;
  return d < 0 ? d + DAY_MS : d; /* midnight */
}

void RB02_GpsRate_Init(RB02_GpsRate *r)
{
  memset(r, 0, sizeof(*r));
  r->sentRate = r->realRate = -1.0f;
}

static void open_window(RB02_GpsRate *r, int32_t ofDayMs)
{
  r->windowOfDay = ofDayMs;
  r->sentences = r->changes = 0;
  r->slow = false;
}

static void measure(RB02_GpsRate *r, int32_t ofDayMs, bool moved, float speedKmh)
{
  if (step(r->lastOfDay, ofDayMs) > RB02_GPSRATE_WINDOW_MS)
  {
    /* The GPS was away */
    r->sentRate = r->realRate = -1.0f;
    open_window(r, ofDayMs);
    return;
  }
  r->sentences++;
  if (moved)
    r->changes++;
  if (speedKmh < RB02_GPSRATE_MIN_SPEED_KMH)
    r->slow = true;
  int32_t elapsed = step(r->windowOfDay, ofDayMs);
  if (elapsed < RB02_GPSRATE_WINDOW_MS)
    return;
  r->sentRate = r->sentences * 1000.0f / elapsed;
  r->realRate = r->slow ? -1.0f : r->changes * 1000.0f / elapsed;
  open_window(r, ofDayMs);
}

RB02_GpsRateResult RB02_GpsRate_Add(RB02_GpsRate *r, int32_t ofDayMs, uint32_t arrivalMs, float latitude, float longitude,
                                    float speedKmh, float track, int32_t *dtMs)
{
  bool first = !r->started;
  int32_t gap = 0;
  *dtMs = 0;
  if (first)
  {
    r->started = true;
    open_window(r, ofDayMs);
  }
  else
  {
    gap = step(r->lastOfDay, ofDayMs);
    measure(r, ofDayMs, latitude != r->lastLatitude || longitude != r->lastLongitude, speedKmh);
  }
  r->lastOfDay = ofDayMs;
  r->lastLatitude = latitude;
  r->lastLongitude = longitude;

  bool changed = (latitude != r->latitude || longitude != r->longitude) && (speedKmh != r->speed || track != r->track);
  if (!first && !changed && gap < RB02_GPSRATE_SLOW_MS)
    return (uint32_t)(arrivalMs - r->usedArrival) > RB02_GPSRATE_HOLD_MS ? RB02_GPSRATE_STALE : RB02_GPSRATE_HOLD;

  if (!first)
    *dtMs = step(r->usedOfDay, ofDayMs);
  r->usedOfDay = ofDayMs;
  r->usedArrival = arrivalMs;
  r->latitude = latitude;
  r->longitude = longitude;
  r->speed = speedKmh;
  r->track = track;
  return RB02_GPSRATE_NEW;
}
