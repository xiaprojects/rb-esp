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
/*
 * RB02_GpsRate - how often the GPS really has a new position (#176).
 *
 * Some receivers send ten sentences per second, but the position in them jumps once per second. Taken as
 * they come, nine say "no turn" and the tenth shows the turn of a whole second in 0.1 s: ten times too much.
 * So a sentence counts only when its position AND its speed or track have changed, and the time step is the
 * one between two such sentences, by the UTC of the receiver. A receiver that extrapolates the position
 * between two real measurements is caught too: its speed and track stay the same.
 *
 * One sentence per second or slower: every one counts, as before.
 * Pure C, no ESP-IDF: the RB-11 uses the same file.
 */
#ifndef RB02_GPSRATE_H
#define RB02_GPSRATE_H

#include <stdbool.h>
#include <stdint.h>

/* Sentences this far apart are slow: each one is taken */
#define RB02_GPSRATE_SLOW_MS 900
/* No change for this long: the last acceleration is not held any more. Longer than the 1 s of a slow receiver */
#define RB02_GPSRATE_HOLD_MS 1500
/* The rate is measured over this time, and only when moving: at rest a position may rightly stay the same */
#define RB02_GPSRATE_WINDOW_MS 2000
#define RB02_GPSRATE_MIN_SPEED_KMH 20.0f

typedef enum
{
  RB02_GPSRATE_NEW,   /* use it, with the step of dtMs. 0: nothing to compare with */
  RB02_GPSRATE_HOLD,  /* a repetition: keep the last acceleration, do not touch the last speed and track */
  RB02_GPSRATE_STALE, /* repeated for too long: no acceleration, and do not touch the last speed and track */
} RB02_GpsRateResult;

typedef struct
{
  bool started;
  /* the last sentence that counted */
  int32_t usedOfDay;
  uint32_t usedArrival;
  float latitude, longitude, speed, track;
  /* the last sentence */
  int32_t lastOfDay;
  float lastLatitude, lastLongitude;
  /* the measurement */
  int32_t windowOfDay;
  uint16_t sentences, changes;
  bool slow;
  float sentRate; /* sentences per second, negative: not known */
  float realRate; /* new positions per second, negative: not known */
} RB02_GpsRate;

void RB02_GpsRate_Init(RB02_GpsRate *r);
/* One valid RMC. ofDayMs: its UTC. arrivalMs: our own clock */
RB02_GpsRateResult RB02_GpsRate_Add(RB02_GpsRate *r, int32_t ofDayMs, uint32_t arrivalMs, float latitude, float longitude,
                                    float speedKmh, float track, int32_t *dtMs);

#endif
