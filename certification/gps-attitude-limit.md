# The time limit of the GPS for the attitude

Analysis for issue #186, row RB02-FHA-ATT-2 of `fha-rb02-28-gps.md`. 30 December 2026.
**Analysis only: the firmware is not changed.** The maintainer decides about the change.

It is a calculation on a computer. No unit and no real receiver was used. It shows no compliance with any standard.

## The question

The attitude filter uses the GPS speed and track to take the turn out of the accelerometer. If the GPS stops in a
turn, the filter goes on with the last turn. After **5 s** the firmware drops it and shows INOP. Until then the bank can be wrong
with no INOP. A shorter limit makes the error smaller, but a slow or irregular GPS can then cause a false INOP.

## Result 1: the error until the INOP

Largest bank error in degrees, before the limit is reached. 156 kt, roll at 10 degrees per second.

| Bank | What the aircraft does when the GPS stops | 1.0 s | 1.5 s | 2.0 s | **2.5 s** | 3.0 s | 3.5 s | 5.0 s (today) |
|---|---|---|---|---|---|---|---|---|
| 23° | Rolls out at once | 6.0 | 8.2 | 10.4 | **11.8** | 12.5 | 14.6 | 21.2 |
| 23° | Rolls out after 2 s | 0.2 | 0.2 | 0.3 | **3.6** | 5.9 | 8.1 | 12.4 |
| 23° | Begins a turn | 6.4 | 8.7 | 11.0 | **12.3** | 13.0 | 15.2 | 21.8 |
| 23° | Goes on turning | 0.2 | 0.2 | 0.3 | **0.3** | 0.3 | 0.3 | 0.3 |
| 45° | Rolls out at once | 5.9 | 7.9 | 9.9 | **11.9** | 14.0 | 16.0 | 20.2 |
| 45° | Begins a turn | 6.4 | 8.7 | 11.0 | **13.2** | 15.4 | 17.3 | 19.5 |

These are with 5 positions per second. With 1 per second they differ by 0.3 degrees or less.

**No limit removes the error.** Even at 1 s it is 6 degrees.

## Result 2: how many sentences in a row may be missing

The largest number of `RMC` sentences missing in a row that never gives an INOP.

| Receiver | 1.0 s | 1.5 s | 2.0 s | **2.5 s** | 3.0 s | 3.5 s | 5.0 s |
|---|---|---|---|---|---|---|---|
| 1 per second, up to 0.15 s late | 0 | 0 | 1 | **1** | 2 | 2 | 4 |
| 1 per second, up to 0.4 s late | 0 | 0 | 0 | **1** | 1 | 2 | 3 |
| 5 per second, up to 0.15 s late | 4 | 6 | 9 | **11** | 14 | 16 | 24 |
| 5 per second, up to 0.4 s late | 3 | 5 | 8 | **10** | 13 | 15 | 23 |

## Result 3: false INOP in an hour of flight

1 position per second, up to 0.15 s late, each sentence lost by chance. 200 hours for each line.

| Sentences lost | 1.0 s | 1.5 s | 2.0 s | **2.5 s** | 3.0 s | 3.5 s | 5.0 s |
|---|---|---|---|---|---|---|---|
| None | 0.005 | 0 | 0 | **0** | 0 | 0 | 0 |
| 1 in 1000 | 3.8 | 3.8 | 0.02 | **0.02** | 0 | 0 | 0 |
| 1 in 100 | 36 | 36 | 0.35 | **0.35** | 0.005 | 0.005 | 0 |
| 1 in 20 | 171 | 171 | 8.9 | **8.9** | 0.46 | 0.46 | 0 |

With 5 positions per second there was none in 200 hours, at any limit and any of these losses.

**The losses are assumed.** How many sentences a real receiver loses is not measured. A receiver that loses many
sentences together, for example when the antenna is covered in a turn, is worse than this table: Result 2 then tells.

## Recommendation

1. **2.5 s for the attitude**, as in the plan of #186. The other uses of the GPS keep 5 s.
   - The error goes from about 21 to about 12 degrees.
   - 1.5 s or less is not possible with 1 position per second: each missing sentence is an INOP.
   - 2.0 s works only if the receiver is never late.
   - 3.0 s costs up to 2 degrees more, and with a late receiver it also allows only one missing sentence.
2. **Before the change is released**, record a real receiver at 1 per second for an hour, with the time at which each sentence
   arrives. If two sentences in a row are missing more than very rarely, 2.5 s gives too many false INOP.
3. **Later**, if the receivers send 5 or more positions per second (#176), 1.0 s is possible there: 6 degrees, and 3 missing
   sentences are still no INOP. The limit must then follow the rate that is really received.
4. The rest of the error needs another way, not a shorter limit: the turn from the gyro and the last speed, step 2 of #186.

## What was used

- **Real code:** the QMI8658 driver, the Madgwick filter, the settings of a new RB-02 and the GPS code of `RB02.c`.
- **Simulated:** the aircraft in level flight, and a sensor with a little noise, no bias and no vibration. The limit is
  applied by the program. The display judges the age every 0.1 s, as the firmware does.
- Not in it: wind, other speeds, climbs, other filter settings, a real installation.

To print the tables again:

```sh
cmake -S test/host -B build/host-tests && cmake --build build/host-tests --target test_gps_limit
./build/host-tests/test_gps_limit 200     # the hours of Result 3; about 40 s
```

The program is `test/host/test_gps_limit.c`. It also runs with the host tests, with 5 hours.
