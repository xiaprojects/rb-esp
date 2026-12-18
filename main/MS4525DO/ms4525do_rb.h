#pragma once

#include <stdint.h>
#include <stdbool.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * MS4525DO-DS5AI001DP (1 PSI differential) airspeed sensor.
 *
 * - I2C 7-bit address: 0x28 (the caller gives 0x28, not shifted)
 * - Output: 4 bytes per read, no register address.
 *
 * Units:
 *  - Differential pressure output in Pa
 *  - Airspeed in km/h and km/h*10 for RB02 UI
 *
 * IMPORTANT assumption:
 *  The "001DP" variant is treated here as a +/-1 PSI (bidirectional) sensor.
 *  If your plumbing reverses sign, airspeed uses abs(dp) anyway.
 *
 * Zero offset: the first MS4525_ZERO_SAMPLES good readings after init are
 * averaged and subtracted from every later one, as the aircraft is at rest at
 * power-on. A mean above MS4525_ZERO_MAX_PA is not taken as an offset (the
 * display restarted in flight): the offset in use is kept instead, the factory
 * zero at power-on. ms4525do_rb_rezero() takes a new one the same way, e.g. once
 * the sensor has warmed up: its offset drifts a few Pa in the first minutes,
 * and 3 Pa already reads 4 kt.
 */

#ifndef MS4525_ZERO_SAMPLES
#define MS4525_ZERO_SAMPLES 20
#endif
/* 150 Pa is 57 km/h: above any offset of a healthy sensor, below any flying speed */
#ifndef MS4525_ZERO_MAX_PA
#define MS4525_ZERO_MAX_PA 150.0f
#endif
/*
 * Air speed goes with the square root of the pressure, so around zero the noise is
 * amplified: one count is 1.05 Pa, and 1 Pa left over after a good zero reads 2.5 kt.
 * Below MS4525_LOW_CUT_PA (3.9 kt) the speed is 0; it joins the true curve at
 * twice that (5.6 kt) with no step, and is untouched above.
 */
#ifndef MS4525_LOW_CUT_PA
#define MS4525_LOW_CUT_PA 2.5f
#endif
/* Filtering level, as the accelerometer's: out = (N * out + in) / (N + 1), 0 is none */
#define MS4525_FILTER_MAX 25
#define MS4525_FILTER_DEFAULT 4

typedef enum {
  MS4525_STATUS_GOOD     = 0,
  MS4525_STATUS_STALE    = 1,
  MS4525_STATUS_FAULT    = 2,
  MS4525_STATUS_RESERVED = 3
} ms4525_status_t;

typedef struct {
  uint8_t addr_7bit;          // default 0x28
  float   p_min_pa;           // default -1 PSI in Pa
  float   p_max_pa;           // default +1 PSI in Pa
  bool    output_type_b;      // false = Type A (10-90%), true = Type B (5-95%)

  // simple 1st order IIR filter on dp (Pa)
  float   dp_filtered_pa;
  float   filter_alpha;       // 0..1 (0=very smooth, 1=no filtering)

  // zero offset, see above
  float    zero_offset_pa;
  float    zero_sum_pa;
  uint16_t zero_samples;
  bool     zeroed;            // calibration finished (accepted or rejected)
  bool     zero_rejected;     // mean too large: factory zero kept

  // cached last values
  float   last_dp_pa;         // after the zero offset, before the filter
  float   last_v_ms;
  float   last_v_kmh;
  ms4525_status_t last_status;
} ms4525do_rb_t;

/**
 * The dynamic pressure the air speed is computed from: |dp| with the low cut
 * of MS4525_LOW_CUT_PA.
 */
float ms4525do_rb_low_cut_pa(float dp_pa);

/** filter_alpha of a filtering level, clamped to MS4525_FILTER_MAX. */
float ms4525do_rb_filter_alpha(uint8_t level);

/**
 * Init for MS4525DO-DS5AI001DP (1 PSI differential).
 * filter_alpha:
 *  - 1.0  : no filter
 *  - 0.2  : quite smooth (recommended for UI)
 */
void ms4525do_rb_init_1psi(ms4525do_rb_t *dev, uint8_t addr_7bit, float filter_alpha, bool output_type_b);

/**
 * Probe (one read). ESP_OK only for a frame an MS4525DO can send: another chip
 * answering at the address, or a bus returning 0x00 / 0xFF, is not taken.
 */
esp_err_t ms4525do_rb_probe(ms4525do_rb_t *dev);

/**
 * Read sensor, update cached values (dp, airspeed).
 * ESP_ERR_NOT_FINISHED while the zero offset is being measured.
 */
esp_err_t ms4525do_rb_update(ms4525do_rb_t *dev, float rho_air_kgm3);

/**
 * Measure the zero offset again over the next MS4525_ZERO_SAMPLES readings;
 * until then ms4525do_rb_update() returns ESP_ERR_NOT_FINISHED. Rejected, as at
 * power-on, above MS4525_ZERO_MAX_PA: the current offset stays.
 */
void ms4525do_rb_rezero(ms4525do_rb_t *dev);

/** The same from a 4-byte frame already read: the I2C-free part, host tested. */
esp_err_t ms4525do_rb_update_frame(ms4525do_rb_t *dev, const uint8_t frame[4], float rho_air_kgm3);

/** True for a 4-byte frame an MS4525DO can send. */
bool ms4525do_rb_frame_plausible(const ms4525do_rb_t *dev, const uint8_t frame[4]);

/** Get last computed airspeed in km/h. */
static inline float ms4525do_rb_airspeed_kmh(const ms4525do_rb_t *dev) { return dev ? dev->last_v_kmh : 0.0f; }

/** Get last computed airspeed in km/h*10 (int), for RB02 UI "speed" variable. */
static inline int ms4525do_rb_airspeed_kmh10(const ms4525do_rb_t *dev)
{
  if (!dev) return 0;
  float v = dev->last_v_kmh;
  if (v < 0) v = -v;
  return (int)(v * 10.0f + 0.5f);
}

/** Optional: compute air density from static pressure + temperature (ideal gas). */
float ms4525do_rb_air_density_kgm3(float p_pa, float temp_c);


/* --- Convenience singleton-style API (so RB02.c does not need a global instance) --- */

/* An air speed older than this is not shown */
#ifndef MS4525DO_FRESH_US
#define MS4525DO_FRESH_US 1000000
#endif

/** Initialize MS4525DO-DS5AI001DP on addr 0x28 with sane defaults (Type A). */
esp_err_t MS4525DO_Init(void);

/** True when MS4525DO_Init() found the sensor: the build shows air speed, not GPS speed. */
bool MS4525DO_Present(void);

/** Read sensor and update internal cached values. rho_air_kgm3: use 1.225f if unknown. */
esp_err_t MS4525DO_Update(float rho_air_kgm3);

/** MS4525DO_Update() from the driver task, only when the sensor was found at boot. */
void MS4525DO_Loop(float rho_air_kgm3);

/**
 * Ask for a new zero offset (the speed screen's ZERO): MS4525DO_Loop() starts it
 * in the driver task, so the UI thread never touches the bus or the state.
 */
void MS4525DO_ZeroRequest(void);

/** Filtering level 0..MS4525_FILTER_MAX, from the settings; used from the next reading on. */
void MS4525DO_SetFilter(uint8_t level);
uint8_t MS4525DO_Filter(void);

/* To check a zero from the screen: the offset in use, whether the last one was
 * refused (moving air), and the filtered pressure left after it, near 0 at rest */
float MS4525DO_ZeroOffsetPa(void);
bool MS4525DO_ZeroRefused(void);
float MS4525DO_PressurePa(void);

/** Get last computed airspeed in km/h. */
float MS4525DO_AirspeedKmh(void);

/** Get last computed airspeed in km/h*10 (int) for RB02 UI. */
int MS4525DO_AirspeedKmh10(void);

/**
 * The air speed in km/h*10 if the last good reading is under MS4525DO_FRESH_US
 * old. Returns 0 otherwise, and until the power-on zero is measured; during a
 * later MS4525DO_ZeroRequest() the last value stays. kmh10 may be NULL.
 */
uint8_t MS4525DO_FreshAirspeedKmh10(int *kmh10);

#ifdef __cplusplus
}
#endif
