#include "ms4525do_rb.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "driver/i2c.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "I2C_Driver.h"

#ifndef ESP_ERR_NOT_FINISHED
#define ESP_ERR_NOT_FINISHED 0x10C
#endif

/* --- Sensor specifics --- */
#define MS4525_COUNTS_MAX 16383.0f
#define MS4525_DEFAULT_ADDR 0x28

/* 1 PSI in Pa */
#define PSI_TO_PA 6894.757293168f

#ifndef MS4525DO_I2C_TIMEOUT_MS
#define MS4525DO_I2C_TIMEOUT_MS 20
#endif

/* Transfer function typical spans:
 *  - Output Type A: 10%..90% of counts
 *  - Output Type B: 5%..95% of counts
 */
static inline float output_min_counts(bool type_b) { return (type_b ? 0.05f : 0.10f) * MS4525_COUNTS_MAX; }
static inline float output_max_counts(bool type_b) { return (type_b ? 0.95f : 0.90f) * MS4525_COUNTS_MAX; }
static inline float output_span_counts(bool type_b) { return output_max_counts(type_b) - output_min_counts(type_b); }

/* Raw I2C read: MS4525DO has no register address, so read 4 bytes directly. */
static esp_err_t ms4525_read4(uint8_t addr_7bit, uint8_t out4[4])
{
  TickType_t to = pdMS_TO_TICKS(MS4525DO_I2C_TIMEOUT_MS);
  if (to == 0) to = 1; /* avoid 0-tick timeout if tick period > timeout */
  return i2c_master_read_from_device(I2C_MASTER_NUM, addr_7bit, out4, 4, to);
}

static esp_err_t ms4525_decode(const uint8_t buf[4],
                               uint16_t *pressure_counts,
                               uint16_t *temp_counts,
                               ms4525_status_t *status)
{
  if (!buf || !pressure_counts || !temp_counts || !status) return ESP_ERR_INVALID_ARG;

  *status = (ms4525_status_t)((buf[0] >> 6) & 0x03);

  uint16_t p = ((uint16_t)(buf[0] & 0x3F) << 8) | (uint16_t)buf[1];
  uint16_t t = ((uint16_t)buf[2] << 3) | (uint16_t)(buf[3] >> 5);

  *pressure_counts = p;
  *temp_counts = t;
  return ESP_OK;
}

static float pressure_counts_to_pa(const ms4525do_rb_t *dev, uint16_t counts)
{
  const float cmin = output_min_counts(dev->output_type_b);
  const float span = output_span_counts(dev->output_type_b);

  float c = (float)counts;
  if (c < cmin) c = cmin;
  if (c > (cmin + span)) c = cmin + span;

  float ratio = (c - cmin) / span; /* 0..1 */
  return dev->p_min_pa + ratio * (dev->p_max_pa - dev->p_min_pa);
}

static float airspeed_ms_from_dp(float dp_pa, float rho_air_kgm3)
{
  if (rho_air_kgm3 <= 0.0f) rho_air_kgm3 = 1.225f;
  float q = fabsf(dp_pa);
  return sqrtf((2.0f * q) / rho_air_kgm3);
}

float ms4525do_rb_low_cut_pa(float dp_pa)
{
  float q = fabsf(dp_pa);
  if (q <= MS4525_LOW_CUT_PA) return 0.0f;
  if (q < 2.0f * MS4525_LOW_CUT_PA) return 2.0f * (q - MS4525_LOW_CUT_PA);
  return q;
}

float ms4525do_rb_filter_alpha(uint8_t level)
{
  if (level > MS4525_FILTER_MAX) level = MS4525_FILTER_MAX;
  return 1.0f / (level + 1.0f);
}

void ms4525do_rb_init_1psi(ms4525do_rb_t *dev, uint8_t addr_7bit, float filter_alpha, bool output_type_b)
{
  if (!dev) return;
  memset(dev, 0, sizeof(*dev));

  dev->addr_7bit = (addr_7bit == 0) ? MS4525_DEFAULT_ADDR : addr_7bit;

  /* Assumption: +/-1 PSI differential */
  dev->p_min_pa = -PSI_TO_PA;
  dev->p_max_pa = +PSI_TO_PA;

  dev->output_type_b = output_type_b;

  if (filter_alpha < 0.0f) filter_alpha = 0.0f;
  if (filter_alpha > 1.0f) filter_alpha = 1.0f;
  dev->filter_alpha = filter_alpha;

  dev->dp_filtered_pa = 0.0f;
  dev->last_status = MS4525_STATUS_RESERVED;
}

bool ms4525do_rb_frame_plausible(const ms4525do_rb_t *dev, const uint8_t frame[4])
{
  if (!dev || !frame) return false;
  uint16_t pc = 0, tc = 0;
  ms4525_status_t st = MS4525_STATUS_RESERVED;
  ms4525_decode(frame, &pc, &tc, &st);
  /* Status 2 is a sensor fault, 3 never appears in normal operation */
  if (st == MS4525_STATUS_FAULT || st == MS4525_STATUS_RESERVED) return false;
  /* A floating or shorted bus reads all ones or all zeros */
  if (pc == 0 || pc == 0x3FFF || tc == 0 || tc == 0x7FF) return false;
  return true;
}

esp_err_t ms4525do_rb_probe(ms4525do_rb_t *dev)
{
  if (!dev) return ESP_ERR_INVALID_ARG;
  uint8_t buf[4];
  esp_err_t err = ms4525_read4(dev->addr_7bit, buf);
  if (err != ESP_OK) return err;
  return ms4525do_rb_frame_plausible(dev, buf) ? ESP_OK : ESP_ERR_INVALID_STATE;
}

void ms4525do_rb_rezero(ms4525do_rb_t *dev)
{
  if (!dev) return;
  dev->zero_sum_pa = 0.0f;
  dev->zero_samples = 0;
  dev->zeroed = false;
  dev->zero_rejected = false;
}

esp_err_t ms4525do_rb_update_frame(ms4525do_rb_t *dev, const uint8_t frame[4], float rho_air_kgm3)
{
  if (!dev || !frame) return ESP_ERR_INVALID_ARG;

  uint16_t pc = 0, tc = 0;
  ms4525_status_t st = MS4525_STATUS_RESERVED;
  esp_err_t err = ms4525_decode(frame, &pc, &tc, &st);
  if (err != ESP_OK) return err;

  dev->last_status = st;

  /* A stale frame repeats the previous conversion: fine for the UI. Fault and reserved are not data. */
  if (st == MS4525_STATUS_FAULT || st == MS4525_STATUS_RESERVED) return ESP_ERR_INVALID_STATE;

  float dp_pa = pressure_counts_to_pa(dev, pc);

  if (!dev->zeroed) {
    dev->zero_sum_pa += dp_pa;
    dev->zero_samples++;
    if (dev->zero_samples < MS4525_ZERO_SAMPLES) return ESP_ERR_NOT_FINISHED;
    float mean = dev->zero_sum_pa / (float)dev->zero_samples;
    if (fabsf(mean) <= MS4525_ZERO_MAX_PA) {
      dev->zero_offset_pa = mean;
    } else {
      /* Moving air: keep the offset in use (0 at power-on) */
      dev->zero_rejected = true;
    }
    dev->zeroed = true;
    /* The filter starts on the first corrected reading, not on 0 */
    dev->dp_filtered_pa = dp_pa - dev->zero_offset_pa;
  }

  dp_pa -= dev->zero_offset_pa;
  dev->last_dp_pa = dp_pa;

  /* Filter dp */
  if (dev->filter_alpha >= 1.0f) {
    dev->dp_filtered_pa = dp_pa;
  } else {
    dev->dp_filtered_pa = dev->dp_filtered_pa + dev->filter_alpha * (dp_pa - dev->dp_filtered_pa);
  }

  float v_ms = airspeed_ms_from_dp(ms4525do_rb_low_cut_pa(dev->dp_filtered_pa), rho_air_kgm3);
  dev->last_v_ms = v_ms;
  dev->last_v_kmh = v_ms * 3.6f;

  return ESP_OK;
}

esp_err_t ms4525do_rb_update(ms4525do_rb_t *dev, float rho_air_kgm3)
{
  if (!dev) return ESP_ERR_INVALID_ARG;

  uint8_t buf[4];
  esp_err_t err = ms4525_read4(dev->addr_7bit, buf);
  if (err != ESP_OK) return err;
  return ms4525do_rb_update_frame(dev, buf, rho_air_kgm3);
}

float ms4525do_rb_air_density_kgm3(float p_pa, float temp_c)
{
  const float R = 287.05f; /* J/(kg*K) */
  float T = temp_c + 273.15f;
  if (T <= 0.0f) T = 273.15f;
  if (p_pa <= 0.0f) p_pa = 101325.0f;
  return p_pa / (R * T);
}

/* --- Singleton-style convenience API --- */

static ms4525do_rb_t s_ms4525;
static bool s_present = false;
static bool s_zero_logged = false;
static int64_t s_last_ok_us = 0;
static volatile bool s_zero_request = false;
static bool s_had_zero = false;
/* Written by the UI thread, read by the driver task; kept across MS4525DO_Init() */
static volatile uint8_t s_filter_level = MS4525_FILTER_DEFAULT;

esp_err_t MS4525DO_Init(void)
{
  /* Defaults:
   *  - addr: 0x28
   *  - filter: the level in use, MS4525_FILTER_DEFAULT until the settings are read
   *  - output type: A (10-90%)
   */
  ms4525do_rb_init_1psi(&s_ms4525, 0x28, ms4525do_rb_filter_alpha(s_filter_level), false);
  s_zero_logged = false;
  s_had_zero = false;
  s_last_ok_us = 0;
  esp_err_t err = ms4525do_rb_probe(&s_ms4525);
  s_present = (err == ESP_OK);
  printf("MS4525DO %s at 0x%02X\n", s_present ? "found" : "not found", s_ms4525.addr_7bit);
  return err;
}

bool MS4525DO_Present(void)
{
  return s_present;
}

esp_err_t MS4525DO_Update(float rho_air_kgm3)
{
  if (s_zero_request) {
    s_zero_request = false;
    ms4525do_rb_rezero(&s_ms4525);
    s_zero_logged = false;
  }
  s_ms4525.filter_alpha = ms4525do_rb_filter_alpha(s_filter_level);
  esp_err_t err = ms4525do_rb_update(&s_ms4525, rho_air_kgm3);
  /* During a new zero the sensor still answers: the last air speed stays on the
   * needle, so a ZERO tapped in flight (and refused) never blanks it */
  if (err == ESP_OK || (err == ESP_ERR_NOT_FINISHED && s_had_zero))
    s_last_ok_us = esp_timer_get_time();
  if (s_ms4525.zeroed)
    s_had_zero = true;
  if (s_ms4525.zeroed && !s_zero_logged) {
    s_zero_logged = true;
    if (s_ms4525.zero_rejected)
      printf("MS4525DO zero not taken: %.0f Pa, moving air? Offset %.1f Pa kept\n",
             s_ms4525.zero_sum_pa / (float)s_ms4525.zero_samples, s_ms4525.zero_offset_pa);
    else {
#ifdef RB_ENABLE_CONSOLE_DEBUG
      printf("MS4525DO zero offset %.1f Pa\n", s_ms4525.zero_offset_pa);
#endif
    }
  }
  return err;
}

void MS4525DO_Loop(float rho_air_kgm3)
{
  if (s_present)
    MS4525DO_Update(rho_air_kgm3);
}

void MS4525DO_ZeroRequest(void)
{
  s_zero_request = true;
}

void MS4525DO_SetFilter(uint8_t level)
{
  s_filter_level = level > MS4525_FILTER_MAX ? MS4525_FILTER_MAX : level;
}

uint8_t MS4525DO_Filter(void)
{
  return s_filter_level;
}

float MS4525DO_ZeroOffsetPa(void)
{
  return s_ms4525.zero_offset_pa;
}

bool MS4525DO_ZeroRefused(void)
{
  return s_ms4525.zero_rejected;
}

float MS4525DO_PressurePa(void)
{
  return s_ms4525.dp_filtered_pa;
}

float MS4525DO_AirspeedKmh(void)
{
  return ms4525do_rb_airspeed_kmh(&s_ms4525);
}

int MS4525DO_AirspeedKmh10(void)
{
  return ms4525do_rb_airspeed_kmh10(&s_ms4525);
}

uint8_t MS4525DO_FreshAirspeedKmh10(int *kmh10)
{
  if (!s_present || s_last_ok_us == 0 || esp_timer_get_time() - s_last_ok_us > MS4525DO_FRESH_US)
    return 0;
  if (kmh10 != NULL)
    *kmh10 = ms4525do_rb_airspeed_kmh10(&s_ms4525);
  return 1;
}
