#pragma once

#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "lvgl.h"
#include "demos/lv_demos.h"

#include "ST7701S.h"
#include "RB02_Screen.h"
#if RB_02_DISPLAY_SIZE ==  RB_02_DISPLAY_2834
#include "CST328.h"
#elif RB_02_DISPLAY_SIZE == RB_02_DISPLAY_146
#include "SPD2010_Touch.h"
#elif RB_02_DISPLAY_SIZE == RB_02_DISPLAY_17
#include "CST9217.h"
#elif RB_02_DISPLAY_SIZE == RB_02_DISPLAY_35
#include "FT6336.h"
#else
#include "GT911.h"
#endif

/**
 * LVGL related parameters, can be adjusted by users
 *
 */
#define LVGL_PORT_H_RES             (RB_SCREEN_WIDTH)
#define LVGL_PORT_V_RES             (RB_SCREEN_HEIGHT)
#define LVGL_PORT_TICK_PERIOD_MS    (2)


/**
 * LVGL timer handle task related parameters, can be adjusted by users
 *
 */
#define LVGL_PORT_TASK_MAX_DELAY_MS (500)    // The maximum delay of the LVGL timer task, in milliseconds
#define LVGL_PORT_TASK_MIN_DELAY_MS (10)    // The minimum delay of the LVGL timer task, in milliseconds
#define LVGL_PORT_TASK_STACK_SIZE   (6 * 1024) // The stack size of the LVGL timer task, in bytes
#define LVGL_PORT_TASK_PRIORITY     (2)        // The priority of the LVGL timer task
#define LVGL_PORT_TASK_CORE         (-1)            // The core of the LVGL timer task,
// `-1` means the don't specify the core
/**
 *
 * LVGL buffer related parameters, can be adjusted by users:
 *  (These parameters will be useless if the avoid tearing function is enabled)
 *
 *  - Memory type for buffer allocation:
 *      - MALLOC_CAP_SPIRAM: Allocate LVGL buffer in PSRAM
 *      - MALLOC_CAP_INTERNAL: Allocate LVGL buffer in SRAM
 *      (The SRAM is faster than PSRAM, but the PSRAM has a larger capacity)
 *
 */

#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_17
/*
 * CO5300 QSPI AMOLED (ESP32-S3-Touch-AMOLED-1.75): the panel has its own frame memory, so no
 * RGB frame buffers and no avoid-tearing mode. Partial mode with two DMA-capable stripe buffers;
 * flush_callback starts the QSPI transfer and the panel IO transfer-done callback (CO5300_17.c)
 * calls lv_disp_flush_ready(), so LVGL renders the next stripe while the previous is on the bus.
 */
#define LVGL_PORT_QSPI_PANEL            (1)
#define LVGL_PORT_BUFFER_MALLOC_CAPS    (MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL)
#define LVGL_PORT_BUFFER_FALLBACK_CAPS  (MALLOC_CAP_SPIRAM)
#define LVGL_PORT_BUFFER_HEIGHT         (40)    // must be even (CO5300 2-pixel area alignment)
#elif RB_02_DISPLAY_SIZE == RB_02_DISPLAY_146
/*
 * SPD2010 QSPI panel (ESP32-S3-Touch-LCD-1.46): its own frame memory too, so the same partial mode. The
 * stripes are rendered on the 476x476 canvas and reduced 7:6 in the flush.
 */
#define LVGL_PORT_QSPI_PANEL            (1)
#define LVGL_PORT_SCALE_7_6             (1)
#define LVGL_PORT_BUFFER_MALLOC_CAPS    (MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL)
#define LVGL_PORT_BUFFER_FALLBACK_CAPS  (MALLOC_CAP_SPIRAM)
#define LVGL_PORT_BUFFER_HEIGHT         (42)    // must be a multiple of 7 (7x7 pixel blocks)
#elif RB_02_DISPLAY_SIZE == RB_02_DISPLAY_35
/*
 * ST7796 SPI panel (ESP32-S3-Touch-LCD-3.5): its own frame memory too, so the same partial mode as the
 * QSPI panel above. The stripes are rendered on the 480x480 canvas and reduced 3:2 in the flush.
 */
#define LVGL_PORT_QSPI_PANEL            (1)
#define LVGL_PORT_SCALE_3_2             (1)
#define LVGL_PORT_BUFFER_MALLOC_CAPS    (MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL)
#define LVGL_PORT_BUFFER_FALLBACK_CAPS  (MALLOC_CAP_SPIRAM)
#define LVGL_PORT_BUFFER_HEIGHT         (30)    // must be a multiple of 3 (3x3 pixel blocks)
#elif RB_02_DISPLAY_SIZE == RB_02_DISPLAY_40P4
/*
 * 720x720 MIPI-DSI panel (ESP32-P4-WIFI6-Touch-LCD-4B): the same partial mode. The pixel accelerator (PPA)
 * enlarges each stripe 3:2 into the frame buffer and calls back (DSI720_40P4.c). Native RGB565, no byte swap.
 */
#define LVGL_PORT_QSPI_PANEL            (1)
#define LVGL_PORT_DSI_PANEL             (1)
#define LVGL_PORT_BUFFER_MALLOC_CAPS    (MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL)
#define LVGL_PORT_BUFFER_FALLBACK_CAPS  (MALLOC_CAP_SPIRAM)
#define LVGL_PORT_BUFFER_HEIGHT         (60)    // must be even (3:2 enlargement)
#else
#define LVGL_PORT_QSPI_PANEL            (0)
#define CONFIG_EXAMPLE_LVGL_PORT_BUF_PSRAM 1
#define CONFIG_EXAMPLE_LVGL_PORT_BUF_INTERNAL 0

#if CONFIG_EXAMPLE_LVGL_PORT_BUF_PSRAM
#define LVGL_PORT_BUFFER_MALLOC_CAPS    (MALLOC_CAP_SPIRAM)
#elif CONFIG_EXAMPLE_LVGL_PORT_BUF_INTERNAL
#define LVGL_PORT_BUFFER_MALLOC_CAPS    (MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)
#endif
#define LVGL_PORT_BUFFER_HEIGHT         (100)
#endif /* RB_02_DISPLAY_SIZE == RB_02_DISPLAY_17 */
#ifndef LVGL_PORT_DSI_PANEL
#define LVGL_PORT_DSI_PANEL             (0)
#endif
#ifndef LVGL_PORT_SCALE_7_6
#define LVGL_PORT_SCALE_7_6             (0)
#endif
#ifndef LVGL_PORT_SCALE_3_2
#define LVGL_PORT_SCALE_3_2             (0)
#endif

/**
 * Avoid tering related configurations, can be adjusted by users.
 *
 */
#define LVGL_PORT_AVOID_TEAR_ENABLE     (!LVGL_PORT_QSPI_PANEL) // Set to 1 to enable (RGB panels only)
#if LVGL_PORT_AVOID_TEAR_ENABLE
/**
 * Set the avoid tearing mode:
 *      - 0: Disable avoid tearing function
 *      - 1: LCD double-buffer & LVGL full-refresh
 *      - 2: LCD triple-buffer & LVGL full-refresh
 *      - 3: LCD double-buffer & LVGL direct-mode (recommended)
 *
 */
#define LVGL_PORT_AVOID_TEAR_MODE       (3)

/**
 * Set the rotation degree of the LCD panel when the avoid tearing function is enabled:
 *      - 0: 0 degree
 *      - 90: 90 degree
 *      - 180: 180 degree
 *      - 270: 270 degree
 *
 */
#define EXAMPLE_LVGL_PORT_ROTATION_DEGREE  (0)

/**
 * Below configurations are automatically set according to the above configurations, users do not need to modify them.
 *
 */
#if LVGL_PORT_AVOID_TEAR_MODE == 1
#define LVGL_PORT_LCD_RGB_BUFFER_NUMS   (2)
#define LVGL_PORT_FULL_REFRESH          (1)
#elif LVGL_PORT_AVOID_TEAR_MODE == 2
#define LVGL_PORT_LCD_RGB_BUFFER_NUMS   (3)
#define LVGL_PORT_FULL_REFRESH          (1)
#elif LVGL_PORT_AVOID_TEAR_MODE == 3
#define LVGL_PORT_LCD_RGB_BUFFER_NUMS   (2)
#define LVGL_PORT_DIRECT_MODE           (1)
#endif /* LVGL_PORT_AVOID_TEAR_MODE */

#if EXAMPLE_LVGL_PORT_ROTATION_DEGREE == 0
#define EXAMPLE_LVGL_PORT_ROTATION_0    (1)
#else
#if EXAMPLE_LVGL_PORT_ROTATION_DEGREE == 90
#define EXAMPLE_LVGL_PORT_ROTATION_90   (1)
#elif EXAMPLE_LVGL_PORT_ROTATION_DEGREE == 180
#define EXAMPLE_LVGL_PORT_ROTATION_180  (1)
#elif EXAMPLE_LVGL_PORT_ROTATION_DEGREE == 270
#define EXAMPLE_LVGL_PORT_ROTATION_270  (1)
#endif
#ifdef LVGL_PORT_LCD_RGB_BUFFER_NUMS
#undef LVGL_PORT_LCD_RGB_BUFFER_NUMS
#define LVGL_PORT_LCD_RGB_BUFFER_NUMS   (3)
#endif
#endif /* EXAMPLE_LVGL_PORT_ROTATION_DEGREE */
#else
#define LVGL_PORT_LCD_RGB_BUFFER_NUMS   (1)
#define LVGL_PORT_FULL_REFRESH          (0)
#define LVGL_PORT_DIRECT_MODE           (0)
#endif /* LVGL_PORT_AVOID_TEAR_ENABLE */

/**
 * @brief Initialize LVGL port
 *
 * @param[in] lcd_handle: LCD panel handle
 * @param[in] tp_handle: Touch panel handle
 *
 * @return
 *      - ESP_OK: Success
 *      - ESP_ERR_INVALID_ARG: Invalid argument
 *      - Others: Fail
 */
esp_err_t LVGL_Init(esp_lcd_panel_handle_t lcd_handle, esp_lcd_touch_handle_t tp_handle);

/**
 * @brief Take LVGL mutex
 *
 * @param[in] timeout_ms: Timeout in [ms]. 0 will block indefinitely.
 *
 * @return
 *      - true:  Mutex was taken
 *      - false: Mutex was NOT taken
 */
bool LVGL_lock(int timeout_ms);

/**
 * @brief Give LVGL mutex
 *
 */
void LVGL_unlock(void);

/**
 * @brief Notifies the LVGL task when the transmission of the RGB frame buffer is completed.
 *
 * @return
 *      - true:  The tasks need to be re-scheduled
 *      - false: The tasks don't need to be re-scheduled
 */
bool LVGL_notify_rgb_vsync(void);
