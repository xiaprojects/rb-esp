#pragma once

#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "../RB/RB02_Defines.h"


/*---------------------------------------------------------------
        ADC General Macros
---------------------------------------------------------------*/
//ADC1 Channels
#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_146
#define EXAMPLE_ADC1_CHAN3          ADC_CHANNEL_7              // LCD-1.46: GPIO8, GPIO4 is the touch interrupt
#else
#define EXAMPLE_ADC1_CHAN3          ADC_CHANNEL_3              // GPIO4
#endif
#define EXAMPLE_ADC_ATTEN           ADC_ATTEN_DB_12             // ADC_ATTEN_DB_12

#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_146
#define Measurement_offset 0.990476
#else
#define Measurement_offset 0.980952  
#endif

extern float BAT_analogVolts;

void BAT_Init(void);
float BAT_Get_Volts(void);