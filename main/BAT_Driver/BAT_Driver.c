#include "BAT_Driver.h"
#include "../RB/RB02_Defines.h"

float BAT_analogVolts = 0;

#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_17 || RB_02_DISPLAY_SIZE == RB_02_DISPLAY_35
// Waveshare AMOLED-1.75 and LCD-3.5: GPIO4 is panel QSPI D0 / the expander interrupt, so there is no battery ADC. The AXP2101 PMU on I2C
// provides the battery voltage and owns the charger setup.
#include "../AXP2101/AXP2101.h"

#define BAT_AXP2101_INIT_ATTEMPTS 5

static bool BAT_AXP2101_Ready = false;
static uint8_t BAT_AXP2101_Attempts = 0;

static void BAT_AXP2101_TryInit(void)
{
    if (BAT_AXP2101_Ready || BAT_AXP2101_Attempts >= BAT_AXP2101_INIT_ATTEMPTS)
    {
        return;
    }
    BAT_AXP2101_Attempts++;
    BAT_AXP2101_Ready = (AXP2101_Init() == ESP_OK);
}

void BAT_Init(void)
{
    BAT_AXP2101_TryInit();
}

float BAT_Get_Volts(void)
{
    // main.c may call BAT_Init() before I2C_Init(): retry a few times once the bus is up
    BAT_AXP2101_TryInit();
    if (BAT_AXP2101_Ready)
    {
        BAT_analogVolts = (float)AXP2101_GetBattVoltage_mV() / 1000.0f;
    }
    return BAT_analogVolts;
}

#elif RB_02_DISPLAY_SIZE == RB_02_DISPLAY_40P4
// Waveshare ESP32-P4-WIFI6-Touch-LCD-4B: no known battery input
void BAT_Init(void)
{
}

float BAT_Get_Volts(void)
{
    return BAT_analogVolts;
}

#elif RB_02_DISPLAY_SIZE == RB_02_DISPLAY_40
// Waveshare ESP32-S3-Touch-LCD-4: GPIO4 is the microSD D0, the battery is read by the CH32V003 ADC over I2C.
#include "../EXIO/TCA9554PWR.h"
#include "../RB/RB02_GUIHelpers.h"

#define BAT_CH32_SAMPLES 8

void BAT_Init(void)
{
}

float BAT_Get_Volts(void)
{
    uint32_t total = 0;
    uint8_t samples = 0;
    if (!CH32_IsReady())
    {
        return BAT_analogVolts;
    }
    for (uint8_t i = 0; i < BAT_CH32_SAMPLES; i++)
    {
        uint16_t raw = 0;
        if (CH32_ReadADC(&raw) == ESP_OK)
        {
            total += raw;
            samples++;
        }
    }
    if (samples > 0)
    {
        BAT_analogVolts = RB02_CH32BatteryVolts((uint16_t)((total + samples / 2) / samples));
    }
    return BAT_analogVolts;
}

#else
const static char *ADC_TAG = "ADC";

/*---------------------------------------------------------------
        ADC Calibration  
---------------------------------------------------------------*/
static bool example_adc_calibration_init(adc_unit_t unit, adc_channel_t channel, adc_atten_t atten, adc_cali_handle_t *out_handle)
{
    adc_cali_handle_t handle = NULL;
    esp_err_t ret = ESP_FAIL;
    bool calibrated = false;

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    if (!calibrated) {
        ESP_LOGI(ADC_TAG, "calibration scheme version is %s", "Curve Fitting");
        adc_cali_curve_fitting_config_t cali_config = {
            .unit_id = unit,
            .chan = channel,
            .atten = atten,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        ret = adc_cali_create_scheme_curve_fitting(&cali_config, &handle);
        if (ret == ESP_OK) {
            calibrated = true;
        }
    }
#endif

#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    if (!calibrated) {
        ESP_LOGI(ADC_TAG, "calibration scheme version is %s", "Line Fitting");
        adc_cali_line_fitting_config_t cali_config = {
            .unit_id = unit,
            .atten = atten,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        ret = adc_cali_create_scheme_line_fitting(&cali_config, &handle);
        if (ret == ESP_OK) {
            calibrated = true;
        }
    }
#endif

    *out_handle = handle;
    if (ret == ESP_OK) {
        ESP_LOGI(ADC_TAG, "Calibration Success");
    } else if (ret == ESP_ERR_NOT_SUPPORTED || !calibrated) {
        ESP_LOGW(ADC_TAG, "eFuse not burnt, skip software calibration");
    } else {
        ESP_LOGE(ADC_TAG, "Invalid arg or no memory");
    }

    return calibrated;
}

// static void example_adc_calibration_deinit(adc_cali_handle_t handle)
// {
// #if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
//     ESP_LOGI(ADC_TAG, "deregister %s calibration scheme", "Curve Fitting");
//     ESP_ERROR_CHECK(adc_cali_delete_scheme_curve_fitting(handle));

// #elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
//     ESP_LOGI(ADC_TAG, "deregister %s calibration scheme", "Line Fitting");
//     ESP_ERROR_CHECK(adc_cali_delete_scheme_line_fitting(handle));
// #endif
// }

adc_oneshot_unit_handle_t adc1_handle;
bool do_calibration1_chan3;
adc_cali_handle_t adc1_cali_chan3_handle = NULL;

int adc_raw[2][10];                           
int voltage[2][10];                          
void ADC_Init(void)
{
    //-------------ADC1 Init---------------//
    adc_oneshot_unit_init_cfg_t init_config1 = {                          
        .unit_id = ADC_UNIT_1,                                               
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config1, &adc1_handle));      

    //-------------ADC1 Config---------------//
    adc_oneshot_chan_cfg_t config = {
        .atten = EXAMPLE_ADC_ATTEN,                                               
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, EXAMPLE_ADC1_CHAN3, &config)); 

    //-------------ADC1 Calibration Init---------------//
    do_calibration1_chan3 = example_adc_calibration_init(ADC_UNIT_1, EXAMPLE_ADC1_CHAN3, EXAMPLE_ADC_ATTEN, &adc1_cali_chan3_handle);     

    // //Tear Down
    // ESP_ERROR_CHECK(adc_oneshot_del_unit(adc1_handle));
    // if (do_calibration1_chan3) {                                                                                                                
    //     example_adc_calibration_deinit(adc1_cali_chan3_handle);                                                                                 
    // }
}

void BAT_Init(void)
{
    ADC_Init();
}
float BAT_Get_Volts(void)
{
    adc_oneshot_read(adc1_handle, EXAMPLE_ADC1_CHAN3, &adc_raw[0][0]);                                                     
    // printf( "ADC%d Channel[%d] Raw Data: %d\r\n", ADC_UNIT_1 + 1, EXAMPLE_ADC1_CHAN3, adc_raw[0][0]);                                                
    if (do_calibration1_chan3) {                                                                                           
        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(adc1_cali_chan3_handle, adc_raw[0][0], &voltage[0][0]));                    
        // printf("ADC%d Channel[%d] Cali Voltage: %d mV\r\n", ADC_UNIT_1 + 1, EXAMPLE_ADC1_CHAN3, voltage[0][0]);                
        BAT_analogVolts = (float)(voltage[0][0] * 3.0 / 1000.0) / Measurement_offset;
        // printf("BAT voltage : %.2f V\r\n", BAT_analogVolts);
    }
    return BAT_analogVolts;
}
#endif // RB_02_DISPLAY_SIZE == RB_02_DISPLAY_17
