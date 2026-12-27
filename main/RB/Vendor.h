#pragma once

#include "lvgl.h"
// 1.1.5 Vendor Customisation
// Set The Vendor Name
#define RB_VENDOR_1 1
#define RB_VENDOR_2 2
#define RB_VENDOR_3 3
#define ENABLE_VENDOR RB_VENDOR_3

// The default settings, in the units of the NVS and of the sliders: first boot, a key never
// stored and "Reset to default" all use these
#define VENDOR_DEFAULT_BMP280_ADDRESS 0x76
#define VENDOR_DEFAULT_FILTER_OUTPUT 2
#define VENDOR_DEFAULT_FILTER_ACC 2
#define VENDOR_DEFAULT_FILTER_GYRO 3
#define VENDOR_DEFAULT_FILTER_ATTITUDE 240 // of 250: AttitudeBalanceAlpha 0.96

// Sets the defaults in RAM, stores nothing
void VendorMakeDefaultsDefault();
// "Reset to default": sets them and stores them
void VendorMakeDefaults();