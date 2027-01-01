#include "../RB/RB02.h"


#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_28
// ESP32-S3-2.8C
#include "GT911.c"
#endif
#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_21
// ESP32-S3-2.1C
#include "CST820.c"
#endif

#if RB_02_DISPLAY_SIZE ==  RB_02_DISPLAY_18
#endif
#if RB_02_DISPLAY_SIZE ==  RB_02_DISPLAY_2834
#endif
#if RB_02_DISPLAY_SIZE ==  RB_02_DISPLAY_40
// ESP32-S3-Touch-LCD-4
#include "GT911.c"
#endif

#if RB_02_DISPLAY_SIZE ==  RB_02_DISPLAY_18
#endif
#if RB_02_DISPLAY_SIZE ==  RB_02_DISPLAY_2834
#include "CST328.c"
#endif
#if RB_02_DISPLAY_SIZE ==  RB_02_DISPLAY_40
#endif

#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_40P4
// ESP32-P4-WIFI6-Touch-LCD-4B
#include "GT911.c"
#endif

#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_35
// ESP32-S3-Touch-LCD-3.5
#include "esp_lcd_touch_ft6336/esp_lcd_touch_ft6336.c"
#include "FT6336.c"
#endif

#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_146
// ESP32-S3-Touch-LCD-1.46
#include "esp_lcd_touch_spd2010/esp_lcd_touch_spd2010.c"
#include "SPD2010_Touch.c"
#endif

#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_17
// ESP32-S3-Touch-AMOLED-1.75
#include "esp_lcd_touch_cst9217/esp_lcd_touch_cst9217.c"
#include "CST9217.c"
#endif