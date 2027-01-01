#include "Buzzer.h"

// AMOLED-1.75 has no buzzer and EXIO8 (P7) is the LC76G GNSS reset there: keep the symbols as no-ops.
// LCD-3.5 has none either, EXIO8 is the speaker amplifier.
// LCD-1.46 has none, and the role of EXIO8 is not documented.
// LCD-4: the buzzer is BEE_EN on the CH32V003.
void Buzzer_On(void)
{
#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_40
    CH32_SetOutput(CH32_PIN_BEE_EN, 1);
#elif RB_02_DISPLAY_SIZE != RB_02_DISPLAY_17 && RB_02_DISPLAY_SIZE != RB_02_DISPLAY_35 && RB_02_DISPLAY_SIZE != RB_02_DISPLAY_146
    Set_EXIO(TCA9554_EXIO8,true);
#endif
}
void Buzzer_Off(void)
{
#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_40
    CH32_SetOutput(CH32_PIN_BEE_EN, 0);
#elif RB_02_DISPLAY_SIZE != RB_02_DISPLAY_17 && RB_02_DISPLAY_SIZE != RB_02_DISPLAY_35 && RB_02_DISPLAY_SIZE != RB_02_DISPLAY_146
    Set_EXIO(TCA9554_EXIO8,false);
#endif
}