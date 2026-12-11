#include "Buzzer.h"

// AMOLED-1.75 has no buzzer and EXIO8 (P7) is the LC76G GNSS reset there: keep the symbols as no-ops.
void Buzzer_On(void)
{
#if RB_02_DISPLAY_SIZE != RB_02_DISPLAY_17
    Set_EXIO(TCA9554_EXIO8,true);
#endif
}
void Buzzer_Off(void)
{
#if RB_02_DISPLAY_SIZE != RB_02_DISPLAY_17
    Set_EXIO(TCA9554_EXIO8,false);
#endif
}