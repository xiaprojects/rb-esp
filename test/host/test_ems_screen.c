/*
 * RBP-008-39: the RB-04 engine screen, main/RB/RB04_EMS.c, with scales that can be set,
 * and their storage in RB04_EMS_Setup.c. Drawn on the recording LVGL fake. Both files
 * are included, to look at the bars themselves.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "unity.h"
#include "host_stubs.h"
#include "nvs.h"
#include "RB04_EMS.c"
#include "RB04_EMS_Setup.c"

static RB02_Status status;
RB02_Status *singletonConfig(void) { return &status; }

static RB04_EMSData data;
static RB04_EMSStatus *ui;

static void restart(void)
{
    free(status.ui.ems);
    status.ui.ems = NULL;
    host_stub_lvgl_reset();
    RB04_EMS_CreateScreen(lv_obj_create(NULL), &status);
    ui = (RB04_EMSStatus *)status.ui.ems;
}

void setUp(void)
{
    host_stub_nvs_reset(1);
    memset(&data, 0, sizeof(data));
    data.chtAvailable = data.egtAvailable = 0x0F;
    data.emsAvailable = 0xFFFF;
    status.ui.displayFarenheit = 0;
    restart();
}

void tearDown(void) {}

static void tick(int cht, int egt)
{
    for (int k = 0; k < RB_EMS_VERTICAL_BARS_NUMBER; k++)
    {
        data.chtCelsius[k] = (int16_t)cht;
        data.egtCelsius[k] = (int16_t)egt;
    }
    RB04_EMS_Tick(&status, &data);
}

#define CHT1 (&ui->verticalBars[0])
#define EGT1 (&ui->verticalBars[1])
#define GREEN lv_color_make(0, 255, 0).full
#define YELLOW lv_color_make(255, 255, 0).full
#define RED lv_color_make(255, 0, 0).full
#define WHITE lv_color_make(255, 255, 255).full

static const RB04_EmsScale ROTAX = {40, 170, 40, 135, 150};
static const RB04_EmsScale LYCOMING = {40, 280, 65, 224, 260};
static const RB04_EmsScale ROTAX_EGT = {400, 950, 400, 850, 880};

static void ticks_are(RB04_EmsBarKind kind, const char *a, const char *b, const char *c, const char *d)
{
    const char *want[] = {a, b, c, d};
    for (int i = 0; i < 4; i++)
        TEST_ASSERT_EQUAL_STRING(want[i], ui->ticks[kind][i]->text);
}

/* The height with the fixed limits, RB04_EMS.c until RBP-008. Frozen here, do not change it. */
static int old_height(int isCHT, int celsius)
{
    int16_t f = (int16_t)(celsius * 9.0f / 5.0f + 32.0f + 0.5f);
    int16_t min = isCHT ? 100 : 750, max = isCHT ? 400 : 1450;
    float n = (f - (float)min) / (float)(max - min);
    n = n < 0 ? 0 : n > 1 ? 1 : n;
    return (lv_coord_t)(n * 260.0f);
}

/* ---- never set: as before ------------------------------------------------- */

/* Covers: RBP-008-39 */
void test_never_set_heights_within_one_pixel(void)
{
    for (int c = -50; c <= 1100; c++)
    {
        restart();
        tick(c, c);
        char at[16];
        snprintf(at, sizeof(at), "%d C", c);
        TEST_ASSERT_INT_WITHIN_MESSAGE(1, old_height(1, c), CHT1->barFill->h, at);
        TEST_ASSERT_INT_WITHIN_MESSAGE(1, old_height(0, c), EGT1->barFill->h, at);
        TEST_ASSERT_INT_WITHIN_MESSAGE(1, 130 - old_height(1, c), CHT1->maxLine->y, at);
        TEST_ASSERT_INT_WITHIN_MESSAGE(1, 130 - old_height(0, c), EGT1->maxLine->y, at);
        TEST_ASSERT_EQUAL_INT(130 - CHT1->barFill->h + 12, CHT1->triangleDirection->y);
        TEST_ASSERT_EQUAL_HEX16(c <= 165 ? GREEN : c <= 183 ? YELLOW : RED, CHT1->barFill->bg.full);
        TEST_ASSERT_EQUAL_HEX16(c <= 732 ? GREEN : c <= 788 ? YELLOW : RED, EGT1->barFill->bg.full);
    }
}

/* Covers: RBP-008-39 */
void test_never_set_scale_numbers(void)
{
    static const int CHT_Y[] = {-130, -43, 44, 130}, EGT_Y[] = {-130, -44, 41, 127}; /* as they were */
    for (int f = 0; f < 2; f++)
    {
        status.ui.displayFarenheit = (uint8_t)f;
        restart();
        if (f)
        {
            ticks_are(RB04_EMS_CHT, "400°", "300°", "200°", "100°");
            ticks_are(RB04_EMS_EGT, "1450°", "1220°", "990°", "760°");
        }
        else
        {
            ticks_are(RB04_EMS_CHT, "200°", "140°", "90°", "30°");
            ticks_are(RB04_EMS_EGT, "780°", "650°", "530°", "400°");
        }
        for (int i = 0; i < 4; i++)
        {
            TEST_ASSERT_INT_WITHIN(1, CHT_Y[i], ui->ticks[RB04_EMS_CHT][i]->y);
            TEST_ASSERT_INT_WITHIN(1, EGT_Y[i], ui->ticks[RB04_EMS_EGT][i]->y);
            TEST_ASSERT_EQUAL_INT(-180, ui->ticks[RB04_EMS_CHT][i]->x);
            TEST_ASSERT_EQUAL_INT(180, ui->ticks[RB04_EMS_EGT][i]->x);
        }
    }
}

/* ---- the colour changes at once ------------------------------------------- */

/* From 1 degree under to 1 over is under 4 F: it used to stay yellow. Covers: RBP-008-39 */
void test_colour_changes_at_once(void)
{
    tick(182, 787);
    TEST_ASSERT_EQUAL_HEX16(YELLOW, CHT1->barFill->bg.full);
    tick(184, 789);
    TEST_ASSERT_EQUAL_HEX16(RED, CHT1->barFill->bg.full);
    TEST_ASSERT_EQUAL_HEX16(RED, EGT1->barFill->bg.full);
    TEST_ASSERT_EQUAL_STRING("184°", CHT1->label->text);
    tick(183, 788);
    TEST_ASSERT_EQUAL_HEX16(YELLOW, CHT1->barFill->bg.full);
    TEST_ASSERT_EQUAL_HEX16(YELLOW, EGT1->barFill->bg.full);
    tick(165, 732);
    tick(166, 733);
    TEST_ASSERT_EQUAL_HEX16(YELLOW, CHT1->barFill->bg.full);
    tick(165, 732);
    TEST_ASSERT_EQUAL_HEX16(GREEN, CHT1->barFill->bg.full);
    TEST_ASSERT_EQUAL_HEX16(GREEN, EGT1->barFill->bg.full);
}

/* ---- a new scale ----------------------------------------------------------- */

/* Without another tick in between. Covers: RBP-008-39 */
void test_new_scale_changes_everything_at_once(void)
{
    tick(160, 700);
    tick(145, 700); /* the maximum stays at 160 */
    TEST_ASSERT_EQUAL_HEX16(GREEN, CHT1->barFill->bg.full);
    lv_obj_t egt = *EGT1->barFill;

    TEST_ASSERT_TRUE(RB04_EMS_SetScale(RB04_EMS_CHT, &ROTAX));
    ticks_are(RB04_EMS_CHT, "170°", "130°", "90°", "50°");
    TEST_ASSERT_EQUAL_INT(-130, ui->ticks[RB04_EMS_CHT][0]->y);
    TEST_ASSERT_EQUAL_INT(130 - 180, ui->ticks[RB04_EMS_CHT][1]->y); /* 90 / 130 of 260 */
    TEST_ASSERT_EQUAL_INT(130 - 100, ui->ticks[RB04_EMS_CHT][2]->y);
    TEST_ASSERT_EQUAL_INT(130 - 20, ui->ticks[RB04_EMS_CHT][3]->y);
    TEST_ASSERT_EQUAL_HEX16(YELLOW, CHT1->barFill->bg.full);
    TEST_ASSERT_EQUAL_INT(210, CHT1->barFill->h); /* 105 / 130 of 260 */
    TEST_ASSERT_EQUAL_INT(130 - 105, CHT1->barFill->y);
    TEST_ASSERT_EQUAL_INT(130 - 210 + 12, CHT1->triangleDirection->y);
    TEST_ASSERT_EQUAL_INT(130 - 240, CHT1->maxLine->y);
    TEST_ASSERT_EQUAL_STRING("145°", CHT1->label->text);

    /* The other kind is not touched */
    ticks_are(RB04_EMS_EGT, "780°", "650°", "530°", "400°");
    TEST_ASSERT_EQUAL_MEMORY(&egt, EGT1->barFill, sizeof(egt));
    TEST_ASSERT_TRUE(RB04_EMS_SetScale(RB04_EMS_EGT, &ROTAX_EGT));
    ticks_are(RB04_EMS_EGT, "950°", "770°", "590°", "410°");
    ticks_are(RB04_EMS_CHT, "170°", "130°", "90°", "50°");
}

/* A reading too small a change to draw is used by the new scale. Covers: RBP-008-39 */
void test_new_scale_uses_the_last_reading(void)
{
    tick(150, 700);
    tick(151, 700);
    TEST_ASSERT_EQUAL_STRING("150°", CHT1->label->text);
    TEST_ASSERT_TRUE(RB04_EMS_SetScale(RB04_EMS_CHT, &ROTAX));
    TEST_ASSERT_EQUAL_HEX16(RED, CHT1->barFill->bg.full);
    TEST_ASSERT_EQUAL_STRING("151°", CHT1->label->text);
}

/* Covers: RBP-008-39 */
void test_not_warm_yet_is_white(void)
{
    TEST_ASSERT_TRUE(RB04_EMS_SetScale(RB04_EMS_CHT, &LYCOMING));
    tick(65, 700);
    TEST_ASSERT_EQUAL_HEX16(WHITE, CHT1->barFill->bg.full);
    tick(66, 700);
    TEST_ASSERT_EQUAL_HEX16(GREEN, CHT1->barFill->bg.full);
}

/* The numbers go down in order and stay on the scale, for every span. Covers: RBP-008-39 */
void test_scale_numbers_of_every_span(void)
{
    for (int top = 40; top <= 1000; top++)
    {
        RB04_EmsScale s = {0, top, 0, 0, 0};
        TEST_ASSERT_TRUE(RB04_EMS_SetScale(RB04_EMS_EGT, &s));
        int before = top + 1, y = -131;
        for (int i = 0; i < 4; i++)
        {
            int shown = atoi(ui->ticks[RB04_EMS_EGT][i]->text);
            TEST_ASSERT_TRUE(shown < before && shown >= 0);
            TEST_ASSERT_TRUE(ui->ticks[RB04_EMS_EGT][i]->y > y);
            TEST_ASSERT_INT_WITHIN(1, 130 - 260 * shown / top, ui->ticks[RB04_EMS_EGT][i]->y);
            before = shown;
            y = ui->ticks[RB04_EMS_EGT][i]->y;
        }
    }
}

/* Steps rounded to tens, up and down; the last number never below the scale */
void test_scale_numbers_are_round(void)
{
    static const RB04_EmsScale UP = {40, 150, 40, 120, 135}, DOWN = {40, 140, 40, 105, 120};
    TEST_ASSERT_TRUE(RB04_EMS_SetScale(RB04_EMS_CHT, &UP)); /* 36.7 */
    ticks_are(RB04_EMS_CHT, "150°", "110°", "70°", "40°");
    TEST_ASSERT_TRUE(RB04_EMS_SetScale(RB04_EMS_CHT, &DOWN)); /* 33.3 */
    ticks_are(RB04_EMS_CHT, "140°", "110°", "80°", "50°");
}

/* ---- Fahrenheit ------------------------------------------------------------ */

/* Covers: RBP-008-39 */
void test_fahrenheit(void)
{
    status.ui.displayFarenheit = 1;
    restart();
    TEST_ASSERT_EQUAL_STRING("FAHRENHEIT", ui->unit->text);
    TEST_ASSERT_TRUE(RB04_EMS_SetScale(RB04_EMS_CHT, &ROTAX));
    ticks_are(RB04_EMS_CHT, "338°", "266°", "194°", "122°");
    tick(150, 700);
    TEST_ASSERT_EQUAL_HEX16(YELLOW, CHT1->barFill->bg.full);
    TEST_ASSERT_EQUAL_STRING("302°", CHT1->label->text);
    TEST_ASSERT_EQUAL_INT(220, CHT1->barFill->h);
    tick(151, 700);
    TEST_ASSERT_EQUAL_HEX16(RED, CHT1->barFill->bg.full);
    TEST_ASSERT_EQUAL_STRING("304°", CHT1->label->text);
}

/* Changed in the settings: no number stays in the other unit */
void test_unit_changed_while_running(void)
{
    data.oilTemperature = 90;
    data.outTemperature = 20;
    tick(150, 700);
    status.ui.displayFarenheit = 1;
    tick(150, 700);
    TEST_ASSERT_EQUAL_STRING("FAHRENHEIT", ui->unit->text);
    ticks_are(RB04_EMS_CHT, "400°", "300°", "200°", "100°");
    ticks_are(RB04_EMS_EGT, "1450°", "1220°", "990°", "760°");
    TEST_ASSERT_EQUAL_STRING("302°", CHT1->label->text);
    TEST_ASSERT_EQUAL_STRING("1292°", EGT1->label->text);
    TEST_ASSERT_EQUAL_STRING("194°", ui->topLeft.display->text);
    TEST_ASSERT_EQUAL_STRING("68°", ui->bottomLeft.display->text);
    status.ui.displayFarenheit = 0;
    tick(150, 700);
    TEST_ASSERT_EQUAL_STRING("CELSIUS", ui->unit->text);
    TEST_ASSERT_EQUAL_STRING("150°", CHT1->label->text);
    TEST_ASSERT_EQUAL_STRING("90°", ui->topLeft.display->text);
}

/* ---- a lost probe ---------------------------------------------------------- */

static void lost_probe_is_drawn(void)
{
    TEST_ASSERT_EQUAL_STRING("---", CHT1->label->text);
    TEST_ASSERT_EQUAL_STRING("", CHT1->triangleDirection->text);
    TEST_ASSERT_EQUAL_INT(0, CHT1->barFill->h);
}

/* Covers: RBP-008-39 */
void test_lost_probe_before_and_after_a_new_scale(void)
{
    tick(160, 700);
    data.chtAvailable = 0x0E;
    tick(160, 700);
    lost_probe_is_drawn();
    TEST_ASSERT_TRUE(RB04_EMS_SetScale(RB04_EMS_CHT, &ROTAX));
    lost_probe_is_drawn();
    TEST_ASSERT_EQUAL_INT(130 - 240, CHT1->maxLine->y); /* what it saw before, on the new scale */
    tick(160, 700);
    lost_probe_is_drawn();
    status.ui.displayFarenheit = 1;
    tick(160, 700);
    lost_probe_is_drawn();
    data.chtAvailable = 0x0F;
    tick(160, 700);
    TEST_ASSERT_EQUAL_STRING("320°", CHT1->label->text);
    TEST_ASSERT_EQUAL_HEX16(RED, CHT1->barFill->bg.full);
}

/* A scale that comes before the first reading, or before the screen */
void test_new_scale_without_a_reading(void)
{
    TEST_ASSERT_TRUE(RB04_EMS_SetScale(RB04_EMS_CHT, &ROTAX));
    TEST_ASSERT_EQUAL_STRING("--", CHT1->label->text);
    TEST_ASSERT_EQUAL_INT(0, CHT1->barFill->h);
    TEST_ASSERT_TRUE(lv_obj_has_flag(CHT1->maxLine, LV_OBJ_FLAG_HIDDEN));
    free(status.ui.ems);
    status.ui.ems = NULL;
    TEST_ASSERT_TRUE(RB04_EMS_SetScale(RB04_EMS_CHT, &LYCOMING));
    restart();
    ticks_are(RB04_EMS_CHT, "280°", "200°", "120°", "40°");
}

/* ---- stored ---------------------------------------------------------------- */

/* Covers: RBP-008-39 */
void test_stored_and_read_back(void)
{
    TEST_ASSERT_TRUE(RB04_EMS_SetScale(RB04_EMS_CHT, &ROTAX));
    TEST_ASSERT_EQUAL_INT(1, host_stub_nvs_writes());
    TEST_ASSERT_TRUE(RB04_EMS_SetScale(RB04_EMS_CHT, &ROTAX)); /* the same: not written again */
    TEST_ASSERT_EQUAL_INT(1, host_stub_nvs_writes());
    restart();
    ticks_are(RB04_EMS_CHT, "170°", "130°", "90°", "50°");
    ticks_are(RB04_EMS_EGT, "780°", "650°", "530°", "400°"); /* never set */
    TEST_ASSERT_TRUE(RB04_EMS_SetScale(RB04_EMS_EGT, &ROTAX_EGT));
    restart();
    TEST_ASSERT_EQUAL_MEMORY(&ROTAX, &emsScale[RB04_EMS_CHT], sizeof(ROTAX));
    TEST_ASSERT_EQUAL_MEMORY(&ROTAX_EGT, &emsScale[RB04_EMS_EGT], sizeof(ROTAX_EGT));
}

/* Covers: RBP-008-39 */
void test_stored_value_that_is_not_valid_gives_the_default(void)
{
    RB04_EmsScale def;
    RB04_EmsScale_Default(RB04_EMS_CHT, &def);
    nvs_handle_t h;
    TEST_ASSERT_EQUAL(ESP_OK, nvs_open("storage", NVS_READWRITE, &h));
    RB04_EmsScale bad = {40, 170, 40, 150, 135}; /* yellow above red */
    nvs_set_blob(h, "emsScaleCHT", &bad, sizeof(bad));
    restart();
    TEST_ASSERT_EQUAL_MEMORY(&def, &emsScale[RB04_EMS_CHT], sizeof(def));
    nvs_set_blob(h, "emsScaleCHT", &ROTAX, sizeof(ROTAX) - 2); /* another length */
    restart();
    TEST_ASSERT_EQUAL_MEMORY(&def, &emsScale[RB04_EMS_CHT], sizeof(def));
}

/* Covers: RBP-008-39 */
void test_refused_or_not_stored_keeps_the_old_scale(void)
{
    tick(145, 700);
    TEST_ASSERT_TRUE(RB04_EMS_SetScale(RB04_EMS_CHT, &ROTAX));
    RB04_EmsScale bad = {40, 170, 40, 150, 135};
    TEST_ASSERT_FALSE(RB04_EMS_SetScale(RB04_EMS_CHT, &bad));
    TEST_ASSERT_FALSE(RB04_EMS_SetScale(RB04_EMS_CHT, NULL));
    TEST_ASSERT_FALSE(RB04_EMS_SetScale((RB04_EmsBarKind)2, &ROTAX));
    TEST_ASSERT_EQUAL_INT(1, host_stub_nvs_writes());
    host_stub_nvs_reset(0); /* the store fails */
    TEST_ASSERT_FALSE(RB04_EMS_SetScale(RB04_EMS_CHT, &LYCOMING));
    ticks_are(RB04_EMS_CHT, "170°", "130°", "90°", "50°");
    TEST_ASSERT_EQUAL_HEX16(YELLOW, CHT1->barFill->bg.full);
    TEST_ASSERT_EQUAL_MEMORY(&ROTAX, &emsScale[RB04_EMS_CHT], sizeof(ROTAX));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_never_set_heights_within_one_pixel);
    RUN_TEST(test_never_set_scale_numbers);
    RUN_TEST(test_colour_changes_at_once);
    RUN_TEST(test_new_scale_changes_everything_at_once);
    RUN_TEST(test_new_scale_uses_the_last_reading);
    RUN_TEST(test_not_warm_yet_is_white);
    RUN_TEST(test_scale_numbers_of_every_span);
    RUN_TEST(test_scale_numbers_are_round);
    RUN_TEST(test_fahrenheit);
    RUN_TEST(test_unit_changed_while_running);
    RUN_TEST(test_lost_probe_before_and_after_a_new_scale);
    RUN_TEST(test_new_scale_without_a_reading);
    RUN_TEST(test_stored_and_read_back);
    RUN_TEST(test_stored_value_that_is_not_valid_gives_the_default);
    RUN_TEST(test_refused_or_not_stored_keeps_the_old_scale);
    return UNITY_END();
}
