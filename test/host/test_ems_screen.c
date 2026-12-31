/*
 * RBP-008-35 and -39: the RB-04 engine screen, main/RB/RB04_EMS.c, with bar scales and number
 * limits that can be set, and their storage in RB04_EMS_Setup.c. Drawn on the recording LVGL
 * fake. Both files are included, to look at the bars and the numbers themselves.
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

/* ---- the numbers, EMSNUM --------------------------------------------------- */

#define TOP_LEFT (&ui->topLeft)
#define BOTTOM_LEFT (&ui->bottomLeft)
#define MAP_PLACE (&ui->topRight)
#define RPM_PLACE (&ui->bottomRight)

static const uint8_t FIELD[RB04_GAUGES] = {
    [RB04_OILT] = RB04_EMS_FIELD_OIL_T, [RB04_OILP] = RB04_EMS_FIELD_OIL_P, [RB04_RPM] = RB04_EMS_FIELD_RPM,
    [RB04_MAP] = RB04_EMS_FIELD_MAP, [RB04_VOLT] = RB04_EMS_FIELD_BATTERY};
static const struct { int16_t min, max; } RANGE[RB04_GAUGES] = {
    [RB04_OILT] = {-50, 200}, [RB04_OILP] = {0, 255}, [RB04_RPM] = {0, 9999}, [RB04_MAP] = {0, 255}, [RB04_VOLT] = {0, 400}};

static void reading(RB04_EmsGauge gauge, int value)
{
    switch (gauge)
    {
    case RB04_OILT: data.oilTemperature = (int16_t)value; break;
    case RB04_OILP: data.oilPressure = (uint8_t)value; break;
    case RB04_RPM: data.rpm = (uint16_t)value; break;
    case RB04_MAP: data.manifoldPressure = (uint8_t)value; break;
    case RB04_VOLT: data.batteryVoltage = (uint16_t)value; break;
    default: TEST_FAIL();
    }
    RB04_EMS_Tick(&status, &data);
}

/* Puts the gauge on the screen, with the buttons the pilot has, and gives its place */
static RB04_EMSSWidget *show(RB04_EmsGauge gauge)
{
    if ((gauge == RB04_OILP) != (strcmp(TOP_LEFT->label->text, "OIL P") == 0))
        RB04_EMS_Touch_N(ui);
    if ((gauge == RB04_VOLT) != (strcmp(BOTTOM_LEFT->label->text, "VOLT") == 0))
        RB04_EMS_Touch_S(ui);
    return gauge == RB04_RPM ? RPM_PLACE : gauge == RB04_MAP ? MAP_PLACE : gauge == RB04_VOLT ? BOTTOM_LEFT : TOP_LEFT;
}

static void set_limits(RB04_EmsGauge gauge, int a, int b, int c, int d)
{
    RB04_EmsLimits l = {(int16_t)a, (int16_t)b, (int16_t)c, (int16_t)d};
    TEST_ASSERT_EQUAL(RB04_SET_OK, RB04_EMS_SetLimits(gauge, &l));
}

#define COLOUR(c, w) TEST_ASSERT_EQUAL_HEX16(c, (w)->display->fg.full)

/* The four numbers of before, in their places, whatever the values. Covers: RBP-008-35 */
void test_numbers_never_set_are_white_as_before(void)
{
    for (int k = 0; k <= 255; k++)
    {
        char want[16];
        data.oilTemperature = (int16_t)(k - 50);
        data.manifoldPressure = (uint8_t)k;
        data.outTemperature = (int16_t)-k;
        data.rpm = (uint16_t)(k * 39);
        tick(100, 700);
        snprintf(want, sizeof(want), "%d°", k - 50);
        TEST_ASSERT_EQUAL_STRING(want, TOP_LEFT->display->text);
        snprintf(want, sizeof(want), "%d", k);
        TEST_ASSERT_EQUAL_STRING(want, MAP_PLACE->display->text);
        snprintf(want, sizeof(want), "%d°", -k);
        TEST_ASSERT_EQUAL_STRING(want, BOTTOM_LEFT->display->text);
        snprintf(want, sizeof(want), "%d", k * 39);
        TEST_ASSERT_EQUAL_STRING(want, RPM_PLACE->display->text);
        COLOUR(WHITE, TOP_LEFT);
        COLOUR(WHITE, MAP_PLACE);
        COLOUR(WHITE, BOTTOM_LEFT);
        COLOUR(WHITE, RPM_PLACE);
    }
    TEST_ASSERT_EQUAL_STRING("OIL", TOP_LEFT->label->text);
    TEST_ASSERT_EQUAL_STRING("MAP", MAP_PLACE->label->text);
    TEST_ASSERT_EQUAL_STRING("OUT TEMP.", BOTTOM_LEFT->label->text);
    TEST_ASSERT_EQUAL_STRING("RPM", RPM_PLACE->label->text);
    for (int g = 0; g < RB04_GAUGES; g++)
    {
        RB04_EMSSWidget *w = show((RB04_EmsGauge)g);
        reading((RB04_EmsGauge)g, 1);
        COLOUR(WHITE, w);
    }
}

/* Each example of remote-commands.md: one below, at and one above each limit. Covers: RBP-008-35 */
void test_numbers_of_each_example(void)
{
    static const struct { RB04_EmsGauge gauge; int l[4]; } EXAMPLES[] = {
        {RB04_OILT, {50, 90, 110, 140}}, {RB04_OILT, {50, 90, 110, 130}}, {RB04_OILP, {12, 29, 73, 102}},
        {RB04_RPM, {0, 1400, 5500, 5800}}, {RB04_OILT, {-50, 60, 118, 118}}, {RB04_OILP, {25, 55, 95, 95}},
        {RB04_RPM, {0, 0, 2700, 2700}}, {RB04_VOLT, {120, 130, 148, 155}}, {RB04_MAP, {0, 0, 255, 255}}};
    for (unsigned k = 0; k < sizeof(EXAMPLES) / sizeof(EXAMPLES[0]); k++)
    {
        RB04_EmsGauge g = EXAMPLES[k].gauge;
        const int *l = EXAMPLES[k].l;
        RB04_EMSSWidget *w = show(g);
        set_limits(g, l[0], l[1], l[2], l[3]);
        for (int i = 0; i < 12; i++)
        {
            int v = l[i / 3] + i % 3 - 1;
            if (v < RANGE[g].min || v > RANGE[g].max)
                continue;
            char at[40];
            snprintf(at, sizeof(at), "example %u, value %d", k, v);
            uint16_t want = v < l[0] || v > l[3] ? RED : v < l[1] || v > l[2] ? YELLOW : GREEN;
            if (g == RB04_MAP)
                want = WHITE; /* the line that clears a gauge */
            reading(g, v);
            TEST_ASSERT_EQUAL_HEX16_MESSAGE(want, w->display->fg.full, at);
        }
    }
}

/* Covers: RBP-008-35 */
void test_number_cleared_is_white_again(void)
{
    for (int g = 0; g < RB04_GAUGES; g++)
    {
        RB04_EMSSWidget *w = show((RB04_EmsGauge)g);
        reading((RB04_EmsGauge)g, 100);
        set_limits((RB04_EmsGauge)g, 110, 110, 120, 120);
        COLOUR(RED, w);
        set_limits((RB04_EmsGauge)g, RANGE[g].min, RANGE[g].min, RANGE[g].max, RANGE[g].max);
        COLOUR(WHITE, w);
        restart();
        w = show((RB04_EmsGauge)g);
        reading((RB04_EmsGauge)g, 100);
        COLOUR(WHITE, w);
    }
}

/* Without another tick in between, and no other number changes. Covers: RBP-008-35 */
void test_new_limits_change_the_colour_at_once(void)
{
    reading(RB04_OILT, 100);
    reading(RB04_RPM, 100);
    uint32_t texts = TOP_LEFT->display->text_calls;
    set_limits(RB04_OILT, 50, 90, 110, 140);
    COLOUR(GREEN, TOP_LEFT);
    set_limits(RB04_OILT, 50, 60, 90, 140);
    COLOUR(YELLOW, TOP_LEFT);
    set_limits(RB04_OILT, 50, 60, 70, 80);
    COLOUR(RED, TOP_LEFT);
    COLOUR(WHITE, RPM_PLACE);
    TEST_ASSERT_EQUAL_UINT32(texts, TOP_LEFT->display->text_calls); /* the number was not redrawn */
}

/* Covers: RBP-008-35, RBP-008-37 */
void test_number_of_a_lost_sensor_is_white(void)
{
    for (int g = 0; g < RB04_GAUGES; g++)
    {
        RB04_EMSSWidget *w = show((RB04_EmsGauge)g);
        set_limits((RB04_EmsGauge)g, 50, 60, 70, 80);
        reading((RB04_EmsGauge)g, 10);
        COLOUR(RED, w);
        data.emsAvailable = (uint16_t)~(1u << FIELD[g]);
        RB04_EMS_Tick(&status, &data);
        TEST_ASSERT_EQUAL_STRING("---", w->display->text);
        COLOUR(WHITE, w);
        set_limits((RB04_EmsGauge)g, 50, 61, 70, 80); /* new limits do not colour it either */
        COLOUR(WHITE, w);
        data.emsAvailable = 0xFFFF;
        RB04_EMS_Tick(&status, &data);
        COLOUR(RED, w);
    }
}

/* The source stops: the numbers stay under the INOP sign, white. Covers: RBP-008-35 */
void test_numbers_are_white_when_the_data_stops(void)
{
    RB04_EMSData source = data, now;
    source.oilTemperature = 100;
    set_limits(RB04_OILT, 50, 90, 110, 140);
    for (int k = 1; k <= 100; k++)
    {
        RB04_EMS_TakeForDisplay(&source, &now);
        RB04_EMS_Tick(&status, &now);
        COLOUR(k <= RB04_EMS_OBSOLETE_TICKS ? GREEN : WHITE, TOP_LEFT);
        TEST_ASSERT_EQUAL_STRING("100°", TOP_LEFT->display->text);
    }
    set_limits(RB04_OILT, 50, 60, 70, 80);
    COLOUR(WHITE, TOP_LEFT);
    source.obsoleteData = 0; /* a sentence */
    RB04_EMS_TakeForDisplay(&source, &now);
    RB04_EMS_Tick(&status, &now);
    COLOUR(RED, TOP_LEFT);
}

/* The bars follow the same rule: white under the INOP sign, all the rest stays, and back. Covers: RBP-008-39 */
void test_bars_are_white_when_the_data_stops(void)
{
    RB04_EMSData source = data, now;
    for (int k = 0; k < RB_EMS_VERTICAL_BARS_NUMBER; k++)
    {
        source.chtCelsius[k] = 170; /* yellow, never set */
        source.egtCelsius[k] = 700; /* green */
    }
    source.chtAvailable = 0x0D; /* CHT2 is lost */
    for (int k = 1; k <= 100; k++)
    {
        RB04_EMS_TakeForDisplay(&source, &now);
        RB04_EMS_Tick(&status, &now);
        bool live = k <= RB04_EMS_OBSOLETE_TICKS;
        TEST_ASSERT_EQUAL_HEX16(live ? YELLOW : WHITE, CHT1->barFill->bg.full);
        TEST_ASSERT_EQUAL_HEX16(live ? GREEN : WHITE, EGT1->barFill->bg.full);
        TEST_ASSERT_EQUAL_STRING("170°", CHT1->label->text);
        TEST_ASSERT_EQUAL_INT(130 - CHT1->barFill->h, CHT1->maxLine->y);
        TEST_ASSERT_INT_WITHIN(1, old_height(1, 170), CHT1->barFill->h);
        TEST_ASSERT_EQUAL_STRING("---", ui->verticalBars[2].label->text);
        TEST_ASSERT_EQUAL_INT(0, ui->verticalBars[2].barFill->h);
    }
    TEST_ASSERT_TRUE(RB04_EMS_SetScale(RB04_EMS_CHT, &ROTAX)); /* a new scale does not colour it */
    TEST_ASSERT_EQUAL_HEX16(WHITE, CHT1->barFill->bg.full);
    status.ui.displayFarenheit = 1; /* nor does the other unit */
    RB04_EMS_TakeForDisplay(&source, &now);
    RB04_EMS_Tick(&status, &now);
    TEST_ASSERT_EQUAL_HEX16(WHITE, CHT1->barFill->bg.full);
    TEST_ASSERT_EQUAL_STRING("338°", CHT1->label->text);
    source.obsoleteData = 0; /* a sentence, with the same values */
    RB04_EMS_TakeForDisplay(&source, &now);
    RB04_EMS_Tick(&status, &now);
    TEST_ASSERT_EQUAL_HEX16(RED, CHT1->barFill->bg.full);
    TEST_ASSERT_EQUAL_HEX16(GREEN, EGT1->barFill->bg.full);
}

/* Before the first sentence nothing looks like a reading */
void test_numbers_before_the_first_tick(void)
{
    TEST_ASSERT_EQUAL_STRING("---", TOP_LEFT->display->text);
    TEST_ASSERT_EQUAL_STRING("---", MAP_PLACE->display->text);
    TEST_ASSERT_EQUAL_STRING("---", BOTTOM_LEFT->display->text);
    TEST_ASSERT_EQUAL_STRING("---", RPM_PLACE->display->text);
    set_limits(RB04_OILT, 50, 60, 70, 80);
    COLOUR(WHITE, TOP_LEFT);
    tick(100, 700); /* a real 0 is drawn */
    TEST_ASSERT_EQUAL_STRING("0°", TOP_LEFT->display->text);
    TEST_ASSERT_EQUAL_STRING("0", RPM_PLACE->display->text);
}

/* Label, number and colour in one step, without a tick. Covers: RBP-008-35 */
void test_another_gauge_in_the_same_place(void)
{
    set_limits(RB04_OILT, 50, 90, 110, 140);
    set_limits(RB04_OILP, 25, 55, 95, 95); /* not selected: stored */
    set_limits(RB04_VOLT, 120, 130, 148, 155);
    data.oilTemperature = 100;
    data.oilPressure = 20;
    data.outTemperature = 15;
    data.batteryVoltage = 126;
    data.manifoldPressure = 24;
    data.rpm = 2400;
    tick(100, 700);
    COLOUR(GREEN, TOP_LEFT);
    COLOUR(WHITE, BOTTOM_LEFT);

    RB04_EMS_Touch_N(ui);
    TEST_ASSERT_EQUAL_STRING("OIL P", TOP_LEFT->label->text);
    TEST_ASSERT_EQUAL_STRING("20", TOP_LEFT->display->text);
    COLOUR(RED, TOP_LEFT);
    RB04_EMS_Touch_S(ui);
    TEST_ASSERT_EQUAL_STRING("VOLT", BOTTOM_LEFT->label->text);
    TEST_ASSERT_EQUAL_STRING("12.6", BOTTOM_LEFT->display->text);
    COLOUR(YELLOW, BOTTOM_LEFT);
    TEST_ASSERT_EQUAL_STRING("24", MAP_PLACE->display->text);
    TEST_ASSERT_EQUAL_STRING("2400", RPM_PLACE->display->text);

    RB04_EMS_Touch_N(ui);
    TEST_ASSERT_EQUAL_STRING("OIL", TOP_LEFT->label->text);
    TEST_ASSERT_EQUAL_STRING("100°", TOP_LEFT->display->text);
    COLOUR(GREEN, TOP_LEFT);
    RB04_EMS_Touch_S(ui);
    TEST_ASSERT_EQUAL_STRING("OUT TEMP.", BOTTOM_LEFT->label->text);
    TEST_ASSERT_EQUAL_STRING("15°", BOTTOM_LEFT->display->text);
    COLOUR(WHITE, BOTTOM_LEFT); /* no limits for the outside air */
    RB04_EMS_Touch_N(NULL);     /* no screen */
    RB04_EMS_Touch_S(NULL);
}

/* The same number in both gauges: the degree sign must still change */
void test_another_gauge_with_the_same_value(void)
{
    data.oilTemperature = data.oilPressure = 80;
    tick(100, 700);
    TEST_ASSERT_EQUAL_STRING("80°", TOP_LEFT->display->text);
    RB04_EMS_Touch_N(ui);
    TEST_ASSERT_EQUAL_STRING("80", TOP_LEFT->display->text);
}

void test_voltage_has_tenths(void)
{
    static const struct { int tenths; const char *text; } V[] = {
        {0, "0.0"}, {5, "0.5"}, {126, "12.6"}, {130, "13.0"}, {285, "28.5"}, {-5, "-0.5"}, {-123, "-12.3"}};
    RB04_EMSSWidget *w = show(RB04_VOLT);
    for (unsigned k = 0; k < sizeof(V) / sizeof(V[0]); k++)
    {
        reading(RB04_VOLT, V[k].tenths);
        TEST_ASSERT_EQUAL_STRING(V[k].text, w->display->text);
    }
}

/* Compared in Celsius, whatever is shown. Covers: RBP-008-35 */
void test_oil_limits_are_celsius_also_in_fahrenheit(void)
{
    status.ui.displayFarenheit = 1;
    restart();
    set_limits(RB04_OILT, 50, 90, 110, 140);
    reading(RB04_OILT, 110);
    TEST_ASSERT_EQUAL_STRING("230°", TOP_LEFT->display->text);
    COLOUR(GREEN, TOP_LEFT);
    reading(RB04_OILT, 111);
    COLOUR(YELLOW, TOP_LEFT);
    status.ui.displayFarenheit = 0;
    RB04_EMS_Tick(&status, &data);
    TEST_ASSERT_EQUAL_STRING("111°", TOP_LEFT->display->text);
    COLOUR(YELLOW, TOP_LEFT);
}

/* Covers: RBP-008-35 */
void test_limits_and_choice_stored_and_read_back(void)
{
    static const RB04_EmsLimits L[RB04_GAUGES] = {
        [RB04_OILT] = {50, 90, 110, 140}, [RB04_OILP] = {25, 55, 95, 95}, [RB04_RPM] = {0, 1400, 5500, 5800},
        [RB04_MAP] = {0, 0, 29, 30}, [RB04_VOLT] = {120, 130, 148, 155}};
    for (int g = 0; g < RB04_GAUGES; g++)
    {
        TEST_ASSERT_EQUAL(RB04_SET_OK, RB04_EMS_SetLimits((RB04_EmsGauge)g, &L[g]));
        TEST_ASSERT_EQUAL_INT(g + 1, host_stub_nvs_writes());
        TEST_ASSERT_EQUAL(RB04_SET_OK, RB04_EMS_SetLimits((RB04_EmsGauge)g, &L[g])); /* the same: not written */
        TEST_ASSERT_EQUAL_INT(g + 1, host_stub_nvs_writes());
    }
    RB04_EMS_Touch_N(ui);
    RB04_EMS_Touch_S(ui);
    memset(emsLimits, 0, sizeof(emsLimits));
    restart();
    TEST_ASSERT_EQUAL_MEMORY(L, emsLimits, sizeof(L));
    TEST_ASSERT_EQUAL_STRING("OIL P", TOP_LEFT->label->text);
    TEST_ASSERT_EQUAL_STRING("VOLT", BOTTOM_LEFT->label->text);
    reading(RB04_OILP, 60);
    COLOUR(GREEN, TOP_LEFT);
    TEST_ASSERT_EQUAL_STRING("60", TOP_LEFT->display->text);
}

/* Covers: RBP-008-35 */
void test_stored_limits_that_are_not_valid_give_no_limits(void)
{
    static const char *const KEYS[RB04_GAUGES] = {
        [RB04_OILT] = "emsLimOILT", [RB04_OILP] = "emsLimOILP", [RB04_RPM] = "emsLimRPM", [RB04_MAP] = "emsLimMAP",
        [RB04_VOLT] = "emsLimVOLT"};
    for (int g = 0; g < RB04_GAUGES; g++)
    {
        nvs_handle_t h;
        TEST_ASSERT_EQUAL(ESP_OK, nvs_open("storage", NVS_READWRITE, &h));
        RB04_EmsLimits bad = {50, 90, 80, 100}, good = {50, 60, 70, 80};
        for (int round = 0; round < 2; round++)
        {
            if (round == 0)
                nvs_set_blob(h, KEYS[g], &bad, sizeof(bad));
            else
                nvs_set_blob(h, KEYS[g], &good, sizeof(good) - 2); /* another length */
            restart();
            RB04_EMSSWidget *w = show((RB04_EmsGauge)g);
            reading((RB04_EmsGauge)g, 10);
            COLOUR(WHITE, w);
        }
        nvs_set_blob(h, KEYS[g], &good, sizeof(good));
        restart();
        RB04_EMSSWidget *w = show((RB04_EmsGauge)g);
        reading((RB04_EmsGauge)g, 10);
        COLOUR(RED, w);
    }
}

/* Covers: RBP-008-35 */
void test_limits_refused_or_not_stored(void)
{
    RB04_EmsLimits l = {50, 90, 110, 140}, bad = {50, 90, 80, 140};
    set_limits(RB04_OILT, 50, 90, 110, 140);
    TEST_ASSERT_EQUAL(RB04_SET_NOT_SHOWN, RB04_EMS_SetLimits(RB04_GAUGES, &l));
    TEST_ASSERT_EQUAL(RB04_SET_NOT_SHOWN, RB04_EMS_SetLimits((RB04_EmsGauge)-1, &l));
    TEST_ASSERT_EQUAL(RB04_SET_NOT_STORED, RB04_EMS_SetLimits(RB04_OILT, &bad));
    TEST_ASSERT_EQUAL(RB04_SET_NOT_STORED, RB04_EMS_SetLimits(RB04_OILT, NULL));
    TEST_ASSERT_EQUAL_INT(1, host_stub_nvs_writes());
    host_stub_nvs_reset(0); /* the store fails: the old limits stay */
    l.highYellow = 95;
    TEST_ASSERT_EQUAL(RB04_SET_NOT_STORED, RB04_EMS_SetLimits(RB04_OILT, &l));
    reading(RB04_OILT, 100);
    COLOUR(GREEN, TOP_LEFT);
}

/* Limits before the screen exists */
void test_limits_without_a_screen(void)
{
    free(status.ui.ems);
    status.ui.ems = NULL;
    set_limits(RB04_RPM, 0, 0, 2700, 2700);
    restart();
    reading(RB04_RPM, 2701);
    COLOUR(RED, RPM_PLACE);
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
    RUN_TEST(test_numbers_never_set_are_white_as_before);
    RUN_TEST(test_numbers_of_each_example);
    RUN_TEST(test_number_cleared_is_white_again);
    RUN_TEST(test_new_limits_change_the_colour_at_once);
    RUN_TEST(test_number_of_a_lost_sensor_is_white);
    RUN_TEST(test_numbers_are_white_when_the_data_stops);
    RUN_TEST(test_bars_are_white_when_the_data_stops);
    RUN_TEST(test_numbers_before_the_first_tick);
    RUN_TEST(test_another_gauge_in_the_same_place);
    RUN_TEST(test_another_gauge_with_the_same_value);
    RUN_TEST(test_voltage_has_tenths);
    RUN_TEST(test_oil_limits_are_celsius_also_in_fahrenheit);
    RUN_TEST(test_limits_and_choice_stored_and_read_back);
    RUN_TEST(test_stored_limits_that_are_not_valid_give_no_limits);
    RUN_TEST(test_limits_refused_or_not_stored);
    RUN_TEST(test_limits_without_a_screen);
    return UNITY_END();
}
