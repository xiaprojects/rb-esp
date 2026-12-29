/*
 * main/LVGL_Driver/RB_PanelScale.c: the 480x480 canvas reduced 3:2 onto the 320x480
 * glass of the Waveshare ESP32-S3-Touch-LCD-3.5, and the touch mapped back.
 */
#include <stdlib.h>
#include <string.h>
#include "unity.h"
#include "RB_PanelScale.h"

void setUp(void) {}
void tearDown(void) {}

static uint16_t swap16(uint16_t p) { return (uint16_t)((p >> 8) | (p << 8)); }
static int chR(uint16_t p) { return p >> 11; }
static int chG(uint16_t p) { return (p >> 5) & 0x3F; }
static int chB(uint16_t p) { return p & 0x1F; }

/* Reference: area average of the 1.5 x 1.5 input pixels under an output pixel, in half pixels */
static int reference(const uint16_t *in, int w, int ox, int oy, int (*ch)(uint16_t))
{
    int sum = 0;
    for (int sy = oy * 3; sy < oy * 3 + 3; sy++)
        for (int sx = ox * 3; sx < ox * 3 + 3; sx++)
            sum += ch(in[(sy / 2) * w + sx / 2]);
    return (sum * 2 + 9) / 18;
}

static void check_against_reference(int w, int h)
{
    uint16_t *in = malloc((size_t)w * h * 2), *buf = malloc((size_t)w * h * 2);
    for (int i = 0; i < w * h; i++)
        in[i] = (uint16_t)(rand() ^ ((unsigned)rand() << 5));
    memcpy(buf, in, (size_t)w * h * 2);
    RB_PanelScale_Shrink(buf, (uint32_t)w, (uint32_t)h);
    const int ow = w / 3 * 2, oh = h / 3 * 2;
    for (int y = 0; y < oh; y++)
        for (int x = 0; x < ow; x++)
        {
            const uint16_t out = swap16(buf[y * ow + x]);
            TEST_ASSERT_EQUAL_INT(reference(in, w, x, y, chR), chR(out));
            TEST_ASSERT_EQUAL_INT(reference(in, w, x, y, chG), chG(out));
            TEST_ASSERT_EQUAL_INT(reference(in, w, x, y, chB), chB(out));
        }
    free(in);
    free(buf);
}

/* In place, so the smallest block, one column, one row and a full stripe all have to survive the overlap */
static void test_shrink_is_the_area_average(void)
{
    srand(35);
    check_against_reference(3, 3);
    check_against_reference(3, 30);
    check_against_reference(480, 3);
    check_against_reference(480, 30);
    check_against_reference(63, 480);
}

static void test_flat_colour_is_exact(void)
{
    uint16_t px[9];
    for (uint32_t c = 0; c <= 0xFFFF; c++)
    {
        for (int i = 0; i < 9; i++)
            px[i] = (uint16_t)c;
        RB_PanelScale_Shrink(px, 3, 3);
        for (int i = 0; i < 4; i++)
            TEST_ASSERT_EQUAL_HEX16(swap16((uint16_t)c), px[i]);
    }
}

/* Same but through the weighted path: one pixel differs, so no flat shortcut */
static void test_white_does_not_overflow_into_the_next_channel(void)
{
    uint16_t px[9];
    for (int i = 0; i < 9; i++)
        px[i] = 0xFFFF;
    px[8] = 0;
    RB_PanelScale_Shrink(px, 3, 3);
    TEST_ASSERT_EQUAL_HEX16(0xFFFF, px[0]);
    TEST_ASSERT_EQUAL_HEX16(0xFFFF, px[1]);
    TEST_ASSERT_EQUAL_HEX16(0xFFFF, px[2]);
}

/* LVGL redraws parts of the screen: a part must give the pixels of the whole, or seams show */
static void test_partial_update_matches_full_frame(void)
{
    const int n = RB_PANELSCALE_CANVAS;
    uint16_t *frame = malloc((size_t)n * n * 2), *full = malloc((size_t)n * n * 2), *part = malloc((size_t)n * n * 2);
    srand(1);
    for (int i = 0; i < n * n; i++)
        frame[i] = (uint16_t)rand();
    memcpy(full, frame, (size_t)n * n * 2);
    RB_PanelScale_Shrink(full, n, n);

    int16_t x1 = 100, x2 = 203, y1 = 301, y2 = 330;
    RB_PanelScale_RoundRange(&x1, &x2);
    RB_PanelScale_RoundRange(&y1, &y2);
    const int w = x2 - x1 + 1, h = y2 - y1 + 1;
    for (int y = 0; y < h; y++)
        memcpy(part + y * w, frame + (y1 + y) * n + x1, (size_t)w * 2);
    RB_PanelScale_Shrink(part, w, h);
    for (int y = 0; y < h / 3 * 2; y++)
        TEST_ASSERT_EQUAL_HEX16_ARRAY(full + (y1 / 3 * 2 + y) * RB_PANELSCALE_IMAGE + x1 / 3 * 2,
                                      part + y * (w / 3 * 2), w / 3 * 2);
    free(frame);
    free(full);
    free(part);
}

static void test_round_range(void)
{
    for (int a = 0; a < RB_PANELSCALE_CANVAS; a++)
        for (int b = a; b < RB_PANELSCALE_CANVAS && b < a + 7; b++)
        {
            int16_t first = (int16_t)a, last = (int16_t)b;
            RB_PanelScale_RoundRange(&first, &last);
            TEST_ASSERT_TRUE(first <= a && a - first < 3 && first % 3 == 0);
            TEST_ASSERT_TRUE(last >= b && last - b < 3 && last % 3 == 2);
            TEST_ASSERT_TRUE(first >= 0 && last < RB_PANELSCALE_CANVAS);
        }
}

static void test_touch_maps_back_to_the_canvas(void)
{
    uint16_t x, y;
    TEST_ASSERT_TRUE(RB_PanelScale_PanelToCanvas(0, 80, &x, &y));
    TEST_ASSERT_EQUAL_UINT16(0, x);
    TEST_ASSERT_EQUAL_UINT16(0, y);
    TEST_ASSERT_TRUE(RB_PanelScale_PanelToCanvas(160, 240, &x, &y));
    TEST_ASSERT_EQUAL_UINT16(240, x);
    TEST_ASSERT_EQUAL_UINT16(240, y);
    TEST_ASSERT_TRUE(RB_PanelScale_PanelToCanvas(319, 399, &x, &y));
    TEST_ASSERT_EQUAL_UINT16(478, x);
    TEST_ASSERT_EQUAL_UINT16(478, y);
}

static void test_touch_on_the_black_bands_is_ignored(void)
{
    uint16_t x, y;
    TEST_ASSERT_FALSE(RB_PanelScale_PanelToCanvas(160, 79, &x, &y));
    TEST_ASSERT_FALSE(RB_PanelScale_PanelToCanvas(160, 400, &x, &y));
    TEST_ASSERT_FALSE(RB_PanelScale_PanelToCanvas(320, 240, &x, &y));
    TEST_ASSERT_FALSE(RB_PanelScale_PanelToCanvas(0x0FFF, 0x0FFF, &x, &y));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_shrink_is_the_area_average);
    RUN_TEST(test_flat_colour_is_exact);
    RUN_TEST(test_white_does_not_overflow_into_the_next_channel);
    RUN_TEST(test_partial_update_matches_full_frame);
    RUN_TEST(test_round_range);
    RUN_TEST(test_touch_maps_back_to_the_canvas);
    RUN_TEST(test_touch_on_the_black_bands_is_ignored);
    return UNITY_END();
}
