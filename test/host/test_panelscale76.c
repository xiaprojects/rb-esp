/*
 * main/LVGL_Driver/RB_PanelScale76.c: the 476x476 canvas reduced 7:6 onto the 412x412
 * glass of the Waveshare ESP32-S3-Touch-LCD-1.46, and the touch mapped back.
 * Covers: #202 (1, 2)
 */
#include <stdlib.h>
#include <string.h>
#include "unity.h"
#include "RB_PanelScale76.h"

void setUp(void) {}
void tearDown(void) {}

static uint16_t swap16(uint16_t p) { return (uint16_t)((p >> 8) | (p << 8)); }
static int chR(uint16_t p) { return p >> 11; }
static int chG(uint16_t p) { return (p >> 5) & 0x3F; }
static int chB(uint16_t p) { return p & 0x1F; }

/* Reference: area average of the 7/6 x 7/6 input pixels under an output pixel, in sixths of a pixel */
static int reference(const uint16_t *in, int w, int ox, int oy, int (*ch)(uint16_t))
{
    int sum = 0;
    for (int sy = oy * 7; sy < oy * 7 + 7; sy++)
        for (int sx = ox * 7; sx < ox * 7 + 7; sx++)
            sum += ch(in[(sy / 6) * w + sx / 6]);
    return (sum * 2 + 49) / 98;
}

static void check_against_reference(int w, int h)
{
    uint16_t *in = malloc((size_t)w * h * 2), *buf = malloc((size_t)w * h * 2);
    for (int i = 0; i < w * h; i++)
        in[i] = (uint16_t)(rand() ^ ((unsigned)rand() << 5));
    memcpy(buf, in, (size_t)w * h * 2);
    RB_PanelScale76_Shrink(buf, (uint32_t)w, (uint32_t)h);
    const int ow = w / 7 * 6, oh = h / 7 * 6;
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

/* In place, so the smallest area, one column, one row and a full stripe all have to survive the overlap */
static void test_shrink_is_the_area_average(void)
{
    srand(146);
    check_against_reference(14, 7);
    check_against_reference(14, 42);
    check_against_reference(476, 7);
    check_against_reference(476, 42);
    check_against_reference(70, 476);
}

static void test_flat_colour_is_exact(void)
{
    uint16_t px[49];
    for (uint32_t c = 0; c <= 0xFFFF; c++)
    {
        for (int i = 0; i < 49; i++)
            px[i] = (uint16_t)c;
        RB_PanelScale76_Shrink(px, 7, 7);
        for (int i = 0; i < 36; i++)
            TEST_ASSERT_EQUAL_HEX16(swap16((uint16_t)c), px[i]);
    }
}

/* Same but through the weighted path: one pixel differs, so no flat shortcut */
static void test_white_does_not_overflow_into_the_next_channel(void)
{
    uint16_t px[49];
    for (int i = 0; i < 49; i++)
        px[i] = 0xFFFF;
    px[48] = 0;
    RB_PanelScale76_Shrink(px, 7, 7);
    for (int i = 0; i < 35; i++)
        TEST_ASSERT_EQUAL_HEX16(0xFFFF, px[i]);
}

/* LVGL redraws parts of the screen: a part must give the pixels of the whole, or seams show */
static void test_partial_update_matches_full_frame(void)
{
    const int n = RB_PANELSCALE76_CANVAS;
    uint16_t *frame = malloc((size_t)n * n * 2), *full = malloc((size_t)n * n * 2), *part = malloc((size_t)n * n * 2);
    srand(1);
    for (int i = 0; i < n * n; i++)
        frame[i] = (uint16_t)rand();
    memcpy(full, frame, (size_t)n * n * 2);
    RB_PanelScale76_Shrink(full, n, n);

    int16_t x1 = 100, x2 = 203, y1 = 301, y2 = 330;
    RB_PanelScale76_RoundColumns(&x1, &x2);
    RB_PanelScale76_RoundRows(&y1, &y2);
    const int w = x2 - x1 + 1, h = y2 - y1 + 1;
    for (int y = 0; y < h; y++)
        memcpy(part + y * w, frame + (y1 + y) * n + x1, (size_t)w * 2);
    RB_PanelScale76_Shrink(part, w, h);
    for (int y = 0; y < RB_PanelScale76_ToImage(h); y++)
        TEST_ASSERT_EQUAL_HEX16_ARRAY(full + (RB_PanelScale76_ToImage(y1) + y) * RB_PANELSCALE76_IMAGE + RB_PanelScale76_ToImage(x1),
                                      part + y * RB_PanelScale76_ToImage(w), RB_PanelScale76_ToImage(w));
    free(frame);
    free(full);
    free(part);
}

static void test_rounding_covers_the_area_and_stays_on_the_canvas(void)
{
    for (int a = 0; a < RB_PANELSCALE76_CANVAS; a++)
        for (int b = a; b < RB_PANELSCALE76_CANVAS && b < a + 15; b++)
        {
            int16_t first = (int16_t)a, last = (int16_t)b;
            RB_PanelScale76_RoundRows(&first, &last);
            TEST_ASSERT_TRUE(first <= a && a - first < 7 && first % 7 == 0);
            TEST_ASSERT_TRUE(last >= b && last - b < 7 && last % 7 == 6);
            TEST_ASSERT_TRUE(first >= 0 && last < RB_PANELSCALE76_CANVAS);
        }
}

/* The SPD2010 takes no other windows */
static void test_panel_columns_are_multiples_of_4(void)
{
    for (int a = 0; a < RB_PANELSCALE76_CANVAS; a++)
        for (int b = a; b < RB_PANELSCALE76_CANVAS && b < a + 15; b++)
        {
            int16_t first = (int16_t)a, last = (int16_t)b;
            RB_PanelScale76_RoundColumns(&first, &last);
            TEST_ASSERT_TRUE(first <= a && last >= b && last < RB_PANELSCALE76_CANVAS);
            TEST_ASSERT_EQUAL_INT(0, (RB_PANELSCALE76_OFFSET_X + RB_PanelScale76_ToImage(first)) % 4);
            TEST_ASSERT_EQUAL_INT(0, RB_PanelScale76_ToImage(last + 1 - first) % 4);
        }
}

static void test_touch_maps_back_to_the_canvas(void)
{
    uint16_t x, y;
    TEST_ASSERT_TRUE(RB_PanelScale76_PanelToCanvas(0, 2, &x, &y));
    TEST_ASSERT_EQUAL_UINT16(0, x);
    TEST_ASSERT_EQUAL_UINT16(0, y);
    TEST_ASSERT_TRUE(RB_PanelScale76_PanelToCanvas(204, 206, &x, &y));
    TEST_ASSERT_EQUAL_UINT16(238, x);
    TEST_ASSERT_EQUAL_UINT16(238, y);
    TEST_ASSERT_TRUE(RB_PanelScale76_PanelToCanvas(407, 409, &x, &y));
    TEST_ASSERT_EQUAL_UINT16(474, x);
    TEST_ASSERT_EQUAL_UINT16(474, y);
}

static void test_touch_on_the_black_border_is_ignored(void)
{
    uint16_t x, y;
    TEST_ASSERT_FALSE(RB_PanelScale76_PanelToCanvas(200, 1, &x, &y));
    TEST_ASSERT_FALSE(RB_PanelScale76_PanelToCanvas(200, 410, &x, &y));
    TEST_ASSERT_FALSE(RB_PanelScale76_PanelToCanvas(408, 200, &x, &y));
    TEST_ASSERT_FALSE(RB_PanelScale76_PanelToCanvas(0x0FFF, 0x0FFF, &x, &y));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_shrink_is_the_area_average);
    RUN_TEST(test_flat_colour_is_exact);
    RUN_TEST(test_white_does_not_overflow_into_the_next_channel);
    RUN_TEST(test_partial_update_matches_full_frame);
    RUN_TEST(test_rounding_covers_the_area_and_stays_on_the_canvas);
    RUN_TEST(test_panel_columns_are_multiples_of_4);
    RUN_TEST(test_touch_maps_back_to_the_canvas);
    RUN_TEST(test_touch_on_the_black_border_is_ignored);
    return UNITY_END();
}
