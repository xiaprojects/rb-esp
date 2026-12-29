
#include "RB02_NavCore.h"
#include "RB02_Knob.h"

#if defined(RB02_BUTTON_KNOB) || defined(RB_ENABLE_NAV)
#include "RB02_Navigator.h"

// TODO: be moved into shared structure
extern lv_obj_t *mbox1;
extern lv_obj_t *tv;
extern uint8_t workflow;
// TODO: Move the RB02.c code into RB02_Navigator.c
extern uint8_t DeviceIsDemoMode;
void nvsStoreDefaultScreenOrDemo();
void actionInTab(touchLocation location);

// A tap without a finger. true: it went to the screen before or after, and the caller stores it
static bool RB02_Knob_Tap(touchLocation location)
{
  // Same protections as speedBgClicked
  if (workflow <= 30)
    return false;

  if (mbox1 != NULL)
    return false;

  if (tv == NULL)
    return false;

  bool changedTab = false;
  lv_tabview_t *tabview = (lv_tabview_t *)tv;
  uint16_t cur = tabview->tab_cur;

  // Reproduce the "global" W/E tab switching behavior from speedBgClicked()
  switch (location)
  {
    case RB02_TOUCH_W:
      if (cur > 0)
      {
        cur--;
        changedTab = true;
      }
      break;

    case RB02_TOUCH_E:
      cur++;
      changedTab = true;
      if (cur >= RB02_TAB_DEV)
      {
        cur = RB02_TAB_SET;
      }
      break;

    default:
      // For N/S/CENTER etc, reuse RB02 dispatching
      actionInTab(location);
      break;
  }

  if (changedTab)
  {
    lv_tabview_set_act(tv, cur, LV_ANIM_OFF);
  }
  return changedTab;
}
#endif

#ifdef RB02_BUTTON_KNOB
void RB02_NavCore_InjectTouch(uint8_t touch_loc)
{
  if (RB02_Knob_Tap((touchLocation)touch_loc) && DeviceIsDemoMode == 0)
  {
    nvsStoreDefaultScreenOrDemo();
  }
}
#endif

#ifdef RB_ENABLE_NAV
#include <string.h>
#include "esp_timer.h"
#include "RB_Nav.h"

// The flash is written once the knob has rested, not at each of 20 steps
#define STORE_SCREEN_AFTER_US 5000000

bool RB02_ShowScreen(const char *code);

// ---- A question on the screen: the chosen button is the one marked CHECKED ----

static void choose(lv_obj_t *buttons, uint16_t button)
{
  lv_btnmatrix_clear_btn_ctrl_all(buttons, LV_BTNMATRIX_CTRL_CHECKED);
  lv_btnmatrix_set_btn_ctrl(buttons, button, LV_BTNMATRIX_CTRL_CHECKED);
  // Black with white text: the box is white and the other buttons are light grey
  lv_obj_set_style_bg_color(buttons, lv_color_black(), LV_PART_ITEMS | LV_STATE_CHECKED);
  lv_obj_set_style_bg_opa(buttons, LV_OPA_COVER, LV_PART_ITEMS | LV_STATE_CHECKED);
  lv_obj_set_style_text_color(buttons, lv_color_white(), LV_PART_ITEMS | LV_STATE_CHECKED);
}

// CANCEL is the last button of every question. The knob starts there, so that a push by mistake
// changes nothing
static void answer(RB_NavKey key)
{
  lv_obj_t *buttons = lv_msgbox_get_btns(mbox1);
  uint16_t cancel = 0;
  while (lv_btnmatrix_get_btn_text(buttons, cancel + 1) != NULL)
  {
    cancel++;
  }
  uint16_t chosen = cancel;
  for (uint16_t k = 0; k <= cancel; k++)
  {
    if (lv_btnmatrix_has_btn_ctrl(buttons, k, LV_BTNMATRIX_CTRL_CHECKED))
    {
      chosen = k;
    }
  }

  switch (key)
  {
    case RB_NAV_NONE: // just asked
      choose(buttons, cancel);
      break;

    case RB_NAV_UP: // a step to the left
      choose(buttons, chosen > 0 ? chosen - 1 : 0);
      break;

    case RB_NAV_DOWN:
      choose(buttons, chosen < cancel ? chosen + 1 : cancel);
      break;

    default:
      // As the finger on that button: its callback closes the question
      lv_btnmatrix_set_selected_btn(buttons, key == RB_NAV_PUSH ? chosen : cancel);
      lv_event_send(buttons, LV_EVENT_VALUE_CHANGED, NULL);
      break;
  }
}

static void press(RB_NavKey key)
{
  if (mbox1 != NULL)
  {
    answer(key);
    return;
  }

  switch (key)
  {
    case RB_NAV_UP:
      RB02_Knob_Tap(RB02_TOUCH_N);
      break;
    case RB_NAV_DOWN:
      RB02_Knob_Tap(RB02_TOUCH_S);
      break;
    case RB_NAV_PUSH:
      RB02_Knob_Tap(RB02_TOUCH_CENTER);
      break;
    case RB_NAV_A:
      RB02_Knob_Tap(RB02_TOUCH_W);
      break;
    case RB_NAV_B:
      RB02_Knob_Tap(RB02_TOUCH_E);
      break;
    case RB_NAV_C:
      RB02_Knob_Tap(RB02_TOUCH_NW);
      break;
    case RB_NAV_D:
      RB02_ShowScreen("MAP"); // no map in this image: nothing
      break;
    default:
      break;
  }

  if (mbox1 != NULL)
  {
    answer(RB_NAV_NONE);
  }
}

void RB02_Knob_Tick(bool ready)
{
  static bool toStore = false;
  static uint16_t screen = 0;
  static int64_t changedAt = 0;

  RB_NavKey key;
  while ((key = RB_Nav_Take()) != RB_NAV_NONE)
  {
    if (!ready || tv == NULL)
      continue;
    uint16_t before = ((lv_tabview_t *)tv)->tab_cur;
    press(key);
    uint16_t after = ((lv_tabview_t *)tv)->tab_cur;
    if (after != before)
    {
      toStore = true;
      screen = after;
      changedAt = esp_timer_get_time();
    }
  }

  if (toStore && esp_timer_get_time() - changedAt >= STORE_SCREEN_AFTER_US)
  {
    toStore = false;
    // Not if a finger or a command has gone elsewhere since
    if (DeviceIsDemoMode == 0 && ((lv_tabview_t *)tv)->tab_cur == screen)
    {
      nvsStoreDefaultScreenOrDemo();
    }
  }
}
#endif
