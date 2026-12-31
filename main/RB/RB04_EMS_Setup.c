#ifdef RB_ENABLE_EMS
#include "RB04_EMS.h"

void nvsStoreEMS(uint8_t isFarenheit)
{
  //
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  if (err != ESP_OK)
  {
    printf("Error (%s) opening NVS handle!\n", esp_err_to_name(err));
  }
  else
  {
    // Read
    err = nvs_set_u8(my_handle, "isFarenheit", isFarenheit);
    nvs_close(my_handle);
  }
}

static const char *nvsKeyEmsScale(RB04_EmsBarKind kind)
{
  return kind == RB04_EMS_EGT ? "emsScaleEGT" : "emsScaleCHT";
}

static bool nvsStoreEmsBlob(const char *key, const void *value, size_t length)
{
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  if (err == ESP_OK)
  {
    err = nvs_set_blob(my_handle, key, value, length);
    if (err == ESP_OK)
      err = nvs_commit(my_handle);
    nvs_close(my_handle);
  }
  if (err != ESP_OK)
    printf("Error (%s) storing %s!\n", esp_err_to_name(err), key);
  return err == ESP_OK;
}

bool nvsStoreEmsScale(RB04_EmsBarKind kind, const RB04_EmsScale *scale)
{
  return nvsStoreEmsBlob(nvsKeyEmsScale(kind), scale, sizeof(*scale));
}

void nvsRestoreEmsScale(RB04_EmsBarKind kind, RB04_EmsScale *scale)
{
  nvs_handle_t my_handle;
  RB04_EmsScale stored;
  size_t length = sizeof(stored);
  RB04_EmsScale_Default(kind, scale);
  if (nvs_open("storage", NVS_READONLY, &my_handle) != ESP_OK)
    return;
  if (nvs_get_blob(my_handle, nvsKeyEmsScale(kind), &stored, &length) == ESP_OK && length == sizeof(stored) &&
      RB04_EmsScale_Valid(kind, &stored))
    *scale = stored;
  nvs_close(my_handle);
}

static const char *const NVS_KEY_EMS_LIMITS[RB04_GAUGES] = {
    [RB04_OILT] = "emsLimOILT",
    [RB04_OILP] = "emsLimOILP",
    [RB04_RPM] = "emsLimRPM",
    [RB04_MAP] = "emsLimMAP",
    [RB04_VOLT] = "emsLimVOLT",
};

bool nvsStoreEmsLimits(RB04_EmsGauge gauge, const RB04_EmsLimits *limits)
{
  return nvsStoreEmsBlob(NVS_KEY_EMS_LIMITS[gauge], limits, sizeof(*limits));
}

void nvsRestoreEmsLimits(RB04_EmsGauge gauge, RB04_EmsLimits *limits)
{
  nvs_handle_t my_handle;
  RB04_EmsLimits stored;
  size_t length = sizeof(stored);
  RB04_EmsLimits_None(gauge, limits);
  if (nvs_open("storage", NVS_READONLY, &my_handle) != ESP_OK)
    return;
  if (nvs_get_blob(my_handle, NVS_KEY_EMS_LIMITS[gauge], &stored, &length) == ESP_OK && length == sizeof(stored) &&
      RB04_EmsLimits_Valid(gauge, &stored))
    *limits = stored;
  nvs_close(my_handle);
}

void nvsStoreEmsChoice(uint8_t choice)
{
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
  if (err == ESP_OK)
  {
    err = nvs_set_u8(my_handle, "emsChoice", choice);
    if (err == ESP_OK)
      err = nvs_commit(my_handle);
    nvs_close(my_handle);
  }
  if (err != ESP_OK)
    printf("Error (%s) storing the chosen gauges!\n", esp_err_to_name(err));
}

uint8_t nvsRestoreEmsChoice(void)
{
  nvs_handle_t my_handle;
  uint8_t choice = 0;
  if (nvs_open("storage", NVS_READONLY, &my_handle) != ESP_OK)
    return 0;
  if (nvs_get_u8(my_handle, "emsChoice", &choice) != ESP_OK)
    choice = 0;
  nvs_close(my_handle);
  return choice;
}

static void RB04_Setup_Changed_Farenheit(lv_event_t *e)
{
  lv_obj_t *sw = (lv_obj_t *)lv_event_get_user_data(e);
  if (lv_obj_get_state(sw) & LV_STATE_CHECKED)
  {
    singletonConfig()->ui.displayFarenheit = 1;
  }
  else
  {
    singletonConfig()->ui.displayFarenheit = 0;
  }
    nvsStoreEMS(singletonConfig()->ui.displayFarenheit);
}

lv_obj_t *RB02_Setup_CreateScreen_EMS(RB02_Status *status, lv_obj_t *parent, int *lineY){
  if (true)
  {
    lv_obj_t *label = lv_label_create(parent);
    lv_obj_set_size(label, 150, 16);
    lv_obj_align(label, LV_ALIGN_CENTER, -75, *lineY);
    lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_16, 0);
    lv_label_set_text(label, "Farenheit Scale");
    lv_obj_set_style_text_color(label, lv_color_white(), 0);
    lv_obj_t *sw = lv_switch_create(parent);
    if (status->ui.displayFarenheit != 0)
    {
      lv_obj_add_state(sw, LV_STATE_CHECKED);
    }
    lv_obj_set_size(sw, 65, 40);
    lv_obj_align(sw, LV_ALIGN_CENTER, 40, *lineY);
    lv_obj_add_event_cb(sw, RB04_Setup_Changed_Farenheit, LV_EVENT_VALUE_CHANGED, sw);
    *lineY += 40;
  }
  return NULL;
}
#endif
