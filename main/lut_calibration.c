#include "lut_calibration.h"
#include "esp_log.h"
#include "app_config.h"

static const char *TAG = "LUT";

// Заглушка для компиляции
void lut_calibration_dummy(void)
{
    ESP_LOGI(TAG, "LUT calibration module loaded");
}