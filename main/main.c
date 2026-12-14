#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "driver/gpio.h"

#include "wifi_sta.h"
#include "mqtt_tools.h"
#include "fsm.h"
#include "pid_controller.h"
#include "dac_control.h"
#include "mcpwm_capture.h"
#include "udp_telemetry.h"
#include "led_indicator.h"
#include "button_handler.h"
#include "app_config.h"

static const char *TAG = "MAIN";


void app_main(void)
{
    ESP_LOGI(TAG, "=== Turntable PID - FSM + LUT ===");

    strobe_led_init();  
    
    // testing part
    //ESP_LOGI("TEST", "strobe self-test");
    //strobe_led_set_mode(STROBE_MODE_50HZ, 50);
    //vTaskDelay(pdMS_TO_TICKS(3000));      // 3 с непрерывного мигания
    //strobe_led_set_mode(STROBE_MODE_OFF, 50);
    

    led_init();
    led_task_start();
    led_blink_fast();
    
    // 1. Инициализация NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // 2. WiFi STA
    wifi_sta_init();
    
    // Ждем подключения WiFi
    int retry = 0;
    while (!wifi_sta_is_connected() && retry < 20) {
        vTaskDelay(pdMS_TO_TICKS(500));
        retry++;
    }
    
    if (!wifi_sta_is_connected()) {
        ESP_LOGE(TAG, "Failed to connect to WiFi");
        return;
    }
    
    ESP_LOGI(TAG, "WiFi connected");

    
    
    // 3. DAC
    dac_init();
    
    // 4. PID
    pid_init();
    
    // 5. Capture
    // Было: mcpwm_capture_init(GPIO_NUM_19);
    // Стало:
    //gptimer_capture_init(CAPTURE_GPIO_NUM); перенесено в pid_controller
    
    
    

    // 7. MQTT
    my_mqtt_client_init();

    // 8. Инициализация кнопок
    button_handler_init();
    button_handler_register_callback(fsm_handle_button_event);

    // 6. FSM
    fsm_init();
    button_handler_start();

    // 9. загрузка таблиц LUT из NVRAM
    lut_load_from_nvs();

    
    // Задачи
    xTaskCreatePinnedToCore(
        udp_telemetry_task,
        "udp_telemetry",
        4096,
        NULL,
        5,
        NULL,
        0       // Core 0
    );
    
    xTaskCreatePinnedToCore(
        pid_task,
        "pid_task",
        8162,
        NULL,
        15,
        NULL,
        1       // Core 1
    );
    
    //xTaskCreatePinnedToCore(
    //    fsm_task,
    //    "fsm_task",
    //    8192,
    //    NULL,
    //    10,
    //    NULL,
    //    0       // Core 0
    //);
    
    //xTaskCreatePinnedToCore(
    //    lut_calibration_task,
    //    "lut_cal",
    //    4096,
    //    NULL,
    //    8,
    //    NULL,
    //    0
    //);
    
    ESP_LOGI(TAG, "System started");
    led_off();
    
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}