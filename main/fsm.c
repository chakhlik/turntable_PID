#include "app_config.h"
#include "fsm.h"
#include "pid_controller.h"
#include "dac_control.h"
#include "mqtt_tools.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"

static const char *TAG = "FSM";

static fsm_state_t current_state = FSM_STATE_IDLE_33;
static bool tonearm_outer_closed = false;
static bool tonearm_inner_closed = false;

static const char* state_to_string(fsm_state_t state)
{
    switch (state) {
        case FSM_STATE_IDLE_33: return "idle_33";
        case FSM_STATE_IDLE_45: return "idle_45";
        case FSM_STATE_ON_33: return "on_33";
        case FSM_STATE_ON_45: return "on_45";
        case FSM_STATE_ROTATION_33: return "rotation_33";
        case FSM_STATE_ROTATION_45: return "rotation_45";
        default: return "unknown";
    }
}

static void set_state(fsm_state_t new_state)
{
    current_state = new_state;
    ESP_LOGI(TAG, "State changed to: %s", state_to_string(new_state));
    
    // Публикуем состояние в MQTT
    char msg[64];
    snprintf(msg, sizeof(msg), "{\"state\":\"%s\"}", state_to_string(new_state));
    my_mqtt_client_publish("turntable/status", msg);
}

void fsm_init(void)
{
    set_state(FSM_STATE_IDLE_33);
    dac_set_value(2048);

    // 1. Настройка выходов (S33, S45, PLAY)
    gpio_config_t out_conf = {
        .pin_bit_mask = (1ULL << GPIO_S33) | (1ULL << GPIO_S45) | (1ULL << GPIO_PLAY),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&out_conf);

    // 2. Настройка входа для кнопки (BTN_PLAY)
    gpio_config_t in_conf = {
        .pin_bit_mask = (1ULL << BTN_PLAY_STOP_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE, // Внутренняя подтяжка к 3.3В
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE    // Будем опрашивать в задаче
    };
    gpio_config(&in_conf);

    // 3. Установка начального состояния: Idle33 (согласно ТЗ)
    gpio_set_level(GPIO_S33, 1);    // Высокий уровень на S33
    gpio_set_level(GPIO_S45, 0);    // Низкий уровень на S45
    gpio_set_level(GPIO_PLAY, 0);   // Низкий уровень на Play (двигатель заблокирован)
    
    // Убедимся, что PID выключен при старте
    pid_set_mode(PID_MODE_OFF);

    ESP_LOGI(TAG, "GPIO initialized. System started in Idle33 state.");




}

fsm_state_t fsm_get_state(void)
{
    return current_state;
}

void fsm_event_play(void)
{
    ESP_LOGI(TAG, "Event: Play");
    
    switch (current_state) {
        case FSM_STATE_IDLE_33:
        case FSM_STATE_IDLE_45:
            if (!tonearm_outer_closed && !tonearm_inner_closed) {
                if (current_state == FSM_STATE_IDLE_33) {
                    set_state(FSM_STATE_ROTATION_33);
                } else {
                    set_state(FSM_STATE_ROTATION_45);
                }
                pid_start();
            } else {
                if (current_state == FSM_STATE_IDLE_33) {
                    set_state(FSM_STATE_ON_33);
                } else {
                    set_state(FSM_STATE_ON_45);
                }
            }
            break;
            
        case FSM_STATE_ON_33:
        case FSM_STATE_ON_45:
        case FSM_STATE_ROTATION_33:
        case FSM_STATE_ROTATION_45:
            set_state(current_state == FSM_STATE_ON_33 || current_state == FSM_STATE_ROTATION_33 
                     ? FSM_STATE_IDLE_33 : FSM_STATE_IDLE_45);
            pid_stop();
            dac_set_value(2048);
            break;
    }
}

void fsm_event_stop(void)
{
    fsm_event_play(); // Stop работает как toggle
}

void fsm_event_speed_33(void)
{
    ESP_LOGI(TAG, "Event: Speed 33");
    
    switch (current_state) {
        case FSM_STATE_IDLE_33:
        case FSM_STATE_ON_33:
        case FSM_STATE_ROTATION_33:
            // Уже 33, ничего не делаем
            break;
            
        case FSM_STATE_IDLE_45:
            set_state(FSM_STATE_IDLE_33);
            break;
            
        case FSM_STATE_ON_45:
            set_state(FSM_STATE_ON_33);
            pid_set_target_speed(33);
            break;
            
        case FSM_STATE_ROTATION_45:
            set_state(FSM_STATE_ROTATION_33);
            pid_set_target_speed(33);
            break;
    }
}

void fsm_event_speed_45(void)
{
    ESP_LOGI(TAG, "Event: Speed 45");
    
    switch (current_state) {
        case FSM_STATE_IDLE_45:
        case FSM_STATE_ON_45:
        case FSM_STATE_ROTATION_45:
            // Уже 45, ничего не делаем
            break;
            
        case FSM_STATE_IDLE_33:
            set_state(FSM_STATE_IDLE_45);
            break;
            
        case FSM_STATE_ON_33:
            set_state(FSM_STATE_ON_45);
            pid_set_target_speed(45);
            break;
            
        case FSM_STATE_ROTATION_33:
            set_state(FSM_STATE_ROTATION_45);
            pid_set_target_speed(45);
            break;
    }
}

void fsm_task(void *pvParameters)
{
    ESP_LOGI(TAG, "FSM task started");

    
    while (1) {
        // Проверка перехода из ON в ROTATION
        if (!tonearm_inner_closed && !tonearm_outer_closed) {
            if (current_state == FSM_STATE_ON_33 || current_state == FSM_STATE_ON_45) {
                set_state(current_state == FSM_STATE_ON_33 ? FSM_STATE_ROTATION_33 : FSM_STATE_ROTATION_45);
                pid_start();
            }
        } else {
            if (current_state == FSM_STATE_ROTATION_33 || current_state == FSM_STATE_ROTATION_45) {
                set_state(current_state == FSM_STATE_ROTATION_33 ? FSM_STATE_ON_33 : FSM_STATE_ON_45);
                pid_stop();
                dac_set_value(2048);
            }
        }
        
        lut_nvs_save();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}