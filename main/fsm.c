#include "app_config.h"
#include "fsm.h"
#include "pid_controller.h"
#include "dac_control.h"
#include "led_indicator.h"
#include "esp_log.h"
#include "driver/gpio.h"

static const char *TAG = "FSM";

fsm_state_t current_state = FSM_STATE_IDLE_33;
fsm_state_t previous_state = FSM_STATE_IDLE_33;

// === Внутренняя функция: обновление физических выходов ===
static void fsm_update_outputs(void)
{
    switch (current_state) {
        case FSM_STATE_IDLE_33:
            gpio_set_level(GPIO_PLAY, 0);
            gpio_set_level(GPIO_S33, 1);
            gpio_set_level(GPIO_S45, 0);
            break;
        case FSM_STATE_IDLE_45:
            gpio_set_level(GPIO_PLAY, 0);
            gpio_set_level(GPIO_S33, 0);
            gpio_set_level(GPIO_S45, 1);
            break;
        case FSM_STATE_PLAY_33:
            gpio_set_level(GPIO_PLAY, 1);
            gpio_set_level(GPIO_S33, 1);
            gpio_set_level(GPIO_S45, 0);
            break;
        case FSM_STATE_PLAY_45:
            gpio_set_level(GPIO_PLAY, 1);
            gpio_set_level(GPIO_S33, 0);
            gpio_set_level(GPIO_S45, 1);
            break;
        case FSM_STATE_IDLE_8:
            gpio_set_level(GPIO_PLAY, 0);
            gpio_set_level(GPIO_S33, 1);  // Оба выхода High для 8 об/мин
            gpio_set_level(GPIO_S45, 1);
            break;
        case FSM_STATE_PLAY_8:
            gpio_set_level(GPIO_PLAY, 1);
            gpio_set_level(GPIO_S33, 1);
            gpio_set_level(GPIO_S45, 1);
            break;
        default:
            // Для CALIBRATION, TELEMETRY, HTML_OPTIONS GPIO не меняются
            break;
    }
}

// === Внутренняя функция: управление стробоскопом ===
static void fsm_update_strobe(void)
{
    switch (current_state) {
        case FSM_STATE_PLAY_33:
        case FSM_STATE_PLAY_8:
            // 33 1/3 и 8 1/3 об/мин → стробоскоп 50 Гц, скважность 10%
            strobe_led_set_mode(STROBE_MODE_50HZ, 10);
            break;
        case FSM_STATE_PLAY_45:
            // 45 об/мин → стробоскоп 60 Гц, скважность 10%
            strobe_led_set_mode(STROBE_MODE_60HZ, 10);
            break;
        default:
            // Во всех остальных режимах стробоскоп выключен
            strobe_led_set_mode(STROBE_MODE_OFF, 10);
            break;
    }
}

// === Внутренняя функция: применение состояния (логика + индикация) ===
static void fsm_apply_state(void)
{
    ESP_LOGI(TAG, "State changed to: %d", current_state);
   
    // 1. Обновляем GPIO только для основных 6 состояний
    if (current_state <= FSM_STATE_PLAY_8) {
        fsm_update_outputs();
    }
   
    // 2. Обновляем стробоскоп
    fsm_update_strobe();

    // 3. Применяем логику режима
    switch (current_state) {
        case FSM_STATE_IDLE_33:
            pid_set_target_speed(33);
            pid_set_mode(PID_MODE_OFF);
            dac_set_value(2048);
            led_off();  
            break;

        case FSM_STATE_IDLE_45:
            pid_set_target_speed(45);
            pid_set_mode(PID_MODE_OFF);
            dac_set_value(2048);
            led_off();  
            break;

        case FSM_STATE_PLAY_33:
            pid_set_target_speed(33);
            lut_load_from_nvs();
            pid_set_mode(PID_MODE_LUT_ACTIVE);
            led_off();  
            break;

        case FSM_STATE_PLAY_45:
            pid_set_target_speed(45);
            lut_load_from_nvs();
            pid_set_mode(PID_MODE_LUT_ACTIVE);
            led_off();  
            break;

        case FSM_STATE_IDLE_8:
            pid_set_target_speed(8);
            pid_set_mode(PID_MODE_OFF);
            dac_set_value(2048);
            led_off();  
            break;

        case FSM_STATE_PLAY_8:
            pid_set_target_speed(8);
            lut_load_from_nvs();
            pid_set_mode(PID_MODE_LUT_ACTIVE);
            led_off();  
            break;

        case FSM_STATE_LUT_CALIBRATION:
            dac_set_value(2048);
            pid_set_mode(PID_MODE_LUT_CALIBRATION);
            led_off();  
            break;

        case FSM_STATE_TELEMETRY:
            led_blink_fast();  
            pid_set_mode(PID_MODE_LUT_ACTIVE);
            break;

        case FSM_STATE_HTML_OPTIONS:
            led_on(); 
            break;
    }
}

// === Инициализация FSM ===
void fsm_init(void)
{
    ESP_LOGI(TAG, "Initializing FSM and GPIOs...");

    // Настройка GPIO выходов
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << GPIO_PLAY) | (1ULL << GPIO_S33) | (1ULL << GPIO_S45),
        .pull_down_en = 0,
        .pull_up_en = 0,
    };
    gpio_config(&io_conf);

    // Начальное состояние: Idle33
    current_state = FSM_STATE_IDLE_33;
    previous_state = FSM_STATE_IDLE_33;
   
    fsm_apply_state();
   
    ESP_LOGI(TAG, "FSM initialized. Starting in IDLE_33");
}

// === Обработчик событий кнопок ===
void fsm_handle_button_event(const button_event_data_t* event)
{
    if (event == NULL || event->event == BTN_EVENT_NONE || current_mode == PID_MODE_LUT_CALIBRATION) {
        return;
    }

    // 1. Выход из специальных режимов (приоритетная проверка)
    if (current_state == FSM_STATE_TELEMETRY || current_state == FSM_STATE_HTML_OPTIONS) {
        if (event->button_id == BTN_ID_PLAY_STOP && event->event == BTN_EVENT_CLICK) {
            ESP_LOGI(TAG, "Exiting special mode, returning to state: %d", previous_state);
            current_state = previous_state;
            fsm_apply_state();
        }
        return;
    }

    // 2. Обработка одновременного нажатия (33 + 45)
    if (event->event == BTN_EVENT_SYNC_PRESS) {
        if ((event->button_id == BTN_ID_SPEED_33 && event->sync_button_id == BTN_ID_SPEED_45) ||
            (event->button_id == BTN_ID_SPEED_45 && event->sync_button_id == BTN_ID_SPEED_33)) {
           
            previous_state = current_state;
            if (current_state == FSM_STATE_IDLE_33 || current_state == FSM_STATE_IDLE_45) {
                current_state = FSM_STATE_IDLE_8;
            } else if (current_state == FSM_STATE_PLAY_33 || current_state == FSM_STATE_PLAY_45) {
                current_state = FSM_STATE_PLAY_8;
            } else if (current_state == FSM_STATE_IDLE_8 || current_state == FSM_STATE_PLAY_8) {
                // Если уже в 8, синхронное нажатие возвращает в 33 (как дефолт)
                current_state = (current_state == FSM_STATE_IDLE_8) ? FSM_STATE_IDLE_33 : FSM_STATE_PLAY_33;
            }
            if (current_state != previous_state) fsm_apply_state();
                        
            return;
        }
    }

    // 3. Одинарные нажатия (CLICK)
    if (event->event == BTN_EVENT_CLICK) {
        if (event->button_id == BTN_ID_PLAY_STOP) {
            previous_state = current_state;
            switch (current_state) {
                case FSM_STATE_IDLE_33: current_state = FSM_STATE_PLAY_33; break;
                case FSM_STATE_PLAY_33: current_state = FSM_STATE_IDLE_33; break;
                case FSM_STATE_IDLE_45: current_state = FSM_STATE_PLAY_45; break;
                case FSM_STATE_PLAY_45: current_state = FSM_STATE_IDLE_45; break;
                case FSM_STATE_IDLE_8:  current_state = FSM_STATE_PLAY_8;  break;
                case FSM_STATE_PLAY_8:  current_state = FSM_STATE_IDLE_8;  break;
                default: break;
            }
            if (current_state != previous_state) fsm_apply_state();
        }
        else if (event->button_id == BTN_ID_SPEED_33) {
            // Выход из 45 или 8 в 33
            previous_state = current_state;
            if (current_state == FSM_STATE_IDLE_45) current_state = FSM_STATE_IDLE_33;
            else if (current_state == FSM_STATE_PLAY_45) current_state = FSM_STATE_PLAY_33;
            else if (current_state == FSM_STATE_IDLE_8) current_state = FSM_STATE_IDLE_33; 
            else if (current_state == FSM_STATE_PLAY_8) current_state = FSM_STATE_PLAY_33; 
            
            if (current_state != previous_state) fsm_apply_state();
        }
        else if (event->button_id == BTN_ID_SPEED_45) {
            // Выход из 33 или 8 в 45
            previous_state = current_state;
            if (current_state == FSM_STATE_IDLE_33) current_state = FSM_STATE_IDLE_45;
            else if (current_state == FSM_STATE_PLAY_33) current_state = FSM_STATE_PLAY_45;
            else if (current_state == FSM_STATE_IDLE_8) current_state = FSM_STATE_IDLE_45; 
            else if (current_state == FSM_STATE_PLAY_8) current_state = FSM_STATE_PLAY_45; 
            
            if (current_state != previous_state) fsm_apply_state();
        }
    }

    // 4. Длинное нажатие (LONG_PRESS_START)
    if (event->event == BTN_EVENT_LONG_PRESS_START) {
        if (event->button_id == BTN_ID_PLAY_STOP) {
            previous_state = current_state;
            if (current_state == FSM_STATE_IDLE_33 ||
                current_state == FSM_STATE_IDLE_45 ||
                current_state == FSM_STATE_IDLE_8) {
                previous_state = current_state;
                current_state = FSM_STATE_HTML_OPTIONS;
                if (current_state != previous_state) fsm_apply_state();
            }
            else if (current_state == FSM_STATE_PLAY_33 ||
                     current_state == FSM_STATE_PLAY_45 ||
                     current_state == FSM_STATE_PLAY_8) {
                previous_state = current_state;
                current_state = FSM_STATE_LUT_CALIBRATION;
                if (current_state != previous_state) fsm_apply_state();
            }
        }
    }

    // 5. Двойное нажатие (DOUBLE_CLICK)
    if (event->event == BTN_EVENT_DOUBLE_CLICK) {
        if (event->button_id == BTN_ID_SPEED_33 || event->button_id == BTN_ID_SPEED_45) {
            previous_state = current_state;
            if (current_state == FSM_STATE_PLAY_33 ||
                current_state == FSM_STATE_PLAY_45 ||
                current_state == FSM_STATE_PLAY_8) {
                previous_state = current_state;
                current_state = FSM_STATE_TELEMETRY;
                if (current_state != previous_state) fsm_apply_state();
            }
        }
    }
}

// === Получение текущего состояния ===
fsm_state_t fsm_get_state(void)
{
    return current_state;
}

void state_change_to(fsm_state_t new_state)
{
    previous_state = current_state;
    current_state = new_state;
    fsm_apply_state();
}