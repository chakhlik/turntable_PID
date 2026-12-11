#include "button_handler.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "app_config.h"
#include "pid_controller.h"

static const char *TAG = "BTN";

// === Настройки таймингов ===
// в app_config

// === Глобальные переменные состояния ===
static button_event_callback_t user_callback = NULL;

// Сырые состояния и время последнего изменения для антидребезга
static bool last_raw_33 = true;
static bool last_raw_45 = true;
static bool last_raw_play = true;

static int64_t last_change_33 = 0;
static int64_t last_change_45 = 0;
static int64_t last_change_play = 0;

// === Состояние кнопок скорости ===
typedef struct {
    int64_t press_time;           // Время последнего нажатия
    bool waiting_for_second;      // Флаг: ждём второй клик или синхро
    bool click_sent;              // Флаг: CLICK уже отправлен
} speed_btn_state_t;

static speed_btn_state_t state_33 = {0};
static speed_btn_state_t state_45 = {0};

// Время нажатия для логики длинного нажатия Play/Stop
static int64_t press_time_play = 0;
static bool long_press_play_fired = false;

// === Внутренние функции ===
static void send_event(button_id_t btn_id, button_event_t event, button_id_t sync_id)
{
    if (user_callback == NULL) return;
    
    button_event_data_t ev = {
        .button_id = btn_id,
        .event = event,
        .sync_button_id = sync_id
    };
    user_callback(&ev);
}

// === Обработка кнопки скорости (33 или 45) ===
static void process_speed_button(
    button_id_t btn_id,
    bool raw_pressed,
    int64_t* last_change,
    bool* last_raw,
    speed_btn_state_t* state,
    speed_btn_state_t* other_state,
    button_id_t other_btn_id,
    int64_t now)
{
    // Антидребезг
    if (raw_pressed != *last_raw) {
        *last_change = now;
        *last_raw = raw_pressed;
        return;
    }
    
    if ((now - *last_change) < DEBOUNCE_MS) {
        return;
    }
    
    // === Момент нажатия (фронт) ===
    if (raw_pressed && (now - *last_change) >= DEBOUNCE_MS) {
        
        // 1. Проверяем синхронное нажатие: другая кнопка нажата недавно
        if (other_state->waiting_for_second && other_state->click_sent &&
            (now - other_state->press_time) < SYNC_WINDOW_MS) {
            // Одновременное нажатие → SYNC_PRESS
            send_event(btn_id, BTN_EVENT_SYNC_PRESS, other_btn_id);
            // Сбрасываем состояние обеих кнопок
            state->waiting_for_second = false;
            state->click_sent = false;
            other_state->waiting_for_second = false;
            other_state->click_sent = false;
            return;
        }
        
        // 2. Проверяем двойной клик
        if (state->waiting_for_second && state->click_sent &&
            (now - state->press_time) < DOUBLE_CLICK_WINDOW_MS) {
            // Второе нажатие в окне → DOUBLE_CLICK
            state->waiting_for_second = false;
            state->click_sent = false;
            send_event(btn_id, BTN_EVENT_DOUBLE_CLICK, BTN_ID_COUNT);
        } else {
            // 3. Первое нажатие → CLICK отправляется СРАЗУ
            send_event(btn_id, BTN_EVENT_CLICK, BTN_ID_COUNT);
            state->press_time = now;
            state->waiting_for_second = true;
            state->click_sent = true;
        }
    }
    
    // === Истечение окна ожидания ===
    if (state->waiting_for_second && (now - state->press_time) >= DOUBLE_CLICK_WINDOW_MS) {
        // Окно прошло, CLICK уже отправлен — просто сбрасываем флаги
        state->waiting_for_second = false;
        state->click_sent = false;
    }
}

// === Обработка кнопки Play/Stop (классическая логика) ===
static void process_play_button(bool raw_play, int64_t now)
{
    // Антидребезг
    if (raw_play != last_raw_play) {
        last_change_play = now;
        last_raw_play = raw_play;
        return;
    }
    
    if ((now - last_change_play) < DEBOUNCE_MS) {
        return;
    }
    
    // Момент нажатия
    if (raw_play && (now - last_change_play) >= DEBOUNCE_MS) {
        press_time_play = now;
        long_press_play_fired = false;
    } 
    // Удержание
    else if (raw_play && !long_press_play_fired) {
        if (now - press_time_play >= LONG_PRESS_MS) {
            send_event(BTN_ID_PLAY_STOP, BTN_EVENT_LONG_PRESS_START, BTN_ID_COUNT);
            long_press_play_fired = true;
        }
    } 
    // Отпускание
    else if (!raw_play && last_raw_play == false) {
        if (!long_press_play_fired) {
            if (now - press_time_play < LONG_PRESS_MS) {
                send_event(BTN_ID_PLAY_STOP, BTN_EVENT_CLICK, BTN_ID_COUNT);
            }
        }
    }
}

// === Главная задача ===
static void button_task(void *pvParameters)
{
    ESP_LOGI(TAG, "Button handler task started");
    
    int64_t init_time = esp_timer_get_time() / 1000;
    last_change_33 = init_time;
    last_change_45 = init_time;
    last_change_play = init_time;

    while (1) {
        int64_t now = esp_timer_get_time() / 1000;

        // Чтение текущего состояния (0 = нажата, 1 = отпущена из-за Pull-Up)
        bool raw_33 = (gpio_get_level(BTN_SPEED_33_GPIO) == 0);
        bool raw_45 = (gpio_get_level(BTN_SPEED_45_GPIO) == 0);
        bool raw_play = (gpio_get_level(BTN_PLAY_STOP_GPIO) == 0);

        // Обработка кнопок скорости
        process_speed_button(
            BTN_ID_SPEED_33, raw_33, &last_change_33, &last_raw_33, 
            &state_33, &state_45, BTN_ID_SPEED_45, now
        );
        
        process_speed_button(
            BTN_ID_SPEED_45, raw_45, &last_change_45, &last_raw_45, 
            &state_45, &state_33, BTN_ID_SPEED_33, now
        );

        // Обработка кнопки Play/Stop
        process_play_button(raw_play, now);

        if (nvs_save_pending) lut_nvs_save();

        vTaskDelay(pdMS_TO_TICKS(10)); // Опрос каждые 10 мс
    }
}

// === Публичный API ===
void button_handler_init(void)
{
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pin_bit_mask = (1ULL << BTN_SPEED_33_GPIO) | 
                        (1ULL << BTN_SPEED_45_GPIO) | 
                        (1ULL << BTN_PLAY_STOP_GPIO)
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));
    ESP_LOGI(TAG, "Buttons initialized: 33=%d, 45=%d, Play=%d (Active Low)", 
             BTN_SPEED_33_GPIO, BTN_SPEED_45_GPIO, BTN_PLAY_STOP_GPIO);
}

void button_handler_start(void)
{
    xTaskCreatePinnedToCore(
        button_task,
        "btn_task",
        3072,
        NULL,
        5,
        NULL,
        0
    );
}

void button_handler_register_callback(button_event_callback_t callback)
{
    user_callback = callback;
}