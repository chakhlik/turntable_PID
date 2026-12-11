#include "button_handler.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "app_config.h"

static const char *TAG = "BTN";

// === Настройки таймингов ===
#define DEBOUNCE_MS         30      // Время антидребезга
#define LONG_PRESS_MS       1000    // Порог длинного нажатия (для Play/Stop)
#define SYNC_WINDOW_MS      100     // Окно для определения одновременного нажатия 33 и 45

// === Глобальные переменные состояния ===
static button_event_callback_t user_callback = NULL;

// Сырые состояния и время последнего изменения для антидребезга
static bool last_raw_33 = true;
static bool last_raw_45 = true;
static bool last_raw_play = true;

static int64_t last_change_33 = 0;
static int64_t last_change_45 = 0;
static int64_t last_change_play = 0;

// Время нажатия для логики синхронизации и длинного нажатия
static int64_t press_time_33 = 0;
static int64_t press_time_45 = 0;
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

static void button_task(void *pvParameters)
{
    ESP_LOGI(TAG, "Button handler task started");
    
    // Инициализация временных меток
    last_change_33 = esp_timer_get_time() / 1000;
    last_change_45 = esp_timer_get_time() / 1000;
    last_change_play = esp_timer_get_time() / 1000;

    while (1) {
        int64_t now = esp_timer_get_time() / 1000; // Текущее время в мс

        // Чтение текущего состояния (0 = нажата, 1 = отпущена из-за Pull-Up)
        bool raw_33 = (gpio_get_level(BTN_SPEED_33_GPIO) == 0);
        bool raw_45 = (gpio_get_level(BTN_SPEED_45_GPIO) == 0);
        bool raw_play = (gpio_get_level(BTN_PLAY_STOP_GPIO) == 0);

        // --- Обновление таймеров антидребезга ---
        if (raw_33 != last_raw_33) { last_change_33 = now; last_raw_33 = raw_33; }
        if (raw_45 != last_raw_45) { last_change_45 = now; last_raw_45 = raw_45; }
        if (raw_play != last_raw_play) { last_change_play = now; last_raw_play = raw_play; }

        // =========================================================
        // 1. КНОПКА 33: Срабатывание в момент нажатия
        // =========================================================
        if (raw_33 && (now - last_change_33 == DEBOUNCE_MS)) {
            press_time_33 = now;
            
            // Проверяем, не удерживается ли уже кнопка 45 в пределах окна синхронизации
            if (raw_45 && press_time_45 > 0 && (now - press_time_45 < SYNC_WINDOW_MS)) {
                send_event(BTN_ID_SPEED_33, BTN_EVENT_SYNC_PRESS, BTN_ID_SPEED_45);
            } else {
                // Одинарное нажатие срабатывает сразу
                send_event(BTN_ID_SPEED_33, BTN_EVENT_CLICK, BTN_ID_COUNT);
            }
        }

        // =========================================================
        // 2. КНОПКА 45: Срабатывание в момент нажатия
        // =========================================================
        if (raw_45 && (now - last_change_45 == DEBOUNCE_MS)) {
            press_time_45 = now;
            
            // Проверяем, не удерживается ли уже кнопка 33 в пределах окна синхронизации
            if (raw_33 && press_time_33 > 0 && (now - press_time_33 < SYNC_WINDOW_MS)) {
                send_event(BTN_ID_SPEED_45, BTN_EVENT_SYNC_PRESS, BTN_ID_SPEED_33);
            } else {
                // Одинарное нажатие срабатывает сразу
                send_event(BTN_ID_SPEED_45, BTN_EVENT_CLICK, BTN_ID_COUNT);
            }
        }

        // =========================================================
        // 3. КНОПКА PLAY/STOP: Срабатывание по удержанию или отпусканию
        // =========================================================
        if (raw_play && (now - last_change_play == DEBOUNCE_MS)) {
            // Момент нажатия: сбрасываем флаги и запоминаем время
            press_time_play = now;
            long_press_play_fired = false;
        } 
        else if (raw_play && !long_press_play_fired) {
            // Удержание: проверяем, не достигнут ли порог длинного нажатия
            if (now - press_time_play >= LONG_PRESS_MS) {
                send_event(BTN_ID_PLAY_STOP, BTN_EVENT_LONG_PRESS_START, BTN_ID_COUNT);
                long_press_play_fired = true;
            }
        } 
        else if (!raw_play && last_raw_play == false) {
            // Момент отпускания
            if (!long_press_play_fired) {
                // Если это был короткий клик (меньше LONG_PRESS_MS), отправляем событие
                if (now - press_time_play < LONG_PRESS_MS) {
                    send_event(BTN_ID_PLAY_STOP, BTN_EVENT_CLICK, BTN_ID_COUNT);
                }
            }
        }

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
        5,  // Средний приоритет
        NULL,
        0   // Core 0 (рядом с Wi-Fi/MQTT, не мешает PID на Core 1)
    );
}

void button_handler_register_callback(button_event_callback_t callback)
{
    user_callback = callback;
}