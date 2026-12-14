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
    int64_t press_time;           // Время последнего стабильного фронта нажатия (реальный фронт, не дебаунс-итерация)
    bool waiting_for_second;      // Флаг: ждём второй клик или синхро
    bool click_sent;              // Флаг: CLICK уже отправлен (фронт обработан)
    bool pressed_sent;            // Флаг: фронт нажатия уже обработан (защита от повторного CLICK на уровне)
} speed_btn_state_t;

static speed_btn_state_t state_33 = {0};
static speed_btn_state_t state_45 = {0};

// Флаг поглощения SYNC: ставится, когда 33+45 распознаны парой, чтобы вторая кнопка не слала свой CLICK
static bool sync_consumed_33 = false;
static bool sync_consumed_45 = false;

// Время нажатия для логики длинного нажатия Play/Stop
static int64_t press_time_play = 0;
static bool long_press_play_fired = false;
static bool play_released_handled = true;   // true = "отпускание уже обработано", сбрасывается на фронте нажатия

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
    // --- 0. Антидребезг: любое изменение raw сбрасывает таймер и запоминает уровень ---
    if (raw_pressed != *last_raw) {
        *last_change = now;
        *last_raw = raw_pressed;
        // Сброс фронта: уровень изменился, стабильное нажатие ещё не подтверждено
        state->pressed_sent = false;
        return;
    }

    if ((now - *last_change) < DEBOUNCE_MS) {
        return;
    }

    // --- 1. Фронт нажатия (стабильный low после дебаунса), ровно один раз ---
    if (raw_pressed && !state->pressed_sent) {
        state->pressed_sent = true;              // строго один раз на стабильное нажатие
        state->press_time = now;                 // РЕАЛЬНЫЙ фронт, не итерация после дебаунса

        // 1a. SYNC: другая кнопка СЕЙЧАС стабильно нажата (её фронт тоже обработан) и окно 50 мс от её фронта
        if (other_state->pressed_sent &&
            (now - other_state->press_time) < SYNC_WINDOW_MS &&
            !other_state->waiting_for_second) {  // другая ещё не ушла в CLICK (не ждёт второй)
            // Поглощаем обе кнопки: ни одна не шлёт CLICK
            sync_consumed_33 = (btn_id == BTN_ID_SPEED_33) || (other_btn_id == BTN_ID_SPEED_33);
            sync_consumed_45 = (btn_id == BTN_ID_SPEED_45) || (other_btn_id == BTN_ID_SPEED_45);
            send_event(btn_id, BTN_EVENT_SYNC_PRESS, other_btn_id);
            // Сброс обеих кнопок — состояние чистое, CLICK не уйдёт
            state->waiting_for_second = false;
            state->click_sent = false;
            other_state->waiting_for_second = false;
            other_state->click_sent = false;
            return;
        }

        // 1b. DOUBLE_CLICK: второе нажатие в окне 400 мс от первого (первое уже отправило CLICK)
        if (state->waiting_for_second && state->click_sent &&
            (now - state->press_time) < DOUBLE_CLICK_WINDOW_MS) {
            state->waiting_for_second = false;
            state->click_sent = false;
            send_event(btn_id, BTN_EVENT_DOUBLE_CLICK, BTN_ID_COUNT);
            return;                              // DOUBLE_CLICK — конечное событие, CLICK уже был
        }

        // 1c. Первое нажатие → CLICK сразу (фронт, не уровень)
        send_event(btn_id, BTN_EVENT_CLICK, BTN_ID_COUNT);
        state->click_sent = true;
        state->waiting_for_second = true;        // окно 400 мс открыто для второго клика
        return;
    }

    // --- 2. Фронт отпускания (стабильный high после дебаунса) — только сброс флагов, событий нет ---
    if (!raw_pressed && state->pressed_sent) {
        state->pressed_sent = false;
        state->waiting_for_second = false;
        state->click_sent = false;
        sync_consumed_33 = false;                // SYNC-поглощение живёт только в пределах одного нажатия
        sync_consumed_45 = false;
        return;
    }

    // --- 3. Истечение окна ожидания второго клика (кнопка всё ещё нажата) ---
    if (state->waiting_for_second && state->click_sent &&
        (now - state->press_time) >= DOUBLE_CLICK_WINDOW_MS) {
        // CLICK уже отправлен на фронте (1c); окно прошло — второй клик больше не ждём
        state->waiting_for_second = false;
        state->click_sent = false;
        return;
    }

    // --- 4. Стабильное нажатие (удержание) — ничего не делаем, событий нет ---
    // Повторные итерации НЕ перезаписывают press_time и НЕ шлют CLICK (защита pressed_sent).
}

// === Обработка кнопки Play/Stop (классическая логика) ===
static void process_play_button(bool raw_play, int64_t now)
{
    // --- 0. Антидребезг: любое изменение raw сбрасывает таймер и запоминает уровень ---
    if (raw_play != last_raw_play) {
        last_change_play = now;
        last_raw_play = raw_play;
        return;
    }

    if ((now - last_change_play) < DEBOUNCE_MS) {
        return;
    }

    // --- 1. Фронт нажатия (стабильный low после дебаунса) ---
    if (raw_play && last_raw_play == false) {          // переход high->low ОДИН раз
        press_time_play = now;                         // время РЕАЛЬНОГО фронта, не дебаунс-итерации
        long_press_play_fired = false;
        play_released_handled = false;                 // ждём отпускание
        return;                                        // не выполняем логику удержания в эту же итерацию
    }

    // --- 2. Удержание: LONG_PRESS_START ровно один раз, на пороге 1000 мс от фронта ---
    if (raw_play && !long_press_play_fired && !play_released_handled) {
        if (now - press_time_play >= LONG_PRESS_MS) {
            send_event(BTN_ID_PLAY_STOP, BTN_EVENT_LONG_PRESS_START, BTN_ID_COUNT);
            long_press_play_fired = true;              // больше не зайдём сюда до следующего нажатия
        }
        return;                                        // пока держим — CLICK не шлём
    }

    // --- 3. Фронт отпускания (стабильный high после дебаунса), ровно один раз ---
    if (!raw_play && last_raw_play == true && !play_released_handled) {
        play_released_handled = true;                  // строго один раз
        if (!long_press_play_fired && (now - press_time_play) < LONG_PRESS_MS) {
            send_event(BTN_ID_PLAY_STOP, BTN_EVENT_CLICK, BTN_ID_COUNT);
        }
        // если long_press_play_fired == true — CLICK не шлём (уже был LONG_PRESS_START)
        return;
    }

    // --- 4. Стабильное состояние (держим/держим-отпущено) — ничего не делаем ---
    // повторные итерации НЕ отправляют события: CLICK только по фронту отпускания,
    // LONG_PRESS_START только по достижению порога, один раз.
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