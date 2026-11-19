#include "button_handler.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include <string.h>

static const char *TAG = "BTN";

// === Параметры алгоритма ===
#define DEBOUNCE_MS             30      // Время дебаунсинга
#define LONG_PRESS_MS           1000    // Порог длинного нажатия (1 сек)
#define DOUBLE_CLICK_WINDOW_MS  400     // Окно ожидания второго клика
#define SYNC_PRESS_WINDOW_MS    50      // Окно одновременного нажатия
#define POLL_PERIOD_MS          10      // Период опроса

// === Состояния конечного автомата кнопки ===
typedef enum {
    BTN_STATE_IDLE,                 // Ожидание нажатия
    BTN_STATE_PRESSED,              // Кнопка нажата (идет отсчет long press)
    BTN_STATE_WAIT_SECOND_CLICK,    // Ожидание второго клика (после первого)
    BTN_STATE_LONG_PRESS_ACTIVE     // Длинное нажатие активно
} btn_state_t;

// === Данные одной кнопки ===
typedef struct {
    gpio_num_t gpio;
    button_id_t id;
    
    // Дебаунсинг
    bool raw_state;             // Сырое состояние (true = нажата, active low инвертировано)
    bool stable_state;          // Стабильное состояние после дебаунса
    int64_t last_change_time;   // Время последнего изменения сырого состояния
    
    // Состояние FSM
    btn_state_t state;
    int64_t press_start_time;   // Время начала текущего нажатия
    int64_t release_time;       // Время последнего отпускания
    uint8_t click_count;        // Счетчик кликов в окне двойного клика
    bool long_press_fired;      // Флаг: событие long press уже отправлено
    
} button_data_t;

// === Глобальные данные ===
static button_data_t buttons[BTN_ID_COUNT] = {
    { .gpio = BTN_SPEED_33_GPIO,  .id = BTN_ID_SPEED_33 },
    { .gpio = BTN_SPEED_45_GPIO,  .id = BTN_ID_SPEED_45 },
    { .gpio = BTN_PLAY_STOP_GPIO, .id = BTN_ID_PLAY_STOP }
};

static TaskHandle_t button_task_handle = NULL;
static button_event_callback_t user_callback = NULL;

// === Вспомогательные функции ===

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

static const char* event_to_string(button_event_t event)
{
    switch (event) {
        case BTN_EVENT_CLICK:             return "CLICK";
        case BTN_EVENT_DOUBLE_CLICK:      return "DOUBLE_CLICK";
        case BTN_EVENT_LONG_PRESS_START:  return "LONG_PRESS_START";
        case BTN_EVENT_LONG_PRESS_END:    return "LONG_PRESS_END";
        case BTN_EVENT_SYNC_PRESS:        return "SYNC_PRESS";
        default:                          return "NONE";
    }
}

// === Чтение и дебаунсинг ===

static void read_and_debounce_buttons(void)
{
    int64_t now = esp_timer_get_time() / 1000; // в мс
    
    for (int i = 0; i < BTN_ID_COUNT; i++) {
        button_data_t* btn = &buttons[i];
        
        // Читаем GPIO (active low: 0 = нажата, 1 = отпущена)
        bool raw_pressed = (gpio_get_level(btn->gpio) == 0);
        
        // Если состояние изменилось, сбрасываем таймер дебаунса
        if (raw_pressed != btn->raw_state) {
            btn->raw_state = raw_pressed;
            btn->last_change_time = now;
        }
        // Если состояние стабильно дольше DEBOUNCE_MS, принимаем его
        else if (raw_pressed != btn->stable_state && 
                 (now - btn->last_change_time) >= DEBOUNCE_MS) {
            btn->stable_state = raw_pressed;
            
            if (raw_pressed) {
                // Кнопка только что нажата (после дебаунса)
                btn->press_start_time = now;
                btn->state = BTN_STATE_PRESSED;
                btn->long_press_fired = false;
            } else {
                // Кнопка только что отпущена (после дебаунса)
                btn->release_time = now;
            }
        }
    }
}

// === Проверка одновременного нажатия ===

static void check_sync_press(void)
{
    // Ищем пары кнопок, нажатые в пределах SYNC_PRESS_WINDOW_MS
    for (int i = 0; i < BTN_ID_COUNT; i++) {
        for (int j = i + 1; j < BTN_ID_COUNT; j++) {
            button_data_t* btn1 = &buttons[i];
            button_data_t* btn2 = &buttons[j];
            
            // Обе в состоянии PRESSED и время нажатия отличается не более чем на SYNC_PRESS_WINDOW_MS
            if (btn1->state == BTN_STATE_PRESSED && 
                btn2->state == BTN_STATE_PRESSED) {
                
                int64_t diff = btn1->press_start_time - btn2->press_start_time;
                if (diff < 0) diff = -diff;
                
                if (diff <= SYNC_PRESS_WINDOW_MS) {
                    ESP_LOGI(TAG, "Sync press: BTN_%d + BTN_%d", i, j);
                    send_event(btn1->id, BTN_EVENT_SYNC_PRESS, btn2->id);
                    
                    // Сбрасываем состояние, чтобы не срабатывало повторно
                    btn1->state = BTN_STATE_IDLE;
                    btn2->state = BTN_STATE_IDLE;
                }
            }
        }
    }
}

// === Обработка отпускания кнопки ===

static void handle_button_release(button_data_t* btn, int64_t now)
{
    int64_t press_duration = now - btn->press_start_time;
    
    if (btn->long_press_fired) {
        // Если было длинное нажатие, отправляем событие окончания
        send_event(btn->id, BTN_EVENT_LONG_PRESS_END, BTN_ID_COUNT);
        btn->state = BTN_STATE_IDLE;
    } 
    else if (press_duration < LONG_PRESS_MS) {
        // Это был короткий клик
        btn->click_count++;
        
        if (btn->click_count == 1) {
            // Первый клик - ждем возможного второго
            btn->state = BTN_STATE_WAIT_SECOND_CLICK;
        } else if (btn->click_count >= 2) {
            // Второй (или более) клик - это двойной клик
            send_event(btn->id, BTN_EVENT_DOUBLE_CLICK, BTN_ID_COUNT);
            btn->click_count = 0;
            btn->state = BTN_STATE_IDLE;
        }
    } else {
        // Короткое нажатие, но не long press - сбрасываем
        btn->state = BTN_STATE_IDLE;
    }
}

// === Обработка FSM каждой кнопки ===

static void process_buttons_fsm(void)
{
    int64_t now = esp_timer_get_time() / 1000;
    
    for (int i = 0; i < BTN_ID_COUNT; i++) {
        button_data_t* btn = &buttons[i];
        
        // === Отпускание кнопки ===
        if (!btn->stable_state && 
            (btn->state == BTN_STATE_PRESSED || btn->state == BTN_STATE_LONG_PRESS_ACTIVE)) {
            handle_button_release(btn, now);
            continue;
        }
        
        // === Кнопка нажата ===
        if (btn->stable_state) {
            int64_t press_duration = now - btn->press_start_time;
            
            if (btn->state == BTN_STATE_PRESSED) {
                // Проверяем, не стало ли нажатие длинным
                if (press_duration >= LONG_PRESS_MS && !btn->long_press_fired) {
                    send_event(btn->id, BTN_EVENT_LONG_PRESS_START, BTN_ID_COUNT);
                    btn->long_press_fired = true;
                    btn->state = BTN_STATE_LONG_PRESS_ACTIVE;
                }
            }
            else if (btn->state == BTN_STATE_WAIT_SECOND_CLICK) {
                // Пользователь снова нажал кнопку во время ожидания второго клика
                // Это обработается при следующем отпускании (click_count станет 2)
            }
        }
        
        // === Таймаут ожидания второго клика ===
        if (btn->state == BTN_STATE_WAIT_SECOND_CLICK) {
            int64_t since_release = now - btn->release_time;
            if (since_release >= DOUBLE_CLICK_WINDOW_MS) {
                // Второй клик не пришел - это был одиночный клик
                send_event(btn->id, BTN_EVENT_CLICK, BTN_ID_COUNT);
                btn->click_count = 0;
                btn->state = BTN_STATE_IDLE;
            }
        }
    }
}

// === Главная задача ===

static void button_task(void *pvParameters)
{
    ESP_LOGI(TAG, "Button handler task started");
    
    // Инициализация начальных состояний
    for (int i = 0; i < BTN_ID_COUNT; i++) {
        buttons[i].stable_state = false;
        buttons[i].raw_state = false;
        buttons[i].state = BTN_STATE_IDLE;
    }
    
    while (1) {
        read_and_debounce_buttons();
        check_sync_press();
        process_buttons_fsm();
        
        vTaskDelay(pdMS_TO_TICKS(POLL_PERIOD_MS));
    }
}

// === Публичный API ===

void button_handler_init(void)
{
    // Настраиваем GPIO как входы с внутренним pull-up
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
    
    ESP_LOGI(TAG, "Buttons initialized: GPIO %d, %d, %d (active low with pull-up)",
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
        &button_task_handle,
        0   // Core 1 (рядом с PID, чтобы не мешать Wi-Fi на Core 0)
    );
}

void button_handler_register_callback(button_event_callback_t callback)
{
    user_callback = callback;
}