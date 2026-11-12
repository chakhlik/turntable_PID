#pragma once

#include <stdint.h>
#include <stdbool.h>

// === Конфигурация пинов ===
#define BTN_SPEED_33_GPIO   7   // Кнопка выбора 33 RPM
#define BTN_SPEED_45_GPIO   8   // Кнопка выбора 45 RPM
#define BTN_PLAY_STOP_GPIO  9   // Кнопка Старт/Стоп

// === Идентификаторы кнопок ===
typedef enum {
    BTN_ID_SPEED_33 = 0,
    BTN_ID_SPEED_45,
    BTN_ID_PLAY_STOP,
    BTN_ID_COUNT
} button_id_t;

// === Типы событий кнопок ===
typedef enum {
    BTN_EVENT_NONE = 0,
    BTN_EVENT_CLICK,            // Одинарный клик
    BTN_EVENT_DOUBLE_CLICK,     // Двойной клик
    BTN_EVENT_LONG_PRESS_START, // Длинное нажатие началось (порог достигнут)
    BTN_EVENT_LONG_PRESS_END,   // Длинное нажатие отпущено
    BTN_EVENT_SYNC_PRESS        // Одновременное нажатие с другой кнопкой
} button_event_t;

// === Структура события ===
typedef struct {
    button_id_t button_id;
    button_event_t event;
    button_id_t sync_button_id;  // Для SYNC_PRESS: ID второй кнопки
} button_event_data_t;

// === Тип callback-функции ===
typedef void (*button_event_callback_t)(const button_event_data_t* event);

// === API ===
void button_handler_init(void);
void button_handler_start(void);

// Регистрация обработчика событий
void button_handler_register_callback(button_event_callback_t callback);