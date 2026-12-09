#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "button_handler.h" // Для использования button_event_data_t

typedef enum {
    FSM_STATE_IDLE_33,
    FSM_STATE_IDLE_45,
    FSM_STATE_PLAY_33,
    FSM_STATE_PLAY_45,
    FSM_STATE_IDLE_8,
    FSM_STATE_PLAY_8,
    FSM_STATE_LUT_CALIBRATION,
    FSM_STATE_TELEMETRY,
    FSM_STATE_HTML_OPTIONS
} fsm_state_t;

extern fsm_state_t current_state;
extern fsm_state_t previous_state;

// Инициализация FSM и GPIO
void fsm_init(void);

// Обработчик событий от модуля кнопок
void fsm_handle_button_event(const button_event_data_t* event);

// Получение текущего состояния (для отладки или других модулей)
fsm_state_t fsm_get_state(void);

// Переход в новое состояние
void state_change_to(fsm_state_t new_state);
