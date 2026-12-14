#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

typedef enum {
    PID_MODE_OFF,
    PID_MODE_ON,               // Обычный PID без LUT
    PID_MODE_LUT_CALIBRATION,  // Режим сбора данных для LUT
    PID_MODE_LUT_ACTIVE,       // Режим работы PID с компенсацией по LUT
    PID_MODE_OFF_LUT_ACTIVE,   // Режим работы без стабилизации с компенсацией по LUT
    AFC_OFF,                   // AFC отключен
    AFC_ON,                    // AFC активирован
    MECH_OFF,                  // исключить механическую ошибку из LUT
    MECH_ON                    // добавить механическую ошибку в LUT
} pid_mode_t;

typedef enum {
    TLM_TYPE_RAW,
    TLM_TYPE_LUT_CLEARED,
    TLM_TYPE_AVERAGED,
    TLM_TYPE_FILTERED,
    TLM_TYPE_INTEGRAL_TERM
} tlm_type_t;

extern tlm_type_t current_tlm;
extern pid_mode_t current_mode;
extern volatile bool nvs_save_pending; 

void pid_init(void);
void pid_task(void *pvParameters);
void pid_start(void);
void pid_stop(void);
void lut_start(void);
void lut_stop(void);
bool pid_is_running(void);

void pid_set_mode(pid_mode_t mode);
void pid_set_target_speed(uint8_t speed);

void pid_set_ki(float ki);
void pid_set_kp(float kp);
void pid_set_kd(float kd);
void pid_set_ar(float ar);
void pid_set_ag(float ag);
void manual_set_dac(uint16_t dac_manual);
void lut_set_zero(uint32_t zero);
void pid_set_alpha(float set_alpha);
float pid_get_ki(void);

// === Новые функции для LUT ===
void lut_clear_ram(void);
void lut_load_from_nvs(void);
void lut_calculate_and_save(void);
void lut_nvs_save(void);

// Структура данных для телеметрии (после усреднения)
typedef struct {
    uint32_t packet_num;
    uint32_t period;        // в тиках
    uint16_t pulse_index;
    uint8_t  is_zero_mark;
    uint16_t dac_value;     // НОВОЕ: текущее рассчитанное значение DAC
    uint16_t adc_value;     // НОВОЕ: синхронное измерение напряжения
    int32_t  lut_value;
    int32_t  mech_value;
    uint8_t  status;
} telemetry_data_t;

// Очередь для передачи данных в задачу UDP
extern QueueHandle_t xTelemetryQueue;