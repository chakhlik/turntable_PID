#pragma once

#include <stdint.h>
#include "driver/adc.h"

// =========================================================
// APPLICATION CONFIGURATION AND CONSTANTS
// =========================================================

// --- GPIO Pin Assignments (ESP32-S3) ---
#define CAPTURE_GPIO_NUM    5   // Датчик скорости вращения (GPTimer Capture)
#define GPIO_S33            13  // Выход выбора скорости 33 RPM
#define GPIO_S45            11  // Выход выбора скорости 45 RPM
#define GPIO_PLAY           10  // Разрешение вращения двигателя
#define BTN_SPEED_33_GPIO   7   // Кнопка выбора 33 RPM
#define BTN_SPEED_45_GPIO   8   // Кнопка выбора 45 RPM
#define BTN_PLAY_STOP_GPIO  9   // Кнопка Старт/Стоп (Active Low)
#define LED_GPIO            2   // Сигнальный светодиод статуса
#define STROBE_GPIO         6   // Светодиод стробоскопа (аппаратный ШИМ)
#define ADC_SYNC_CHANNEL    ADC1_CHANNEL_3 // GPIO 4 на ESP32-S3

// --- PID & Timing Constants (Ticks mode, 1 tick = 25 ns при 40 МГц) ---
#define TICKS_PER_US            80
#define TARGET_PERIOD_33_TICKS  500000                  // (6250 * TICKS_PER_US) 
#define TARGET_PERIOD_45_TICKS  370370                  // (4630 * TICKS_PER_US) 
#define TARGET_PERIOD_8_TICKS   2000000                  // 25000 мкс * 80 тиков/мкс
#define ZERO_MARK_THRESHOLD_TICKS_33 800000                // (10000 * TICKS_PER_US) Порог для определения нулевой метки в тиках (10000 мкс * 40 тиков/мкс = 400 000 тиков)
#define ZERO_MARK_THRESHOLD_TICKS_45 680000
#define ZERO_MARK_THRESHOLD_TICKS_8  3400000
#define TICS_TO_DAC_SCALE       18                       // масштаб соответствия: 36000 тиков соответствуют 2000 ступеней DAC

#define LUT_SIZE                287
#define MIN_CALIB_REVS          16
#define LUT_FILTER_WINDOW       16
#define LUT_ZERO_CORRECTION     450

#define INTEGRAL_LIMIT_TICKS    18000 // максимально отрабатываемое DAC значение ошибки в тиках
#define DAC_MIN                 2
#define DAC_MAX                 4094

// --- Default PID Coefficients ---
#define DEFAULT_KP              4.5f
#define DEFAULT_KI              0.026f    
#define DEFAULT_KD              0.0f
#define DEFAULT_FILTER_ALPHA    0.25f

// --- AFC (Adaptive Feedforward Compensation) Parameters ---
#define DEFAULT_AFC_LEARNING_RATE   0.002f  // Скорость адаптации (0.0005 ... 0.005)
#define DEFAULT_TICKS_TO_DAC_GAIN   0.075f   // Коэффициент перевода тиков ошибки в единицы DAC
#define AFC_MAX_COMP_TICKS          10000.0f // Ограничение компенсации (в тиках)
#define AFC_PHASE_RAD               (-0.47f)   // −27° = фаза G·S на 1/rev с учётом фильтра

// --- Network Constants ---
#define WIFI_MAX_RETRY          10
#define WIFI_SSID_AP            "TurntablePID"
#define WIFI_PASS_AP            "12345678"
#define MAX_STA_CONN            2

// === Button press parameters ===
#define DEBOUNCE_MS             30      // Время дебаунсинга
#define LONG_PRESS_MS           800    // Порог длинного нажатия (1 сек)
#define DOUBLE_CLICK_WINDOW_MS  400     // Окно ожидания второго клика
#define SYNC_WINDOW_MS          1000      // Окно одновременного нажатия
#define POLL_PERIOD_MS          10      // Период опроса

// === I2C DAC parameters ===
#define I2C_MASTER_NUM      I2C_NUM_0
#define I2C_MASTER_SDA_IO   44 //  // ESP32-S3-Zero Rx
#define I2C_MASTER_SCL_IO   43 //  // ESP32-S3-Zero Tx
#define I2C_MASTER_FREQ_HZ  400000  // 400 kHz (Fast Mode)
// Адрес MCP4725 (0x60 если пин A0 подключен к GND)
#define MCP4725_ADDR        0x60   //  стандартный 0x60
#define DEFAULT_DAC_VALUE   2048