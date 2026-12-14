#include "app_config.h"
#include "pid_controller.h"
#include "dac_control.h"
#include "mcpwm_capture.h"
#include "led_indicator.h"
#include "fsm.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "driver/adc.h"
#include <string.h>
#include <math.h>

static const char *TAG = "PID";

pid_mode_t current_mode = PID_MODE_OFF;
tlm_type_t current_tlm = TLM_TYPE_AVERAGED;
static uint32_t target_period_ticks = TARGET_PERIOD_33_TICKS;
static bool pid_running = false;
static bool lut_running = false;
static bool lut_w_mech = false;
static bool afc_enabled = false;
static float previous_filtered_period_ticks = 0.0f;
static float Kd = DEFAULT_KD; 
static float Kp = DEFAULT_KP;
static float Ki = DEFAULT_KI;  //   *1000
static float filter_alpha = DEFAULT_FILTER_ALPHA;

// === Параметры AFC (работаем строго в тиках!) ===
static float afc_learning_rate = DEFAULT_AFC_LEARNING_RATE;  // Скорость адаптации (подбирать экспериментально: 0.0005 ... 0.005)
static float ticks_to_dac_gain = DEFAULT_TICKS_TO_DAC_GAIN;   // Коэффициент перевода тиков ошибки в единицы DAC (подбирать!)
static float filtered_period_ticks = (float)TARGET_PERIOD_33_TICKS;

static float phase_rad = 0.0f;
static float omega_rad_per_tick = 0.0f;
static float comp_I = 0.0f;
static float comp_Q = 0.0f;

static float integral_term = 0;
static uint16_t dac_value = DEFAULT_DAC_VALUE;

extern QueueHandle_t xPulseQueue;
QueueHandle_t xTelemetryQueue = NULL;

// === Переменные для LUT (в тиках) ===
static int32_t lut_correction[LUT_SIZE] = {0};           // Поправки в тиках
static int32_t e_mech[LUT_SIZE] = {0};                // механическая составляющая ошибки для поправок
static int64_t lut_sum[LUT_SIZE] = {0};                  // Основной накопитель
static int64_t temp_lut_sum[LUT_SIZE] = {0};             // Временный буфер
static uint16_t lut_rev_count = 0;

static uint16_t current_pulse_index = 0;
static uint16_t pulses_since_zero = 0;
static uint16_t current_adc = 0;

volatile bool nvs_save_pending = false;           // флаг готовности записи в NVRAM
static int32_t lut_zero_shift = LUT_ZERO_CORRECTION;

typedef struct  {
    bool pid_running        :1;
    bool lut_running        :1;
    bool lut_w_mech         :1;
    bool afc_enabled        :1;
    bool calibration        :1;
    tlm_type_t current_tlm  :3;
} tlm_status_t;

static union {
    uint8_t packed_status;
    tlm_status_t pid_status;
} tlm_send_status;

void pid_init(void)
{
    ESP_LOGI(TAG, "PID controller initialized (ticks mode)");
    ESP_LOGI(TAG, "Target period: %lu ticks (%lu us)", 
             TARGET_PERIOD_33_TICKS, TARGET_PERIOD_33_TICKS / TICKS_PER_US);
    dac_set_value(2048);
    //nvs_flash_init();
    
    xPulseQueue = xQueueCreate(32, sizeof(pulse_data_t));
    xTelemetryQueue = xQueueCreate(64, sizeof(telemetry_data_t));

    // === Инициализация ADC1 для синхронного измерения ===
    // Настройка ADC1, канал 3 (это GPIO 4 на ESP32-S3)
    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(ADC_SYNC_CHANNEL, ADC_ATTEN_DB_11); // Диапазон 0 ~ 3.3В
    ESP_LOGI(TAG, "ADC1 initialized on GPIO 34");
}

void pid_start(void)
{
    pid_running = true;
    integral_term = 0;
    dac_value = 2048;
    ESP_LOGI(TAG, "PID started");
}

void pid_stop(void)
{
    pid_running = false;
    dac_set_value(2048);
    ESP_LOGI(TAG, "PID stopped");
}

void lut_start(void)
{
    lut_running = true;
    ESP_LOGI(TAG, "LUT started");
}

void lut_stop(void)
{
    lut_running = false;
    ESP_LOGI(TAG, "LUT stopped");
}

bool pid_is_running(void)
{
    return pid_running;
}

void pid_set_mode(pid_mode_t mode)
{
    //current_mode = mode;
    const char* mode_str[] = {"OFF", "ON", "LUT_CALIBRATION", "LUT_ACTIVE", "IDLE_LUT", "AFC_OFF", "AFC_ON", "MECH_OFF", "MECH_ON"};
    ESP_LOGI(TAG, "PID mode set to: %s", mode_str[mode]);
    
    if (mode == PID_MODE_OFF) {
        current_mode = mode;
        pid_stop();
        lut_stop();
    } else if (mode == PID_MODE_ON) {
        current_mode = mode;
        pid_start();
        lut_stop();
    } else if (mode == PID_MODE_LUT_ACTIVE) {
        current_mode = mode;
        pid_start();
        lut_start();
    } else if (mode == PID_MODE_OFF_LUT_ACTIVE) {
        current_mode = mode;
        pid_stop();
        lut_start();
    } else if (mode == PID_MODE_LUT_CALIBRATION) {
        current_mode = mode;
        pid_start();
        lut_stop();
        lut_clear_ram();
    } else if (mode == AFC_OFF) {
        afc_enabled = false;
    } else if (mode == AFC_ON) {
        comp_I = 0;
        comp_Q = 0;
        afc_enabled = true;
    } else if (mode == MECH_OFF) {
        lut_w_mech = false;
    } else if (mode == MECH_ON) {
        lut_w_mech = true;
    }
    
}

void pid_set_target_speed(uint8_t speed)
{
    if (speed == 33) {
        target_period_ticks = TARGET_PERIOD_33_TICKS;
        zero_mark_threshhold = ZERO_MARK_THRESHOLD_TICKS_33;
    } else if (speed == 45) {
        target_period_ticks = TARGET_PERIOD_45_TICKS;
        zero_mark_threshhold = ZERO_MARK_THRESHOLD_TICKS_45;
    } else if (speed == 8) {
        target_period_ticks = TARGET_PERIOD_8_TICKS;
        zero_mark_threshhold = ZERO_MARK_THRESHOLD_TICKS_8;
    }

    filtered_period_ticks = target_period_ticks; 
    integral_term = 0; 
    previous_filtered_period_ticks = 0;

    ESP_LOGI(TAG, "Target speed: %d RPM (period: %lu ticks = %lu us)", 
             speed, target_period_ticks, target_period_ticks / TICKS_PER_US);
}

void pid_set_ki(float ki)
{
    Ki = ki;
    ESP_LOGI(TAG, "Ki changed to: %.6f", ki);
}

void pid_set_kp(float kp)
{
    Kp = kp;
    ESP_LOGI(TAG, "Ki changed to: %.6f", kp);
}

void pid_set_kd(float kd)
{
    Kd = kd;
    ESP_LOGI(TAG, "Ki changed to: %.6f", kd);
}

void pid_set_alpha(float alpha)
{
    filter_alpha = alpha;
    ESP_LOGI(TAG, "Ki changed to: %.6f", alpha);
}

void pid_set_ar(float ar)
{
    afc_learning_rate = ar;
    ESP_LOGI(TAG, "AFC learning rate changed to: %.6f", ar);
}

void pid_set_ag(float ag)
{
    ticks_to_dac_gain = ag;
    ESP_LOGI(TAG, "Ticks to DAC gain changed to: %.6f", ag);
}

void manual_set_dac(uint16_t dac_manual)
{
    dac_value = dac_manual;
}

void lut_set_zero(uint32_t zero)
{
    lut_zero_shift = zero;
}

float pid_get_ki(void)
{
    return Ki;
}

// === Функции управления LUT ===

void lut_clear_ram(void)
{
    memset(lut_sum, 0, sizeof(lut_sum));
    memset(temp_lut_sum, 0, sizeof(temp_lut_sum));
    memset(lut_correction, 0, sizeof(lut_correction));
    memset(e_mech, 0, sizeof(e_mech));
    lut_rev_count = 0;
    current_pulse_index = 0;
    pulses_since_zero = 0;
    ESP_LOGI(TAG, "LUT RAM cleared");
}

void lut_load_from_nvs(void)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open("ttable_lut", NVS_READONLY, &nvs);
    if (err == ESP_OK) {
        // Загрузка lut_correction
        size_t required_size = sizeof(lut_correction);
        err = nvs_get_blob(nvs, "lut_corr", lut_correction, &required_size);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "LUT loaded from NVS (%d bytes)", required_size);
        } else {
            ESP_LOGW(TAG, "No LUT data in NVS");
            memset(lut_correction, 0, sizeof(lut_correction));
        }

        // Загрузка e_mech
        required_size = sizeof(e_mech);
        err = nvs_get_blob(nvs, "e_mech", e_mech, &required_size);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "e_mech loaded from NVS (%d bytes)", required_size);
        } else {
            ESP_LOGW(TAG, "No e_mech data in NVS");
            memset(e_mech, 0, sizeof(e_mech));
        }

        nvs_close(nvs);
    }
}

// Функция низкочастотной фильтрации в пространственной области
// Использует скользящее среднее с циклическим буфером
static void spatial_lowpass_filter(int32_t* input, int32_t* output, int size, int window_size)
{
    int half_window = window_size / 2;
    
    for (int i = 0; i < size; i++) {
        int32_t sum = 0;
        int count = 0;
        
        // Циклическое окно вокруг точки i
        for (int j = -half_window; j <= half_window; j++) {
            int idx = (i + j + size) % size;  // Циклический индекс
            sum += (int32_t)input[idx];
            count++;
        }
        
        output[i] = sum / count;
    }
}

void lut_calculate_and_save(void)
{
    if (lut_rev_count < MIN_CALIB_REVS) {
        ESP_LOGW(TAG, "Not enough revolutions: %d (min %d)", lut_rev_count, MIN_CALIB_REVS);
        return;
    }

    ESP_LOGI(TAG, "Calculating LUT from %d revolutions...", lut_rev_count);
    
    // 1. Вычисляем среднюю ошибку для каждого индекса
    int32_t e_avg[LUT_SIZE];
    for (int i = 0; i < LUT_SIZE; i++) {
        int32_t avg_period_ticks = lut_sum[i] / lut_rev_count;
        
        // Для нулевого индекса вычитаем 2×target (т.к. нулевая метка = 2 импульса)
        e_avg[i] = (i == 0)
            ? (int32_t)(avg_period_ticks - 2 * target_period_ticks + lut_zero_shift)
            : (int32_t)(avg_period_ticks - target_period_ticks);
    }

    // 2. Вычисляем поправку: только ошибка датчика
    //    LUT[i] = полная ошибка - механическая ошибка
    int64_t sum_sensor_error = 0;
    for (int i = 0; i < LUT_SIZE; i++) {
        lut_correction[i] = (int32_t)e_avg[i];
        if (i > 0) sum_sensor_error += e_avg[i];
    }

    // 3. центрируем значения LUT
    int64_t avg_sensor_error = sum_sensor_error / (LUT_SIZE - 1);
    for (int i = 0; i < LUT_SIZE; i++) {
        
        lut_correction[i] -= (int32_t)avg_sensor_error;
        e_avg[i] -= (int32_t)avg_sensor_error;
    }

    // 4. Применяем пространственный ФНЧ к ошибке (временно исключено)
    //    Получаем механическую составляющую ошибки
    //int32_t e_mech[LUT_SIZE];
    memset(e_mech, 0, sizeof(e_mech));
    spatial_lowpass_filter(e_avg, e_mech, LUT_SIZE, LUT_FILTER_WINDOW);

    // Сохраняем e_mech (с преобразованием int32 -> int16)
    //for (int i = 0; i < LUT_SIZE; i++) {
    //    if (e_mech[i] > 32767) e_mech_16[i] = 32767;
    //    else if (e_mech[i] < -32768) e_mech_16[i] = -32768;
    //    else e_mech_16[i] = (int16_t)e_mech[i];
    //}



    memset(lut_sum, 0, sizeof(lut_sum));
    lut_rev_count = 0;
    // Ставим флаг для фоновой записи в NVS
    nvs_save_pending = true;

}

// Запись во Flash (вызывать из button_handler или отдельной задачи на Core 0!)
void lut_nvs_save(void)
{
    if (!nvs_save_pending) return;
    nvs_save_pending = false;

    // Копируем буферы на стек, чтобы PID мог спокойно их читать во время записи во Flash
    static int32_t corr_copy[LUT_SIZE];
    static int32_t mech_copy[LUT_SIZE];
    memcpy(corr_copy, lut_correction, sizeof(corr_copy));
    memcpy(mech_copy, e_mech, sizeof(mech_copy));

    nvs_handle_t nvs;
    esp_err_t err = nvs_open("ttable_lut", NVS_READWRITE, &nvs);
    if (err == ESP_OK) {
        nvs_set_blob(nvs, "lut_corr", corr_copy, sizeof(corr_copy));
        nvs_set_blob(nvs, "e_mech", mech_copy, sizeof(mech_copy));
        err = nvs_commit(nvs);
        nvs_close(nvs);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "LUT tables saved to NVS successfully");
        } else {
            ESP_LOGE(TAG, "NVS commit failed: %s", esp_err_to_name(err));
        }
    }
}

void pid_task(void *pvParameters)
{
    mcpwm_capture_init(CAPTURE_GPIO_NUM);
    pulse_data_t pulse_data;
    uint32_t period_sum_ticks = 0;  // Сумма в тиках
    uint8_t pulse_count = 0;
    filtered_period_ticks = (float)TARGET_PERIOD_33_TICKS;
   
    
    static uint32_t packet_num = 0;
    static uint32_t log_counter = 0;
    
    ESP_LOGI(TAG, "PID task started (ticks mode)");
    
    while (1) {
        if (xQueueReceive(xPulseQueue, &pulse_data, pdMS_TO_TICKS(100)) == pdTRUE) {
            
            // =========================================================
            // 1. Обработка нулевой метки - ПРОВЕРКА ЗАВЕРШЕННОГО ОБОРОТА
            // =========================================================
            if (pulse_data.is_zero_mark) {

                // индикатор работы PID
                if (current_mode == PID_MODE_ON) {
                    led_blink_once();
                } else if (current_mode == PID_MODE_LUT_ACTIVE) {
                    led_blink_twice();
                }

                bool last_revolution_valid = (pulses_since_zero == 286);
                
                if (!last_revolution_valid) {
                    ESP_LOGW(TAG, "Invalid revolution detected! Pulses: %d (expected 286). Discarded.", pulses_since_zero);
                } else {
                    // Оборот валиден - копируем временный буфер в основной накопитель
                    if (current_mode == PID_MODE_LUT_CALIBRATION) {
                        
                        for (int i = 0; i < LUT_SIZE; i++) {
                            lut_sum[i] += temp_lut_sum[i];
                        }
                        lut_rev_count++;
                        
                        if (lut_rev_count == MIN_CALIB_REVS) {
                            ESP_LOGI(TAG, "LUT: %d valid revolutions", lut_rev_count);
                            
                            state_change_to(previous_state);
                            lut_calculate_and_save();
                            led_set_blink(100, 50, 3);
                            
                        }
                    }
                }
                
                // Сбрасываем счетчики для нового оборота
                pulses_since_zero = 0;
                current_pulse_index = 0;
                memset(temp_lut_sum, 0, sizeof(temp_lut_sum));
                
            } else {
                current_pulse_index = (current_pulse_index + 1) % LUT_SIZE;
                pulses_since_zero++;
            }

            // =========================================================
            // 2. Накопление данных во ВРЕМЕННЫЙ буфер (всегда, без проверки флага)
            // =========================================================
            if (current_mode == PID_MODE_LUT_CALIBRATION) {
                temp_lut_sum[current_pulse_index] = pulse_data.period_ticks;
            }

            // =========================================================
            // 3. ПРИМЕНЕНИЕ LUT ДО УСРЕДНЕНИЯ
            // =========================================================
            int32_t corrected_period_ticks = pulse_data.period_ticks;
            if (lut_running) {
                corrected_period_ticks -= lut_correction[current_pulse_index];
                if (lut_w_mech) {
                    corrected_period_ticks += e_mech[current_pulse_index];
                }
            }

            // =========================================================
            // 4. Усреднение по 2 импульса и расчет ПИД
            // =========================================================
            period_sum_ticks += corrected_period_ticks;
            
            if (pulse_data.is_zero_mark) {
                pulse_count = 2;
            } else {
                pulse_count += 1;
            }
            
            if (pulse_count == 2) {
                uint32_t avg_period_ticks = period_sum_ticks / 2;
                period_sum_ticks = 0;
                pulse_count = 0;
                
                // Экспоненциальное сглаживание (в тиках, float)
                filtered_period_ticks = filter_alpha * avg_period_ticks + 
                                       (1.0f - filter_alpha) * filtered_period_ticks;
                
                
                
                // Расчет ПИД
                if (pid_running && current_mode != PID_MODE_OFF && current_mode != PID_MODE_LUT_CALIBRATION) {
                    int32_t error_ticks = (int32_t)target_period_ticks - (int32_t)filtered_period_ticks;
                    
                    // 1. Интегральная составляющая
                    integral_term += (float)(error_ticks * Ki);  
                    
                    if (integral_term > INTEGRAL_LIMIT_TICKS) integral_term = INTEGRAL_LIMIT_TICKS;
                    else if (integral_term < -INTEGRAL_LIMIT_TICKS) integral_term = -INTEGRAL_LIMIT_TICKS;
                    
                    // 2. Дифференциальная составляющая (по измерению)
                    // Если период растет (двигатель замедляется), derivative_ticks > 0
                    float current_period_f = (float)filtered_period_ticks;
                    float derivative_ticks = current_period_f - previous_filtered_period_ticks;
                    previous_filtered_period_ticks = current_period_f;
                    
                    // 3. Итоговый расчет выхода
                    // Обратите внимание на знаки:
                    // - Kp * error: если ошибка > 0 (медленно), уменьшаем DAC (ускоряем)
                    // + Integral: накапливает поправку
                    // - Kd * derivative: если двигатель замедляется (derivative > 0), уменьшаем DAC, чтобы предотвратить это
                    int32_t pid_output = DEFAULT_DAC_VALUE 
                                       - ((int32_t)(Kp * error_ticks) + (int32_t)(integral_term) + (int32_t)(Kd * derivative_ticks)) / TICS_TO_DAC_SCALE;
                    
                                       
                    // =========================================================
                    // АДАПТИВНАЯ СИНХРОННАЯ КОМПЕНСАЦИЯ (AFC) - СТРОГО В ТИКАХ
                    // =========================================================
                    int32_t final_dac_output = pid_output;

                    if (afc_enabled) {
                        // 1. Обновление фазы (Software PLL)
                        // Номинальная угловая частота в радианах на 1 тик
                        //omega_rad_per_tick = (2.0f * M_PI) / (float)target_period_ticks;
                        
                        // Инкремент фазы на реальный измеренный период (в тиках)
                        //phase_rad += omega_rad_per_tick * (float)pulse_data.period_ticks;
                        
                        // Жесткая привязка к нулевой метке для предотвращения накопления ошибки
                        //if (pulse_data.is_zero_mark) {
                        //    phase_rad = 0.0f;
                        //}

                        phase_rad = (float)pulses_since_zero * (2.0f * M_PI / 288.0f);  // жесткая привязка фазв к номеру импульса.

                        if (phase_rad > 2.0f * M_PI) {
                            phase_rad -= 2.0f * M_PI;
                        }

                        // 2. Вычисление тригонометрических функций
                        float sin_val = sinf(phase_rad + AFC_PHASE_RAD);
                        float cos_val = cosf(phase_rad + AFC_PHASE_RAD);

                        // 3. Градиентный спуск (адаптация весов)
                        // Используем error_ticks напрямую, без перевода в мкс!
                        comp_I -= afc_learning_rate * (float)error_ticks * sin_val;
                        comp_Q -= afc_learning_rate * (float)error_ticks * cos_val;

                        // Ограничение (Anti-windup для компенсатора)
                        if (comp_I > AFC_MAX_COMP_TICKS) comp_I = AFC_MAX_COMP_TICKS;
                        else if (comp_I < -AFC_MAX_COMP_TICKS) comp_I = -AFC_MAX_COMP_TICKS;
                        
                        if (comp_Q > AFC_MAX_COMP_TICKS) comp_Q = AFC_MAX_COMP_TICKS;
                        else if (comp_Q < -AFC_MAX_COMP_TICKS) comp_Q = -AFC_MAX_COMP_TICKS;

                        // 4. Формирование компенсирующего сигнала (в тиках)
                        float u_comp_ticks = comp_I * sin_val + comp_Q * cos_val;

                        // 5. Перевод в единицы DAC и добавление к выходу ПИД
                        int32_t dac_comp = (int32_t)(u_comp_ticks * ticks_to_dac_gain);
                        final_dac_output = pid_output + dac_comp;
                        
                        // Опционально: логирование для отладки настройки AFC
                        // if (log_counter % 100 == 0) {
                        //     ESP_LOGI(TAG, "AFC: err=%ld ticks, comp=%.1f ticks, dac_comp=%ld", 
                        //              error_ticks, u_comp_ticks, (long)dac_comp);
                        // }
                    }
                    
                    
                    
                    // Ограничение итогового выхода
                    if (final_dac_output < DAC_MIN) final_dac_output = DAC_MIN;
                    else if (final_dac_output > DAC_MAX) final_dac_output = DAC_MAX;
                  
                    
                    dac_value = (uint16_t)final_dac_output;

                    
                    // Логирование каждые 100 итераций (перевод в мкс для читаемости)
                    //if (log_counter++ % 100 == 0) {
                    //    ESP_LOGI(TAG, "Idx: %3d, Raw: %lu ticks (%.0f us), Corr: %ld ticks, Avg: %lu ticks, Err: %ld ticks, DAC: %u",
                    //             current_pulse_index, 
                    //             pulse_data.period_ticks,
                    //             pulse_data.period_ticks / 40.0f,
                    //             (long)lut_correction[current_pulse_index], 
                    //             avg_period_ticks, 
                    //             error_ticks, 
                    //             dac_value);
                    //}
                }

                // Считываем ADC ПЕРЕД записью в DAC, чтобы не вносить задержку I2C в цикл
                current_adc = adc1_get_raw(ADC_SYNC_CHANNEL);

                dac_set_value(dac_value);
                
                // Телеметрия (отправляем тики, plotter переведет в мкс)
                telemetry_data_t t_data;
                t_data.packet_num = packet_num++;
                t_data.pulse_index = current_pulse_index;
                t_data.is_zero_mark = pulse_data.is_zero_mark ? 1 : 0;
                t_data.dac_value = dac_value;      // То, что мы СЕЙЧАС решили подать
                t_data.adc_value = current_adc;    // То, что мы видим на входе прямо сейчас
                t_data.lut_value = lut_correction[current_pulse_index];
                t_data.mech_value = e_mech[current_pulse_index]; 
                tlm_send_status.pid_status.pid_running = pid_running;
                tlm_send_status.pid_status.lut_running = lut_running;
                tlm_send_status.pid_status.lut_w_mech = lut_w_mech;
                tlm_send_status.pid_status.afc_enabled = afc_enabled;
                tlm_send_status.pid_status.calibration = (current_mode == PID_MODE_LUT_CALIBRATION);
                tlm_send_status.pid_status.current_tlm = current_tlm;

                t_data.status = tlm_send_status.packed_status;     

                // задаем значение для графика телеметрии в тиках!
                if (current_tlm == TLM_TYPE_RAW) {
                    t_data.period = pulse_data.period_ticks;
                } else if (current_tlm == TLM_TYPE_LUT_CLEARED) {
                    t_data.period = corrected_period_ticks;
                } else if (current_tlm == TLM_TYPE_AVERAGED) {
                    t_data.period = avg_period_ticks;
                } else if (current_tlm == TLM_TYPE_FILTERED) {
                    t_data.period = filtered_period_ticks;
                } else if (current_tlm == TLM_TYPE_INTEGRAL_TERM) {
                    t_data.period = dac_value;
                }
                

                xQueueSend(xTelemetryQueue, &t_data, 0);

            }
        }
    }
}