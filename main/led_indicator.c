#include "led_indicator.h"
#include "driver/gpio.h"
#include "driver/ledc.h" 
#include "driver/mcpwm_timer.h"
#include "driver/mcpwm_oper.h"
#include "driver/mcpwm_cmpr.h"
#include "driver/mcpwm_gen.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "app_config.h"

static const char *TAG = "LED";

// Параметры мигания (volatile для атомарного доступа из разных задач)
static volatile uint32_t blink_period_ms = 0;
static volatile uint8_t blink_duty_percent = 0;
static volatile uint16_t blink_pulse_count = 0;
static volatile uint16_t blink_pulse_current = 0;
static volatile int64_t blink_start_time_us = 0;
static volatile bool led_state = false;


// --- Конфигурация стробоскопа (MCPWM) ---
#define STROBE_MCPWM_GROUP_ID      0
#define STROBE_TIMER_RES_HZ        1000000  // 1 МГц (1 тик = 1 мкс)
#define STROBE_PERIOD_50HZ_TICKS   20000    // 1 000 000 / 50 = 20000 мкс (точно 50.000 Гц)
#define STROBE_PERIOD_60HZ_TICKS   16667    // 1 000 000 / 60 = 16666.67 мкс (59.9988 Гц)

static mcpwm_timer_handle_t strobe_timer = NULL;
static mcpwm_oper_handle_t strobe_oper = NULL;
static mcpwm_cmpr_handle_t strobe_cmpr = NULL;
static mcpwm_gen_handle_t strobe_gen = NULL;
static strobe_mode_t current_strobe_mode = STROBE_MODE_OFF;

void led_init(void)
{
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << LED_GPIO),
        .pull_down_en = 0,
        .pull_up_en = 0,
    };
    gpio_config(&io_conf);
    
    gpio_set_level(LED_GPIO, 0);
    ESP_LOGI(TAG, "LED initialized on GPIO %d", LED_GPIO);
}

static void led_set_level(bool level)
{
    gpio_set_level(LED_GPIO, level ? 1 : 0);
    led_state = level;
}

void led_set_blink(uint32_t period_ms, uint8_t duty_percent, uint16_t pulse_count)
{
    blink_period_ms = period_ms;
    blink_duty_percent = duty_percent;
    blink_pulse_count = pulse_count;
    blink_pulse_current = 0;
    blink_start_time_us = esp_timer_get_time() / 1000;
    
    //ESP_LOGI(TAG, "LED blink set: period=%lu ms, duty=%u%%, pulses=%u", 
    //         period_ms, duty_percent, pulse_count);
}

void led_blink_fast(void)
{
    led_set_blink(200, 50, 0);  // 200мс, 50%, бесконечно
}

void led_blink_once(void)
{
    led_set_blink(500, 50, 1);  // 500мс, 50%, 1 раз
}

void led_blink_twice(void)
{
    led_set_blink(500, 50, 2);  // 500мс, 50%, 2 раза
}

void led_on(void)
{
    led_set_blink(0, 100, 0);   // Постоянно горит
    led_set_level(true);
}

void led_off(void)
{
    led_set_blink(0, 0, 0);     // Выключен
    led_set_level(false);
}

static void led_task(void *pvParameters)
{
    ESP_LOGI(TAG, "LED task started");
    
    while (1) {
        uint32_t period = blink_period_ms;
        uint8_t duty = blink_duty_percent;
        uint16_t count = blink_pulse_count;
        
        
        if (period > 0 && duty > 0) {
            // Режим мигания
            int64_t current_time_us = esp_timer_get_time() / 1000;
            uint32_t elapsed_ms = (uint32_t)(current_time_us - blink_start_time_us);
            
            // Вычисляем время включения и выключения
            uint32_t on_time_ms = (period * duty) / 100;
            //uint32_t off_time_ms = period - on_time_ms;
            
            // Проверяем, нужно ли еще мигать (используем глобальную переменную напрямую)
            if (blink_pulse_current < count || count == 0) {
                // Еще нужно мигать
                if (elapsed_ms < on_time_ms) {
                    // Фаза ВКЛЮЧЕНИЯ
                    if (!led_state) {
                        led_set_level(true);
                    }
                } else if (elapsed_ms < period) {
                    // Фаза ВЫКЛЮЧЕНИЯ внутри текущего цикла
                    if (led_state) {
                        led_set_level(false);
                        //blink_pulse_current = current + 1;
                    }
                } else {
                    // Полный цикл (ВКЛ+ВЫКЛ) завершен. Переходим к следующему.
                    blink_start_time_us = current_time_us;
                    blink_pulse_current++;

                    // Сразу включаем светодиод для нового цикла, если он еще нужен
                    if (blink_pulse_current < count || count == 0) {
                        led_set_level(true);
                    } else {
                        led_set_level(false); // На всякий случай гасим, если это был последний
                    }
                }
            } else {
                // Все импульсы отмигали, выключаем
                if (led_state) {
                    led_set_level(false);
                }
            }
        }
        // Если period == 0 или duty == 0, ничего не делаем (состояние установлено функциями led_on/led_off)
        
        vTaskDelay(pdMS_TO_TICKS(10));  // Проверка каждые 10мс
    }
}

void led_task_start(void)
{
    xTaskCreatePinnedToCore(
        led_task,
        "led_task",
        2048,
        NULL,
        3,
        NULL,
        0
    );
}


// ==========================================
// Функции стробоскопа (Аппаратный MCPWM, тактирование от кварца)
// ==========================================

void strobe_led_init(void)
{
    // 1. Создаём таймер MCPWM (тактируется от кварцевого PLL 160 МГц -> делитель до 1 МГц)
    mcpwm_timer_config_t timer_config = {
        .group_id = STROBE_MCPWM_GROUP_ID,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT, // PLL_F160M (кварцевая стабильность)
        .resolution_hz = STROBE_TIMER_RES_HZ,
        .period_ticks = STROBE_PERIOD_50HZ_TICKS,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    };
    ESP_ERROR_CHECK(mcpwm_new_timer(&timer_config, &strobe_timer));

    // 2. Создаём оператор и связываем его с таймером
    mcpwm_operator_config_t oper_config = {
        .group_id = STROBE_MCPWM_GROUP_ID,
    };
    ESP_ERROR_CHECK(mcpwm_new_operator(&oper_config, &strobe_oper));
    ESP_ERROR_CHECK(mcpwm_operator_connect_timer(strobe_oper, strobe_timer));

    // 3. Создаём компаратор для управления длительностью вспышки
    mcpwm_comparator_config_t cmpr_config = {
        .flags.update_cmp_on_tez = true, // Обновление скважности синхронно в начале периода (без глитчей)
    };
    ESP_ERROR_CHECK(mcpwm_new_comparator(strobe_oper, &cmpr_config, &strobe_cmpr));
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(strobe_cmpr, 0));

    // 4. Создаём генератор на STROBE_GPIO (GPIO 6)
    mcpwm_generator_config_t gen_config = {
        .gen_gpio_num = STROBE_GPIO,
    };
    ESP_ERROR_CHECK(mcpwm_new_generator(strobe_oper, &gen_config, &strobe_gen));

    // Настраиваем действия генератора:
    // В начале периода (TEZ) -> HIGH, при совпадении с компаратором -> LOW
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(
        strobe_gen,
        MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)));
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
        strobe_gen,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, strobe_cmpr, MCPWM_GEN_ACTION_LOW)));

    // При старте принудительно удерживаем выход в LOW (стробоскоп выключен)
    ESP_ERROR_CHECK(mcpwm_generator_set_force_level(strobe_gen, 0, true));

    // Запускаем таймер
    ESP_ERROR_CHECK(mcpwm_timer_enable(strobe_timer));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(strobe_timer, MCPWM_TIMER_START_NO_STOP));

    ESP_LOGI(TAG, "Strobe LED (GPIO %d) initialized with crystal-locked MCPWM", STROBE_GPIO);
}

void strobe_led_set_mode(strobe_mode_t mode, uint8_t duty_percent)
{
    current_strobe_mode = mode;

    if (mode == STROBE_MODE_OFF || duty_percent == 0) {
        // Аппаратно фиксируем уровень 0 на выходе (ни одного паразитного импульса)
        ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(strobe_cmpr, 0));
        ESP_ERROR_CHECK(mcpwm_generator_set_force_level(strobe_gen, 0, true));
        ESP_LOGI(TAG, "Strobe: OFF");
        return;
    }

    if (duty_percent > 100) {
        duty_percent = 100;
    }

    uint32_t period_ticks = (mode == STROBE_MODE_50HZ) ? STROBE_PERIOD_50HZ_TICKS : STROBE_PERIOD_60HZ_TICKS;
    uint32_t cmp_ticks = (period_ticks * duty_percent) / 100;

    // Обновляем период (50 Гц или 60 Гц) и порог компаратора
    ESP_ERROR_CHECK(mcpwm_timer_set_period(strobe_timer, period_ticks));
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(strobe_cmpr, cmp_ticks));

    // Снимаем принудительную блокировку выхода (значение -1 отключает force level)
    ESP_ERROR_CHECK(mcpwm_generator_set_force_level(strobe_gen, -1, true));

    ESP_LOGI(TAG, "Strobe: %s, Duty: %u%% (%lu us / %lu us)",
             (mode == STROBE_MODE_50HZ) ? "50.00 Hz" : "60.00 Hz",
             duty_percent, cmp_ticks, period_ticks);
}