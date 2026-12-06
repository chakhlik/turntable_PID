#include "app_config.h"
#include "mcpwm_capture.h"
#include "driver/mcpwm_cap.h"
#include "driver/gpio_filter.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

static const char *TAG = "MCPWM_CAP";

static mcpwm_cap_timer_handle_t cap_timer = NULL;
static mcpwm_cap_channel_handle_t cap_chan = NULL;
static gpio_glitch_filter_handle_t glitch_filter = NULL;

QueueHandle_t xPulseQueue = NULL;
uint64_t zero_mark_threshhold = ZERO_MARK_THRESHOLD_TICKS_33;

static bool IRAM_ATTR mcpwm_capture_cb(mcpwm_cap_channel_handle_t chan,
                                       const mcpwm_capture_event_data_t *edata,
                                       void *user_data)
{
    static uint32_t last_cap_ticks = 0;
    static bool first_edge = true;
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    uint32_t current_ticks = edata->cap_value;

    if (first_edge) {
        last_cap_ticks = current_ticks;
        first_edge = false;
        return false;
    }

    // Аппаратная разница в тиках 80 МГц (12.5 нс).
    // Переполнение 32-битного счётчика (раз в ~53.68 сек) обрабатывается корректно.
    uint32_t period_ticks = current_ticks - last_cap_ticks;
    last_cap_ticks = current_ticks;

    pulse_data_t data;
    data.period_ticks = period_ticks;
    data.pulse_index = 0;
    data.is_zero_mark = (period_ticks > (uint32_t)zero_mark_threshhold);

    if (xPulseQueue != NULL) {
        xQueueSendFromISR(xPulseQueue, &data, &xHigherPriorityTaskWoken);
    }

    return (xHigherPriorityTaskWoken == pdTRUE);
}

void mcpwm_capture_init(int gpio_num)
{
    ESP_LOGI(TAG, "Initializing MCPWM Capture on GPIO %d (Core %d)", gpio_num, xPortGetCoreID());

    if (xPulseQueue == NULL) {
        xPulseQueue = xQueueCreate(32, sizeof(pulse_data_t));
    }

    // 1. Аппаратный фильтр глитчей на пине (отсекает иголки < 25 нс после 74HC14)
    gpio_pin_glitch_filter_config_t filter_cfg = {
        .clk_src = GLITCH_FILTER_CLK_SRC_DEFAULT,
        .gpio_num = gpio_num,
    };
    ESP_ERROR_CHECK(gpio_new_pin_glitch_filter(&filter_cfg, &glitch_filter));
    ESP_ERROR_CHECK(gpio_glitch_filter_enable(glitch_filter));

    // 2. Создаём таймер захвата MCPWM (APB 80 МГц -> 12.5 нс)
    mcpwm_capture_timer_config_t timer_cfg = {
        .clk_src = MCPWM_CAPTURE_CLK_SRC_DEFAULT,
        .group_id = 0,
    };
    ESP_ERROR_CHECK(mcpwm_new_capture_timer(&timer_cfg, &cap_timer));

    // 3. Создаём канал захвата по нарастающему фронту
    // Подтяжки отключены, так как выход 74HC14 — активный push-pull
    mcpwm_capture_channel_config_t chan_cfg = {
        .gpio_num = gpio_num,
        .prescale = 1,
        .flags.pos_edge = true,
        .flags.neg_edge = false,
        .flags.pull_up = false,
        .flags.pull_down = false,
    };
    ESP_ERROR_CHECK(mcpwm_new_capture_channel(cap_timer, &chan_cfg, &cap_chan));

    // 4. Регистрируем колбэк захвата
    mcpwm_capture_event_callbacks_t cbs = {
        .on_cap = mcpwm_capture_cb,
    };
    ESP_ERROR_CHECK(mcpwm_capture_channel_register_event_callbacks(cap_chan, &cbs, NULL));

    // 5. Включаем канал и запускаем таймер
    ESP_ERROR_CHECK(mcpwm_capture_channel_enable(cap_chan));
    ESP_ERROR_CHECK(mcpwm_capture_timer_enable(cap_timer));
    ESP_ERROR_CHECK(mcpwm_capture_timer_start(cap_timer));

    uint32_t clk_hz = 0;
    ESP_ERROR_CHECK(mcpwm_capture_timer_get_resolution(cap_timer, &clk_hz));
    ESP_LOGI(TAG, "MCPWM Capture initialized. Resolution: %lu Hz (%.1f ns)", 
             clk_hz, 1000000000.0f / (float)clk_hz);
}

void mcpwm_capture_pause(void)
{
    if (cap_chan != NULL) {
        mcpwm_capture_channel_disable(cap_chan);
    }
}

void mcpwm_capture_resume(void)
{
    if (cap_chan != NULL) {
        mcpwm_capture_channel_enable(cap_chan);
    }
}