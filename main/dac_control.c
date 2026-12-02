#include "app_config.h"
#include "dac_control.h"
#include "driver/i2c.h"
#include "esp_log.h"

static const char *TAG = "DAC";


uint8_t addr=0;

void dac_init(void)
{
    ESP_LOGI(TAG, "Initializing I2C Master for MCP4725...");

    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };

    esp_err_t err = i2c_param_config(I2C_MASTER_NUM, &conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C config failed: %s", esp_err_to_name(err));
        return;
    }

    err = i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C driver install failed: %s", esp_err_to_name(err));
        return;
    }

    ESP_LOGI(TAG, "I2C initialized successfully.");

     // Сканирование I2C шины
    ESP_LOGI(TAG, "Scanning I2C bus...");
    bool device_found = false;
    addr=0;
    while (device_found == false || addr > 127) {
        addr++;
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
        i2c_master_stop(cmd);
        esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(100));
        i2c_cmd_link_delete(cmd);
        
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "Found device at 0x%02X", addr);
            device_found = true;
        }
        
    }
    
    if (!device_found) {
        ESP_LOGE(TAG, "No I2C devices found! Check wiring:");
        ESP_LOGE(TAG, "  - SDA (GPIO %d) connected to MCP4725 SDA", I2C_MASTER_SDA_IO);
        ESP_LOGE(TAG, "  - SCL (GPIO %d) connected to MCP4725 SCL", I2C_MASTER_SCL_IO);
        ESP_LOGE(TAG, "  - VCC and GND connected properly");
        ESP_LOGE(TAG, "  - Pull-up resistors on SDA and SCL (4.7kΩ recommended)");
    } else if (addr != MCP4725_ADDR) {
        ESP_LOGW(TAG, "MCP4725 found at 0x%02X, but expected 0x%02X", addr, MCP4725_ADDR);
        ESP_LOGW(TAG, "Update MCP4725_ADDRESS in dac_control.c");
    }

    // При старте сразу выставляем нейтральное значение (середина шкалы)
    dac_set_value(2048);
}

void dac_set_value(uint16_t value)
{
    // Ограничиваем диапазон 12 бит
    if (value > 4095) value = 4095;

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    
    // Старт условия
    i2c_master_start(cmd);
    
    // Адрес устройства + бит записи
    i2c_master_write_byte(cmd, (MCP4725_ADDR << 1) | I2C_MASTER_WRITE, true);
    
    // MCP4725 Fast Write Mode: отправляем сразу 2 байта данных
    // Старшие 4 бита (D11..D8)
    i2c_master_write_byte(cmd, (value >> 8) & 0x0F, true);
    // Младшие 8 бит (D7..D0)
    i2c_master_write_byte(cmd, value & 0xFF, true);
    
    // Стоп условие
    i2c_master_stop(cmd);

    // Отправка команды с таймаутом 100 мс
    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "DAC write failed: %s", esp_err_to_name(ret));
    }
}