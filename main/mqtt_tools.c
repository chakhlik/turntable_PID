#include "secrets.h"
#include "app_config.h"
#include "mqtt_tools.h"
#include "mqtt_client.h"
#include "esp_log.h"
#include "fsm.h"
#include "pid_controller.h"
#include "dac_control.h"

static const char *TAG = "MQTT";

static esp_mqtt_client_handle_t client = NULL;

static void mqtt_event_handler(void *handler_args, esp_event_base_t base, 
                               int32_t event_id, void *event_data)
{
    esp_mqtt_event_handle_t event = event_data;
    
    switch ((esp_mqtt_event_id_t)event_id) {
        case MQTT_EVENT_CONNECTED:
            ESP_LOGI(TAG, "MQTT connected");
            // Подписываемся на топики управления
            esp_mqtt_client_subscribe(client, "turntable/play", 1);
            esp_mqtt_client_subscribe(client, "turntable/speed", 1);
            esp_mqtt_client_subscribe(client, "turntable/pid_mode", 1);
            esp_mqtt_client_subscribe(client, "turntable/pid_ki", 1);
            esp_mqtt_client_subscribe(client, "turntable/pid_kp", 1);
            esp_mqtt_client_subscribe(client, "turntable/pid_kd", 1);
            esp_mqtt_client_subscribe(client, "turntable/set_dac", 1);
            esp_mqtt_client_subscribe(client, "turntable/lut_cmd", 1);
            esp_mqtt_client_subscribe(client, "turntable/tlm_type", 1);
            esp_mqtt_client_subscribe(client, "turntable/afc", 1);
            esp_mqtt_client_subscribe(client, "turntable/afc_l_rate", 1);
            esp_mqtt_client_subscribe(client, "turntable/afc_gain", 1);
            esp_mqtt_client_subscribe(client, "turntable/lut_type", 1);
            esp_mqtt_client_subscribe(client, "turntable/lut_zero", 1);
            esp_mqtt_client_subscribe(client, "turntable/alpha", 1);
            break;
            
        case MQTT_EVENT_DISCONNECTED:
            ESP_LOGW(TAG, "MQTT disconnected");
            break;
            
        case MQTT_EVENT_DATA:
            ESP_LOGI(TAG, "TOPIC=%.*s", event->topic_len, event->topic);
            ESP_LOGI(TAG, "DATA=%.*s", event->data_len, event->data);
            
            // Обработка команд
            if (strncmp(event->topic, "turntable/play", event->topic_len) == 0) {
                if (strncmp(event->data, "ON", event->data_len) == 0) {
                    fsm_event_play();
                } else if (strncmp(event->data, "OFF", event->data_len) == 0) {
                    fsm_event_stop();
                }
            } else if (strncmp(event->topic, "turntable/speed", event->topic_len) == 0) {
                if (strncmp(event->data, "33", event->data_len) == 0) {
                    fsm_event_speed_33();
                } else if (strncmp(event->data, "45", event->data_len) == 0) {
                    fsm_event_speed_45();
                }
            } else if (strncmp(event->topic, "turntable/pid_mode", event->topic_len) == 0) {
                if (strncmp(event->data, "ON", event->data_len) == 0) {
                    pid_set_mode(PID_MODE_ON);
                } else if (strncmp(event->data, "OFF", event->data_len) == 0) {
                    pid_set_mode(PID_MODE_OFF);
                } else if (strncmp(event->data, "LUT", event->data_len) == 0) {
                    pid_set_mode(PID_MODE_LUT_CALIBRATION);
                } else if (strncmp(event->data, "ON_A", event->data_len) == 0) {
                    pid_set_mode(PID_MODE_LUT_ACTIVE);
                } else if (strncmp(event->data, "OFF_A", event->data_len) == 0) {
                    pid_set_mode(PID_MODE_OFF_LUT_ACTIVE);
                }
            } else if (strncmp(event->topic, "turntable/afc", event->topic_len) == 0) {
                if (strncmp(event->data, "ON", event->data_len) == 0) {
                    pid_set_mode(AFC_ON);
                } else if (strncmp(event->data, "OFF", event->data_len) == 0) {
                    pid_set_mode(AFC_OFF);
                } 
            } else if (strncmp(event->topic, "turntable/lut_type", event->topic_len) == 0) {
                if (strncmp(event->data, "ON", event->data_len) == 0) {
                    pid_set_mode(MECH_ON);
                } else if (strncmp(event->data, "OFF", event->data_len) == 0) {
                    pid_set_mode(MECH_OFF);
                }
            } else if (strncmp(event->topic, "turntable/tlm_type", event->topic_len) == 0) {
                if (strncmp(event->data, "RAW", event->data_len) == 0) {
                    current_tlm = TLM_TYPE_RAW;
                } else if (strncmp(event->data, "LUT", event->data_len) == 0) {
                    current_tlm = TLM_TYPE_LUT_CLEARED;
                } else if (strncmp(event->data, "AVER", event->data_len) == 0) {
                    current_tlm = TLM_TYPE_AVERAGED;
                } else if (strncmp(event->data, "FILT", event->data_len) == 0) {
                    current_tlm = TLM_TYPE_FILTERED;
                } else if (strncmp(event->data, "INTEG", event->data_len) == 0) {
                    current_tlm = TLM_TYPE_INTEGRAL_TERM;
                }
            } else if (strncmp(event->topic, "turntable/pid_ki", event->topic_len) == 0) {
                // Парсим значение Ki из данных
                char data_buf[32] = {0};
                memcpy(data_buf, event->data, event->data_len < 31 ? event->data_len : 31);
                float ki = atof(data_buf);
                pid_set_ki(ki);
            } else if (strncmp(event->topic, "turntable/pid_kp", event->topic_len) == 0) {
                // Парсим значение Kp из данных
                char data_buf[32] = {0};
                memcpy(data_buf, event->data, event->data_len < 31 ? event->data_len : 31);
                float kp = atof(data_buf);
                pid_set_kp(kp);
            } else if (strncmp(event->topic, "turntable/pid_kd", event->topic_len) == 0) {
                // Парсим значение Kd из данных
                char data_buf[32] = {0};
                memcpy(data_buf, event->data, event->data_len < 31 ? event->data_len : 31);
                float kd = atof(data_buf);
                pid_set_kd(kd);
            } else if (strncmp(event->topic, "turntable/afc_l_rate", event->topic_len) == 0) {
                // Парсим значение learning rate из данных
                char data_buf[32] = {0};
                memcpy(data_buf, event->data, event->data_len < 31 ? event->data_len : 31);
                float ar = atof(data_buf);
                pid_set_ar(ar);
            } else if (strncmp(event->topic, "turntable/afc_gain", event->topic_len) == 0) {
                // Парсим значение gain из данных
                char data_buf[32] = {0};
                memcpy(data_buf, event->data, event->data_len < 31 ? event->data_len : 31);
                float ag = atof(data_buf);
                pid_set_ag(ag);
            } else if (strncmp(event->topic, "turntable/set_dac", event->topic_len) == 0) {
                // Парсим значение DAC из данных
                char data_buf[32] = {0};
                memcpy(data_buf, event->data, event->data_len < 31 ? event->data_len : 31);
                uint16_t set_dac = atoi(data_buf);
                //dac_set_value(set_dac);
                manual_set_dac(set_dac);
            } else if (strncmp(event->topic, "turntable/lut_zero", event->topic_len) == 0) {
                // Парсим значение корректировки нулевой метки из данных
                char data_buf[32] = {0};
                memcpy(data_buf, event->data, event->data_len < 31 ? event->data_len : 31);
                uint32_t set_zero = atoi(data_buf);
                lut_set_zero(set_zero);
            } else if (strncmp(event->topic, "turntable/alpha", event->topic_len) == 0) {
                // Парсим значение постоянной фильтра
                char data_buf[32] = {0};
                memcpy(data_buf, event->data, event->data_len < 31 ? event->data_len : 31);
                float set_alpha = atof(data_buf);
                pid_set_alpha(set_alpha);
            } else if (strncmp(event->topic, "turntable/lut_cmd", event->topic_len) == 0) {
                if (strncmp(event->data, "CLEAR", event->data_len) == 0) {
                    lut_clear_ram();
                } 
                else if (strncmp(event->data, "LOAD", event->data_len) == 0) {
                    lut_load_from_nvs();
                } 
                else if (strncmp(event->data, "SAVE", event->data_len) == 0) {
                    lut_calculate_and_save();
                }
            }
            break;
            
        default:
            ESP_LOGI(TAG, "Other event id:%d", event->event_id);
            break;
    }
}

void my_mqtt_client_init(void)
{
    esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.uri = MQTT_BROKER_URI,
        .credentials.username = MQTT_USERNAME,
        .credentials.authentication.password = MQTT_PASSWORD,
    };

    client = esp_mqtt_client_init(&mqtt_cfg);
    esp_mqtt_client_register_event(client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    esp_mqtt_client_start(client);
    
    ESP_LOGI(TAG, "MQTT client initialized");
}

void my_mqtt_client_publish(const char* topic, const char* data)
{
    if (client != NULL) {
        esp_mqtt_client_publish(client, topic, data, strlen(data), 1, 0);
    }
}