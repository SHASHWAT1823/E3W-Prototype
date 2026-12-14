#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/portmacro.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/i2c_master.h"
#include "driver/twai.h"
#include "config.h"

static const char *TAG = "E3W_TRACKER";

static i2c_master_dev_handle_t adxl_dev = NULL;
static bool adxl_ready = false;
static bool can_ready = false;

static portMUX_TYPE g_data_mux = portMUX_INITIALIZER_UNLOCKED;
static float g_ax = 0.0f, g_ay = 0.0f, g_az = 0.0f;
static float g_batt_v = 0.0f, g_soc = 0.0f, g_speed_kmph = 0.0f;
static char g_last_nmea[100] = "NO_FIX";

static void init_gpio(void) {
    uint64_t pin_mask = 0;
    if (PWR_SENSE_PIN != GPIO_NUM_NC) {
        pin_mask |= (1ULL << PWR_SENSE_PIN);
    }
    if (ADXL_INT1_PIN != GPIO_NUM_NC) {
        pin_mask |= (1ULL << ADXL_INT1_PIN);
    }

    if (pin_mask == 0) {
        ESP_LOGI(TAG, "No optional sense/INT GPIOs enabled (all NC)");
        return;
    }

    gpio_config_t io_conf = {
        .pin_bit_mask = pin_mask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);
}

static int read_power_sense(void) {
    if (PWR_SENSE_PIN == GPIO_NUM_NC) {
        return 1; // Default assume main power OK when sense pin is NC
    }
    return gpio_get_level(PWR_SENSE_PIN);
}

static void init_adxl345(void) {
    i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .scl_io_num = I2C_SCL_PIN,
        .sda_io_num = I2C_SDA_PIN,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true
    };
    i2c_master_bus_handle_t bus_handle;
    if (i2c_new_master_bus(&bus_cfg, &bus_handle) != ESP_OK) {
        ESP_LOGE(TAG, "I2C master bus init failed");
        return;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = ADXL345_I2C_ADDR,
        .scl_speed_hz = 100000
    };
    if (i2c_master_bus_add_device(bus_handle, &dev_cfg, &adxl_dev) != ESP_OK) {
        ESP_LOGE(TAG, "ADXL345 add device failed");
        return;
    }

    uint8_t reg = 0x00, dev_id = 0;
    if (i2c_master_transmit_receive(adxl_dev, &reg, 1, &dev_id, 1, 100) == ESP_OK && dev_id == 0xE5) {
        uint8_t pwr_ctl[2] = {0x2D, 0x08};  // Measurement mode
        uint8_t data_fmt[2] = {0x31, 0x08}; // Full resolution +/-2g
        i2c_master_transmit(adxl_dev, pwr_ctl, 2, 100);
        i2c_master_transmit(adxl_dev, data_fmt, 2, 100);
        adxl_ready = true;
        ESP_LOGI(TAG, "ADXL345 online (DEVID=0x%02X)", dev_id);
    } else {
        ESP_LOGW(TAG, "ADXL345 not detected (DEVID=0x%02X)", dev_id);
    }
}

static void read_adxl345(void) {
    if (!adxl_ready) return;
    uint8_t start_reg = 0x32;
    uint8_t raw[6] = {0};
    if (i2c_master_transmit_receive(adxl_dev, &start_reg, 1, raw, 6, 100) == ESP_OK) {
        int16_t x = (int16_t)((raw[1] << 8) | raw[0]);
        int16_t y = (int16_t)((raw[3] << 8) | raw[2]);
        int16_t z = (int16_t)((raw[5] << 8) | raw[4]);

        taskENTER_CRITICAL(&g_data_mux);
        g_ax = x * 0.0039f * 9.81f;
        g_ay = y * 0.0039f * 9.81f;
        g_az = z * 0.0039f * 9.81f;
        taskEXIT_CRITICAL(&g_data_mux);
    }
}

static void init_can(void) {
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_LISTEN_ONLY);
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_250KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK && twai_start() == ESP_OK) {
        can_ready = true;
        ESP_LOGI(TAG, "TWAI CAN started in LISTEN_ONLY @ 250 kbps");
    } else {
        ESP_LOGE(TAG, "TWAI CAN init failed");
    }
}

static void can_task(void *arg) {
    twai_message_t msg;
    while (1) {
        if (can_ready && twai_receive(&msg, pdMS_TO_TICKS(100)) == ESP_OK) {
            if (msg.identifier == 0x18FF50E5 && msg.data_length_code >= 4) {
                float v = ((msg.data[0] << 8) | msg.data[1]) * 0.1f;
                float soc = (float)msg.data[2];
                taskENTER_CRITICAL(&g_data_mux);
                g_batt_v = v;
                g_soc = soc;
                taskEXIT_CRITICAL(&g_data_mux);
            } else if (msg.identifier == 0x0CF00400 && msg.data_length_code >= 2) {
                float spd = ((msg.data[0] << 8) | msg.data[1]) * 0.1f;
                taskENTER_CRITICAL(&g_data_mux);
                g_speed_kmph = spd;
                taskEXIT_CRITICAL(&g_data_mux);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static void init_uarts(void) {
    uart_config_t gps_cfg = {
        .baud_rate = GPS_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };
    uart_driver_install(GPS_UART_PORT, 1024, 0, 0, NULL, 0);
    uart_param_config(GPS_UART_PORT, &gps_cfg);
    uart_set_pin(GPS_UART_PORT, GPS_TX_PIN, GPS_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    uart_config_t modem_cfg = gps_cfg;
    modem_cfg.baud_rate = MODEM_BAUD_RATE;
    uart_driver_install(MODEM_UART_PORT, 2048, 1024, 0, NULL, 0);
    uart_param_config(MODEM_UART_PORT, &modem_cfg);
    uart_set_pin(MODEM_UART_PORT, MODEM_TX_PIN, MODEM_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

static void gps_task(void *arg) {
    uint8_t rx_chunk[64];
    char line[128];
    size_t line_pos = 0;

    while (1) {
        int len = uart_read_bytes(GPS_UART_PORT, rx_chunk, sizeof(rx_chunk), pdMS_TO_TICKS(200));
        for (int i = 0; i < len; i++) {
            char c = (char)rx_chunk[i];
            if (c == '\r') continue;
            if (c == '\n') {
                line[line_pos] = '\0';
                if (strncmp(line, "$GPRMC", 6) == 0 || strncmp(line, "$GNRMC", 6) == 0) {
                    taskENTER_CRITICAL(&g_data_mux);
                    snprintf(g_last_nmea, sizeof(g_last_nmea), "%s", line);
                    taskEXIT_CRITICAL(&g_data_mux);
                }
                line_pos = 0;
            } else if (line_pos < sizeof(line) - 1) {
                line[line_pos++] = c;
            } else {
                line_pos = 0; // Reset on malformed overly long line
            }
        }
    }
}

static bool modem_wait_response(const char *expected, uint32_t timeout_ms) {
    char rx_buf[256] = {0};
    size_t total = 0;
    TickType_t start = xTaskGetTickCount();

    while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(timeout_ms)) {
        int len = uart_read_bytes(MODEM_UART_PORT, (uint8_t *)(rx_buf + total),
                                  sizeof(rx_buf) - total - 1, pdMS_TO_TICKS(50));
        if (len > 0) {
            total += len;
            rx_buf[total] = '\0';
            if (strstr(rx_buf, expected) != NULL) {
                return true;
            }
            if (strstr(rx_buf, "ERROR") != NULL) {
                ESP_LOGW(TAG, "Modem ERROR waiting for '%s': %s", expected, rx_buf);
                return false;
            }
        }
    }
    ESP_LOGW(TAG, "Modem timeout waiting for '%s' (got: %s)", expected, rx_buf);
    return false;
}

static bool modem_send_at(const char *cmd, const char *expected, uint32_t timeout_ms) {
    uart_flush_input(MODEM_UART_PORT);
    uart_write_bytes(MODEM_UART_PORT, cmd, strlen(cmd));
    uart_write_bytes(MODEM_UART_PORT, "\r\n", 2);
    return modem_wait_response(expected, timeout_ms);
}

static bool modem_init_and_connect_mqtt(void) {
    char cmd[160];

    // 1. Sync AT baud & disable echo
    for (int i = 0; i < 5; i++) {
        if (modem_send_at("AT", "OK", 1000)) break;
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    if (!modem_send_at("ATE0", "OK", 1000)) return false;

    // 2. Check SIM card
    if (!modem_send_at("AT+CPIN?", "READY", 3000)) {
        ESP_LOGE(TAG, "SIM not ready");
        return false;
    }

    // 3. Configure APN & wait for LTE/EPS network registration (max 45s)
    snprintf(cmd, sizeof(cmd), "AT+CGDCONT=1,\"IP\",\"%s\"", SIM_APN);
    modem_send_at(cmd, "OK", 2000);

    bool attached = false;
    for (int attempt = 0; attempt < 22; attempt++) {
        if (modem_send_at("AT+CEREG?", "+CEREG: 0,1", 1000) ||
            modem_send_at("AT+CEREG?", "+CEREG: 0,5", 1000) ||
            modem_send_at("AT+CGREG?", "+CGREG: 0,1", 1000) ||
            modem_send_at("AT+CGREG?", "+CGREG: 0,5", 1000)) {
            attached = true;
            break;
        }
        ESP_LOGI(TAG, "Waiting for cellular registration (%d/22)...", attempt + 1);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
    if (!attached) {
        ESP_LOGE(TAG, "Cellular registration timed out");
        return false;
    }

    modem_send_at("AT+CGATT=1", "OK", 5000);

    // 4. Clean any stale MQTT session before starting fresh
    modem_send_at("AT+CMQTTDISC=0,60", "OK", 2000);
    modem_send_at("AT+CMQTTREL=0", "OK", 2000);
    modem_send_at("AT+CMQTTSTOP", "OK", 2000);
    vTaskDelay(pdMS_TO_TICKS(500));

    if (!modem_send_at("AT+CMQTTSTART", "+CMQTTSTART: 0", 5000)) {
        ESP_LOGE(TAG, "CMQTTSTART failed");
        return false;
    }

    snprintf(cmd, sizeof(cmd), "AT+CMQTTACCQ=0,\"%s\",0", MQTT_CLIENT_ID);
    if (!modem_send_at(cmd, "OK", 3000)) {
        ESP_LOGE(TAG, "CMQTTACCQ failed");
        return false;
    }

    snprintf(cmd, sizeof(cmd), "AT+CMQTTCONNECT=0,\"%s\",60,1", MQTT_BROKER_URI);
    if (!modem_send_at(cmd, "+CMQTTCONNECT: 0,0", 10000)) {
        ESP_LOGE(TAG, "CMQTTCONNECT failed");
        return false;
    }

    ESP_LOGI(TAG, "MQTT connected to %s", MQTT_BROKER_URI);
    return true;
}

static bool mqtt_publish(const char *topic, const char *data) {
    char cmd[64];
    int topic_len = (int)strlen(topic);
    int data_len = (int)strlen(data);

    // Step 1: Set topic (exact bytes, NO trailing \r\n)
    snprintf(cmd, sizeof(cmd), "AT+CMQTTTOPIC=0,%d", topic_len);
    if (!modem_send_at(cmd, ">", 2000)) return false;
    uart_write_bytes(MODEM_UART_PORT, topic, topic_len);
    if (!modem_wait_response("OK", 2000)) return false;

    // Step 2: Set payload (exact bytes, NO trailing \r\n)
    snprintf(cmd, sizeof(cmd), "AT+CMQTTPAYLOAD=0,%d", data_len);
    if (!modem_send_at(cmd, ">", 2000)) return false;
    uart_write_bytes(MODEM_UART_PORT, data, data_len);
    if (!modem_wait_response("OK", 2000)) return false;

    // Step 3: Publish (QoS 1, timeout 60s)
    return modem_send_at("AT+CMQTTPUB=0,1,60", "+CMQTTPUB: 0,0", 10000);
}

static void telemetry_task(void *arg) {
    char payload[384];
    char nmea_copy[100];
    float ax, ay, az, batt_v, soc, speed;
    int last_pwr = read_power_sense();
    bool mqtt_connected = false;

    while (1) {
        if (!mqtt_connected) {
            mqtt_connected = modem_init_and_connect_mqtt();
            if (!mqtt_connected) {
                ESP_LOGW(TAG, "Retrying modem/MQTT connection in 5s...");
                vTaskDelay(pdMS_TO_TICKS(5000));
                continue;
            }
        }

        read_adxl345();
        int pwr_ok = read_power_sense();

        taskENTER_CRITICAL(&g_data_mux);
        ax = g_ax;
        ay = g_ay;
        az = g_az;
        batt_v = g_batt_v;
        soc = g_soc;
        speed = g_speed_kmph;
        snprintf(nmea_copy, sizeof(nmea_copy), "%s", g_last_nmea);
        taskEXIT_CRITICAL(&g_data_mux);

        if (last_pwr == 1 && pwr_ok == 0) {
            snprintf(payload, sizeof(payload),
                     "{\"event\":\"MAIN_POWER_CUT\",\"ups\":1,\"nmea\":\"%s\"}", nmea_copy);
            if (!mqtt_publish(MQTT_TOPIC_ALERT, payload)) {
                mqtt_connected = false;
            }
        }
        last_pwr = pwr_ok;

        snprintf(payload, sizeof(payload),
                 "{\"pwr\":%d,\"v\":%.1f,\"soc\":%.0f,\"spd\":%.1f,\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,\"gps\":\"%s\"}",
                 pwr_ok, (double)batt_v, (double)soc, (double)speed,
                 (double)ax, (double)ay, (double)az, nmea_copy);

        ESP_LOGI(TAG, "TELEMETRY: %s", payload);

        if (!mqtt_publish(MQTT_TOPIC_DATA, payload)) {
            ESP_LOGW(TAG, "MQTT publish failed; will reconnect");
            mqtt_connected = false;
        }

        vTaskDelay(pdMS_TO_TICKS(TELEMETRY_PERIOD_MS));
    }
}

void app_main(void) {
    ESP_LOGI(TAG, "=== E3W-Prototype (ESP-IDF) Booting ===");
    init_gpio();
    init_uarts();
    init_adxl345();
    init_can();

    xTaskCreate(can_task, "can_task", 3072, NULL, 5, NULL);
    xTaskCreate(gps_task, "gps_task", 3072, NULL, 4, NULL);
    xTaskCreate(telemetry_task, "telemetry_task", 4608, NULL, 3, NULL);
}