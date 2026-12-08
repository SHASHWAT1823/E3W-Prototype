#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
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

static volatile float g_ax = 0.0f, g_ay = 0.0f, g_az = 0.0f;
static volatile float g_batt_v = 0.0f, g_soc = 0.0f, g_speed_kmph = 0.0f;
static char g_last_nmea[96] = "NO_FIX";

static void init_gpio(void) {
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PWR_SENSE_PIN) | (1ULL << ADXL_INT1_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);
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
    if (i2c_new_master_bus(&bus_cfg, &bus_handle) != ESP_OK) return;

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = ADXL345_I2C_ADDR,
        .scl_speed_hz = 100000
    };
    if (i2c_master_bus_add_device(bus_handle, &dev_cfg, &adxl_dev) != ESP_OK) return;

    uint8_t reg = 0x00, dev_id = 0;
    if (i2c_master_transmit_receive(adxl_dev, &reg, 1, &dev_id, 1, 100) == ESP_OK && dev_id == 0xE5) {
        uint8_t pwr_ctl[2] = {0x2D, 0x08};
        uint8_t data_fmt[2] = {0x31, 0x08};
        i2c_master_transmit(adxl_dev, pwr_ctl, 2, 100);
        i2c_master_transmit(adxl_dev, data_fmt, 2, 100);
        adxl_ready = true;
        ESP_LOGI(TAG, "ADXL345 online (DEVID=0x%02X)", dev_id);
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
        g_ax = x * 0.0039f * 9.81f;
        g_ay = y * 0.0039f * 9.81f;
        g_az = z * 0.0039f * 9.81f;
    }
}

static void init_can(void) {
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_LISTEN_ONLY);
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_250KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK && twai_start() == ESP_OK) {
        can_ready = true;
        ESP_LOGI(TAG, "TWAI CAN started in LISTEN_ONLY @ 250 kbps");
    }
}

static void can_task(void *arg) {
    twai_message_t msg;
    while (1) {
        if (can_ready && twai_receive(&msg, pdMS_TO_TICKS(100)) == ESP_OK) {
            if (msg.identifier == 0x18FF50E5 && msg.data_length_code >= 4) {
                g_batt_v = ((msg.data[0] << 8) | msg.data[1]) * 0.1f;
                g_soc = (float)msg.data[2];
            } else if (msg.identifier == 0x0CF00400 && msg.data_length_code >= 2) {
                g_speed_kmph = ((msg.data[0] << 8) | msg.data[1]) * 0.1f;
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
    uint8_t buf[128];
    while (1) {
        int len = uart_read_bytes(GPS_UART_PORT, buf, sizeof(buf) - 1, pdMS_TO_TICKS(200));
        if (len > 0) {
            buf[len] = '\0';
            char *rmc = strstr((char *)buf, "$GPRMC");
            if (!rmc) rmc = strstr((char *)buf, "$GNRMC");
            if (rmc) {
                char *end = strchr(rmc, '\r');
                if (end) *end = '\0';
                snprintf(g_last_nmea, sizeof(g_last_nmea), "%s", rmc);
            }
        }
    }
}

static void modem_send_cmd(const char *cmd, uint32_t wait_ms) {
    uart_write_bytes(MODEM_UART_PORT, cmd, strlen(cmd));
    uart_write_bytes(MODEM_UART_PORT, "\r\n", 2);
    vTaskDelay(pdMS_TO_TICKS(wait_ms));
}

static void telemetry_task(void *arg) {
    char payload[384];
    char pub_cmd[64];
    int last_pwr = gpio_get_level(PWR_SENSE_PIN);

    modem_send_cmd("AT", 500);
    modem_send_cmd("ATE0", 500);
    modem_send_cmd("AT+CGDCONT=1,\"IP\",\"" SIM_APN "\"", 1000);
    modem_send_cmd("AT+CMQTTSTART", 2000);
    modem_send_cmd("AT+CMQTTACCQ=0,\"" MQTT_CLIENT_ID "\",0", 1000);
    modem_send_cmd("AT+CMQTTCONNECT=0,\"" MQTT_BROKER_URI "\",60,1", 3000);

    while (1) {
        read_adxl345();
        int pwr_ok = gpio_get_level(PWR_SENSE_PIN);

        if (last_pwr == 1 && pwr_ok == 0) {
            snprintf(payload, sizeof(payload),
                     "{\"event\":\"MAIN_POWER_CUT\",\"ups\":1,\"nmea\":\"%s\"}", g_last_nmea);
            snprintf(pub_cmd, sizeof(pub_cmd), "AT+CMQTTTOPIC=0,%d", (int)strlen(MQTT_TOPIC_ALERT));
            modem_send_cmd(pub_cmd, 200);
            modem_send_cmd(MQTT_TOPIC_ALERT, 200);
            snprintf(pub_cmd, sizeof(pub_cmd), "AT+CMQTTPAYLOAD=0,%d", (int)strlen(payload));
            modem_send_cmd(pub_cmd, 200);
            modem_send_cmd(payload, 200);
            modem_send_cmd("AT+CMQTTPUB=0,1,60", 1000);
        }
        last_pwr = pwr_ok;

        snprintf(payload, sizeof(payload),
                 "{\"pwr\":%d,\"v\":%.1f,\"soc\":%.0f,\"spd\":%.1f,\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,\"gps\":\"%s\"}",
                 pwr_ok, (double)g_batt_v, (double)g_soc, (double)g_speed_kmph,
                 (double)g_ax, (double)g_ay, (double)g_az, g_last_nmea);

        ESP_LOGI(TAG, "TELEMETRY: %s", payload);

        snprintf(pub_cmd, sizeof(pub_cmd), "AT+CMQTTTOPIC=0,%d", (int)strlen(MQTT_TOPIC_DATA));
        modem_send_cmd(pub_cmd, 200);
        modem_send_cmd(MQTT_TOPIC_DATA, 200);
        snprintf(pub_cmd, sizeof(pub_cmd), "AT+CMQTTPAYLOAD=0,%d", (int)strlen(payload));
        modem_send_cmd(pub_cmd, 200);
        modem_send_cmd(payload, 200);
        modem_send_cmd("AT+CMQTTPUB=0,1,60", 1000);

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
    xTaskCreate(telemetry_task, "telemetry_task", 4096, NULL, 3, NULL);
}