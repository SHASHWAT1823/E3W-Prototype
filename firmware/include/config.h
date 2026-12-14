#pragma once
#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/i2c_master.h"
//SN65HVD230
#define CAN_TX_PIN          GPIO_NUM_4
#define CAN_RX_PIN          GPIO_NUM_5
//ADXL345
#define I2C_SDA_PIN         GPIO_NUM_8
#define I2C_SCL_PIN         GPIO_NUM_9
#define ADXL345_I2C_ADDR    0x53
#define ADXL_INT1_PIN       GPIO_NUM_NC
//Power
#define PWR_SENSE_PIN       GPIO_NUM_NC  
//A7670C
#define MODEM_UART_PORT     UART_NUM_1
#define MODEM_TX_PIN        GPIO_NUM_1      
#define MODEM_RX_PIN        GPIO_NUM_0      
#define MODEM_BAUD_RATE     115200
//NEO-6M GPS
#define GPS_UART_PORT       UART_NUM_0
#define GPS_RX_PIN          GPIO_NUM_20     
#define GPS_TX_PIN          GPIO_NUM_21     
#define GPS_BAUD_RATE       9600
// --- Network & MQTT Config ---
#define SIM_APN             "jionet"
#define MQTT_BROKER_URI     "tcp://broker.hivemq.com:1883"
#define MQTT_CLIENT_ID      "e3w_tracker_01"
#define MQTT_TOPIC_DATA     "e3w/vehicle01/telemetry"
#define MQTT_TOPIC_ALERT    "e3w/vehicle01/alert"
#define TELEMETRY_PERIOD_MS 5000