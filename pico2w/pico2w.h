#ifndef PICO2W_H
#define PICO2W_H

#include "hardware/uart.h"
#include "hardware/i2c.h"

#define PICO_I2C_PORT i2c0
#define PICO_I2C_ADDRESS 0x42U
#define PICO_I2C_BAUDRATE 400000U
#define PICO_I2C_SDA_PIN 4U
#define PICO_I2C_SCL_PIN 5U
#define PICO_ADC_GPIO_A 26U
#define PICO_ADC_GPIO_B 27U
#define PICO_ADC_GPIO_C 28U
#define PICO_ADC_INTERVAL_MS 20U

#define PICO_UART_ID uart0
#define PICO_UART_BAUDRATE 115200U
#define PICO_UART_TX_PIN 0U
#define PICO_UART_RX_PIN 1U

#endif