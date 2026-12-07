#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "hardware/adc.h"
#include "hardware/i2c.h"
#include "hardware/uart.h"
#include "pico/cyw43_arch.h"
#include "pico/i2c_slave.h"
#include "pico/stdio.h"

#include "../shared/protocol.h"
#include "pico2w.h"

#define HEARTBEAT_INTERVAL_MS 2000U
#define LED_PULSE_MS 100U
#define STATUS_INTERVAL_MS 100U
#define I2C_FRAME_CAPACITY (HEADER_SIZE + MAX_PAYLOAD_SIZE)

static uint16_t adc_values[ANALOG_CHANNEL_COUNT];
static uint32_t uart_tx_bytes;
static uint32_t previous_uart_tx_bytes;
static uint32_t previous_status_ms;
static uint32_t previous_i2c_rx_bytes;
static uint32_t previous_adc_rx_bytes;
static uint8_t i2c_rx_frame[I2C_FRAME_CAPACITY];
static uint16_t i2c_rx_length;
static bool i2c_rx_overflow;
static uint8_t last_uart_tx_packet[HEADER_SIZE + MAX_PAYLOAD_SIZE];
static uint16_t last_uart_tx_length;
static volatile uint32_t stm_frames_received;
static volatile bool adc_reply_pending;
static volatile uint8_t adc_reply_channel;
static volatile uint32_t adc_reply_counter;
static volatile uint8_t stm_last_magic_1;
static volatile uint8_t stm_last_magic_2;
static volatile uint8_t stm_last_id;
static volatile uint16_t stm_last_payload_length;
static volatile uint32_t stm_last_counter;
static volatile uint16_t stm_last_frame_length;
static volatile uint8_t stm_last_frame[I2C_FRAME_CAPACITY];
static uint32_t i2c_rx_bytes;
static uint32_t adc_rx_bytes;
static uint8_t adc_last_frames[ANALOG_CHANNEL_COUNT][HEADER_SIZE + ADC_SAMPLE_PAYLOAD_SIZE];
static uint16_t adc_last_frame_lengths[ANALOG_CHANNEL_COUNT];

static void drain_i2c_rx(i2c_inst_t *i2c) {
	while (i2c_get_read_available(i2c) > 0) {
		uint8_t byte = i2c_read_byte_raw(i2c);
		i2c_rx_bytes++;
		if (i2c_rx_length < I2C_FRAME_CAPACITY) {
			i2c_rx_frame[i2c_rx_length++] = byte;
		}
		else i2c_rx_overflow = true;
	}
}

static void i2c_slave_handler(i2c_inst_t *i2c, i2c_slave_event_t event) {
	if (event == I2C_SLAVE_REQUEST) {
		i2c_write_byte_raw(i2c, 0U);
	}
	else if (event == I2C_SLAVE_RECEIVE) {
		drain_i2c_rx(i2c);
	}
	else if (event == I2C_SLAVE_FINISH) {
		drain_i2c_rx(i2c);

		uint16_t payload_length = i2c_rx_length >= HEADER_SIZE ?
			(uint16_t)(((uint16_t)i2c_rx_frame[4] << 8) |
			           i2c_rx_frame[5]) : (uint16_t)0U;
		if (!i2c_rx_overflow && i2c_rx_length >= HEADER_SIZE &&
			i2c_rx_frame[0] == PICO_ROUTE_MAGIC_1 &&
			i2c_rx_frame[1] == PICO_ROUTE_MAGIC_2 &&
			i2c_rx_frame[2] == P_DATA && i2c_rx_frame[3] == 0U &&
			payload_length == COMMAND_PAYLOAD_SIZE &&
			i2c_rx_length == HEADER_SIZE + payload_length) {
			bool payload_valid = true;
			for (uint16_t index = 0U; index < payload_length; index++) {
				if (i2c_rx_frame[HEADER_SIZE + index] != COMMAND_PAYLOAD_BYTE) {
					payload_valid = false;
					break;
				}
			}
			if (payload_valid) {
			for (uint16_t index = 0U; index < i2c_rx_length; index++) {
				last_uart_tx_packet[index] = i2c_rx_frame[index];
			}

			last_uart_tx_length = i2c_rx_length;
			uart_write_blocking(PICO_UART_ID, i2c_rx_frame, i2c_rx_length);
			uart_tx_bytes += i2c_rx_length;
			}
		}

		if (!i2c_rx_overflow) {
			if (i2c_rx_length >= HEADER_SIZE &&i2c_rx_frame[0] == PICO_ROUTE_MAGIC_1
				&& i2c_rx_frame[1] == PICO_ROUTE_MAGIC_2 && i2c_rx_frame[2] == P_DATA
			) {
				stm_last_frame_length = i2c_rx_length;
				for (uint16_t index = 0; index < i2c_rx_length; index++) {
					stm_last_frame[index] = i2c_rx_frame[index];
				}
			}
		}
		if (!i2c_rx_overflow && i2c_rx_length >= HEADER_SIZE) {
			uint16_t payload_length = ((uint16_t)i2c_rx_frame[4] << 8) | i2c_rx_frame[5];
			if (i2c_rx_frame[0] == ADC_TRIGGER_MAGIC_1 &&
				i2c_rx_frame[1] == ADC_TRIGGER_MAGIC_2 &&
				i2c_rx_frame[2] == P_DATA &&
				i2c_rx_frame[3] >= 1U &&
				i2c_rx_frame[3] <= ANALOG_CHANNEL_COUNT &&
				payload_length == COMMAND_PAYLOAD_SIZE &&
				i2c_rx_length == HEADER_SIZE + payload_length
			) {
				adc_reply_pending = true;
				adc_reply_channel = i2c_rx_frame[3];
				adc_reply_counter = ((uint32_t)i2c_rx_frame[6] << 24) |
					((uint32_t)i2c_rx_frame[7] << 16) |
					((uint32_t)i2c_rx_frame[8] << 8) |
				(uint32_t)i2c_rx_frame[9];
			}
		}

		if (!i2c_rx_overflow && i2c_rx_length >= HEADER_SIZE && i2c_rx_frame[0] == PICO_ROUTE_MAGIC_1
			&& i2c_rx_frame[1] == PICO_ROUTE_MAGIC_2 &&  i2c_rx_frame[2] == P_DATA
		) {
			stm_last_magic_1 = i2c_rx_frame[0];
			stm_last_magic_2 = i2c_rx_frame[1];
			stm_last_id = i2c_rx_frame[2];
			stm_last_payload_length = ((uint16_t)i2c_rx_frame[4] << 8) | i2c_rx_frame[5];
			stm_last_counter = ((uint32_t)i2c_rx_frame[6] << 24) |
				((uint32_t)i2c_rx_frame[7] << 16) |
				((uint32_t)i2c_rx_frame[8] << 8) | i2c_rx_frame[9];
			stm_frames_received++;
		}
		i2c_rx_length = 0;
		i2c_rx_overflow = false;
	}
}

static void send_adc_sample(uint32_t counter, uint8_t channel_id) {
	static const uint8_t adc_inputs[ANALOG_CHANNEL_COUNT] = {0U, 1U, 2U};
	uint8_t frame[HEADER_SIZE + ADC_SAMPLE_PAYLOAD_SIZE] = {
		DAC_ROUTE_MAGIC_1,
		DAC_ROUTE_MAGIC_2,
		P_DATA,
		channel_id,
		0,
		ADC_SAMPLE_PAYLOAD_SIZE,
		0, 0, 0, 0
	};

	frame[6] = (uint8_t)(counter >> 24);
	frame[7] = (uint8_t)(counter >> 16);
	frame[8] = (uint8_t)(counter >> 8);
	frame[9] = (uint8_t)counter;

	uint8_t channel = (uint8_t)(channel_id - 1U);
	adc_select_input(adc_inputs[channel]);
	sleep_us(10U);
	adc_values[channel] = adc_read();
	adc_rx_bytes += 3U;
	frame[HEADER_SIZE] = (uint8_t)(adc_values[channel] >> 8);
	frame[HEADER_SIZE + 1U] = (uint8_t)adc_values[channel];

	adc_last_frame_lengths[channel] = sizeof(frame);
	for (uint16_t index = 0U; index < sizeof(frame); index++) {
		adc_last_frames[channel][index] = frame[index];
	}
	for (uint16_t index = 0U; index < sizeof(frame); index++) {
		last_uart_tx_packet[index] = frame[index];
	}
	last_uart_tx_length = sizeof(frame);
	uart_write_blocking(PICO_UART_ID, frame, sizeof(frame));
	uart_tx_bytes += sizeof(frame);
}

static void send_uart_heartbeat(void) {
	const uint8_t heartbeat[HEADER_SIZE] = {
		MAGIC_BYTE_1,
		MAGIC_BYTE_2,
		P_UART_HEARTBEAT,
		0,
		0, 0,
		0, 0, 0, 0
	};
	uart_write_blocking(PICO_UART_ID, heartbeat, sizeof(heartbeat));
}

static void print_hex_packet(const char *label, const volatile uint8_t *packet, uint16_t length) {
	printf("%s |", label);
    for (uint16_t index = 0; index < length; index++) printf(" %02X", (unsigned)packet[index]);
	printf("\r\n");
}

static void print_status(uint32_t now) {
    uint32_t elapsed_ms = now - previous_status_ms;
    if (elapsed_ms == 0U) elapsed_ms = 1U;

    uint32_t i2c_delta = i2c_rx_bytes - previous_i2c_rx_bytes;
    uint32_t adc_delta = adc_rx_bytes - previous_adc_rx_bytes;
    uint32_t uart_delta = uart_tx_bytes - previous_uart_tx_bytes;

    uint32_t i2c_kbps = i2c_delta * 8U / elapsed_ms;
    uint32_t adc_kbps = adc_delta * 8U / elapsed_ms;
    uint32_t uart_kbps = uart_delta * 8U / elapsed_ms;

    previous_status_ms = now;
    previous_i2c_rx_bytes = i2c_rx_bytes;
    previous_adc_rx_bytes = adc_rx_bytes;
    previous_uart_tx_bytes = uart_tx_bytes;

	printf("\033[2J\033[H"
		"PICO2W BRIDGE\r\n"
		"==============================\r\n"
		"I2C RX:  %lu.%06lu MB | %lu Kbps\r\n"
		"ADC RX:  %lu.%06lu MB | %lu Kbps\r\n"
		"UART TX: %lu.%06lu MB | %lu Kbps\r\n",
		(unsigned long)(i2c_rx_bytes / 1000000U),
		(unsigned long)(i2c_rx_bytes % 1000000U),
		(unsigned long)i2c_kbps,
		(unsigned long)(adc_rx_bytes / 1000000U),
		(unsigned long)(adc_rx_bytes % 1000000U),
		(unsigned long)adc_kbps,
		(unsigned long)(uart_tx_bytes / 1000000U),
		(unsigned long)(uart_tx_bytes % 1000000U),
		(unsigned long)uart_kbps);

    uint16_t stm_length = stm_last_frame_length;
    if (stm_length > I2C_FRAME_CAPACITY) {
        stm_length = 0U;
    }

    print_hex_packet("\r\nSTM ", stm_last_frame, stm_length);
    print_hex_packet("VA  ", adc_last_frames[0], adc_last_frame_lengths[0]);
    print_hex_packet("VB  ", adc_last_frames[1], adc_last_frame_lengths[1]);
    print_hex_packet("VC  ", adc_last_frames[2], adc_last_frame_lengths[2]);

	print_hex_packet("UART", last_uart_tx_packet, last_uart_tx_length);

	printf("\r\nI2C frames: %lu | ADC bytes: %lu\r\n"
		"UART: ACTIVE (CP2102)\r\n"
		"==============================\r\n",
		(unsigned long)stm_frames_received,
		(unsigned long)adc_rx_bytes);
	fflush(stdout);
}

int main(void) {
	stdio_init_all();
    sleep_ms(5000);

	if (cyw43_arch_init() != 0) return 1;

	cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 0);

	uart_init(PICO_UART_ID, PICO_UART_BAUDRATE);
	gpio_set_function(PICO_UART_TX_PIN, GPIO_FUNC_UART);
	gpio_set_function(PICO_UART_RX_PIN, GPIO_FUNC_UART);

	i2c_init(PICO_I2C_PORT, PICO_I2C_BAUDRATE);
	gpio_set_function(PICO_I2C_SDA_PIN, GPIO_FUNC_I2C);
	gpio_set_function(PICO_I2C_SCL_PIN, GPIO_FUNC_I2C);
	gpio_pull_up(PICO_I2C_SDA_PIN);
	gpio_pull_up(PICO_I2C_SCL_PIN);
	i2c_slave_init(PICO_I2C_PORT, PICO_I2C_ADDRESS, i2c_slave_handler);

	adc_init();
	adc_gpio_init(PICO_ADC_GPIO_A);
	adc_gpio_init(PICO_ADC_GPIO_B);
	adc_gpio_init(PICO_ADC_GPIO_C);

	uint32_t last_heartbeat = to_ms_since_boot(get_absolute_time());
	previous_status_ms = last_heartbeat;
	uint32_t led_off_at = 0;

	while (true) {
		uint32_t now = to_ms_since_boot(get_absolute_time());

		if ((uint32_t)(now - last_heartbeat) >= HEARTBEAT_INTERVAL_MS) {
			send_uart_heartbeat();
			last_heartbeat = now;
			cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);
			led_off_at = now + LED_PULSE_MS;
		}
		if (led_off_at != 0U && (int32_t)(now - led_off_at) >= 0) {
			cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 0);
			led_off_at = 0;
		}

		if (adc_reply_pending) {
			adc_reply_pending = false;
			send_adc_sample(adc_reply_counter, adc_reply_channel);
		}

		if ((uint32_t)(now - previous_status_ms) >= STATUS_INTERVAL_MS) {
			print_status(now);
		}

		tight_loop_contents();
	}
}
