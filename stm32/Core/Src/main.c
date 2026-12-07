/* USER CODE BEGIN Header */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "w5500.h"
#include "../../../shared/protocol.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
  W5500_RX_IDLE,
  W5500_RX_READ_INTERRUPT,
  W5500_RX_READ_SIZE,
  W5500_RX_READ_POINTER,
  W5500_RX_READ_DATA,
  W5500_RX_WRITE_POINTER,
  W5500_RX_ISSUE_RECV,
  W5500_RX_CLEAR_INTERRUPT
} W5500_RxState;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;
DMA_HandleTypeDef hdma_spi1_rx;
DMA_HandleTypeDef hdma_spi1_tx;

UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
static uint8_t w5500_dma_tx[W5500_DMA_FRAME_SIZE] __attribute__((aligned(32)));
static uint8_t w5500_dma_rx[W5500_DMA_FRAME_SIZE] __attribute__((aligned(32)));
static uint8_t w5500_rx_stage[SOCKET0_RX_BUFFER_SIZE];
static uint8_t tcp_rx_queue[TCP_RX_QUEUE_SIZE];
static volatile uint32_t tcp_rx_head;
static volatile uint32_t tcp_rx_tail;
static volatile bool w5500_dma_busy;
static volatile bool w5500_irq_pending;
static W5500_RxState w5500_rx_state;
static bool w5500_dma_is_read;
static uint8_t *w5500_dma_read_target;
static uint16_t w5500_dma_payload_length;
static uint8_t w5500_rx_interrupt_status;
static uint8_t w5500_rx_register_data[2];
static uint8_t w5500_rx_command_data[2];
static uint16_t w5500_rx_transfer_length;
static uint16_t w5500_rx_bytes_read;
static uint16_t w5500_rx_available;
static uint16_t w5500_rx_pointer;

static uint8_t tcp_frame[TCP_FRAME_CAPACITY];
static uint8_t last_tcp_rx_frame[TCP_FRAME_CAPACITY];
static uint8_t pico_i2c_tx_frame[TCP_FRAME_CAPACITY];
static uint8_t last_i2c_tx_frame[TCP_FRAME_CAPACITY];
static uint16_t tcp_frame_length;
static uint16_t tcp_frame_expected;
static uint16_t last_tcp_rx_length;
static uint16_t pico_i2c_tx_length;
static uint16_t pico_i2c_tx_address;
static uint16_t last_i2c_tx_length;
static uint16_t last_i2c_tx_address;
static uint16_t i2c_tx_inflight_length;
static uint32_t dac_followup_counter;
static uint8_t dac_followup_channel;
static uint8_t dac_i2c_attempts;
static volatile bool pico_i2c_tx_pending;
static volatile bool pico_i2c_tx_busy;
static volatile bool i2c_tx_inflight_is_dac;
static volatile uint32_t pico_i2c_tx_errors;
static volatile uint32_t pico_i2c_tx_completed;
static volatile uint32_t pico_i2c_event_irqs;
static volatile uint32_t pico_i2c_error_irqs;
static volatile uint32_t w5500_exti_count;
static volatile uint32_t w5500_rx_bytes_total;
static volatile uint32_t w5500_spi_errors;
static volatile uint32_t i2c_tx_bytes_total;
static uint32_t debug_reported_i2c_completed;
static uint32_t debug_reported_i2c_errors;
static uint32_t debug_reported_spi_errors;
static uint32_t debug_last_report_ms;
static uint32_t w5500_last_socket_check_ms;
static uint32_t debug_previous_tcp_rx_bytes;
static uint32_t debug_previous_i2c_tx_bytes;
static uint8_t w5500_socket_status;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_SPI1_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void w5500_read(uint8_t block, uint16_t address, uint8_t *data, uint16_t len) {
    if (len == 0) return;

    uint8_t tx[len + 3];
    uint8_t rx[len + 3];

    memset(tx, 0, sizeof(tx));
    memset(rx, 0, sizeof(rx));

    tx[0] = address >> 8;
    tx[1] = address & 0xFF;
    tx[2] = (block << 3); // Read, variable length

    HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_RESET);

    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(
        &hspi1,
        tx,
        rx,
        len + 3,
        1000
    );

    HAL_GPIO_WritePin(
        W5500_CS_GPIO_Port,
        W5500_CS_Pin,
        GPIO_PIN_SET
    );

    if (status == HAL_OK) {
        memcpy(data, &rx[3], len);
    }
}

static void w5500_write(uint8_t block, uint16_t address, const uint8_t *data, uint16_t len) {
	if (len == 0) return;

	uint8_t header[3] = {
		address >> 8,
		address & 0xFF,
		(block << 3) | 0x04
	};

	HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_RESET);

	HAL_SPI_Transmit(&hspi1, header, 3, 100);
	HAL_SPI_Transmit(&hspi1, data, len, 100);

	HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_SET);
}

static uint8_t w5500_read_socket_register(uint16_t address) {
    uint8_t value;
    w5500_read(SOCKET0_REG, address, &value, 1);
    return value;
}

static bool w5500_is_present(void) {
    uint8_t version;
    w5500_read(0, VERSIONR, &version, 1);
    return version == 0x04;
}

static bool wait_for_socket_command(void) {
    uint32_t deadline = HAL_GetTick() + 1000;

    while ((int32_t)(HAL_GetTick() - deadline) < 0) {
        if (w5500_read_socket_register(SN_CR) == 0) {
            return true;
        }
    }

    return false;
}

static bool reset_and_initialize_w5500(void) {
	HAL_GPIO_WritePin(W5500_RST_GPIO_Port, W5500_RST_Pin, GPIO_PIN_RESET);
	HAL_Delay(10);
	HAL_GPIO_WritePin(W5500_RST_GPIO_Port, W5500_RST_Pin, GPIO_PIN_SET);

    for (uint8_t attempt = 0; attempt < 100; attempt++) {
        if (w5500_is_present()) break;

        HAL_Delay(10);
    }

    if (!w5500_is_present()) return false;

    const uint8_t mac[6] = {0x02, 0x08, 0x08, 0x10, 0x00, 0x02};
    const uint8_t ip[4] = {192, 168, 9, 1};
    const uint8_t subnet[4] = {255, 255, 255, 0};
    const uint8_t gateway[4] = {0, 0, 0, 0};

    w5500_write(0, SHAR, mac, sizeof(mac));
    w5500_write(0, SIPR, ip, sizeof(ip));
    w5500_write(0, SUBR, subnet, sizeof(subnet));
    w5500_write(0, GAR, gateway, sizeof(gateway));

    return true;
}

static bool w5500_start_tcp_server(void) {
	uint8_t command = CMD_CLOSE;
	w5500_write(SOCKET0_REG, SN_CR, &command, 1);
	if (!wait_for_socket_command()) return false;

	uint8_t value = 0xFF;
	w5500_write(SOCKET0_REG, SN_IR, &value, 1);

	value = 0x01;
	w5500_write(SOCKET0_REG, SN_MR, &value, 1);

	uint8_t data[2] = {
		TCP_PORT >> 8,
		TCP_PORT & 0xFF
	};
	w5500_write(SOCKET0_REG, SN_PORT, data, 2);

	value = 0x02;
	w5500_write(SOCKET0_REG, SN_RXBUF_SIZE, &value, 1);
	w5500_write(SOCKET0_REG, SN_TXBUF_SIZE, &value, 1);

	value = INT_CON | INT_DISCON | INT_RECV | INT_TIMEOUT;
	w5500_write(SOCKET0_REG, SN_IMR, &value, 1);

	uint8_t socket_mask = 0x01;
	w5500_write(0, SIMR, &socket_mask, 1);

	command = CMD_OPEN;
	w5500_write(SOCKET0_REG, SN_CR, &command, 1);
	if (!wait_for_socket_command()) return false;

	if (w5500_read_socket_register(SN_SR) != SOCK_INIT) {
		return false;
	}

	command = CMD_LISTEN;
	w5500_write(SOCKET0_REG, SN_CR, &command, 1);
	if (!wait_for_socket_command()) return false;

	return w5500_read_socket_register(SN_SR) == SOCK_LISTEN;
}

static uint32_t w5500_dma_cache_length(uint16_t length) {
  return (length + 31U) & ~31U;
}

static bool w5500_dma_start(uint8_t block, uint16_t address, const uint8_t *data,
							uint16_t length, bool is_read,uint8_t *read_destination) {
  uint16_t frame_length = length + 3U;
  if (w5500_dma_busy || length == 0U ||
    length > W5500_DMA_MAX_PAYLOAD) {
    return false;
  }

  w5500_dma_tx[0] = address >> 8;
  w5500_dma_tx[1] = address & 0xFFU;
  w5500_dma_tx[2] = (uint8_t)((block << 3) | (is_read ? 0U : 0x04U));
  if (is_read) {
    memset(&w5500_dma_tx[3], 0, length);
  } else {
    memcpy(&w5500_dma_tx[3], data, length);
  }
  w5500_dma_read_target = read_destination;
  w5500_dma_payload_length = length;
  w5500_dma_is_read = is_read;

  uint32_t cache_length = w5500_dma_cache_length(frame_length);
  if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
    SCB_CleanDCache_by_Addr((uint32_t *)w5500_dma_tx,
                (int32_t)cache_length);
    SCB_InvalidateDCache_by_Addr((uint32_t *)w5500_dma_rx,
                   (int32_t)cache_length);
  }

  w5500_dma_busy = true;
  HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_RESET);
  if (HAL_SPI_TransmitReceive_DMA(&hspi1, w5500_dma_tx, w5500_dma_rx,
                  frame_length) != HAL_OK) {
    HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_SET);
    w5500_dma_busy = false;
    return false;
  }

  return true;
}

static bool w5500_dma_start_read(uint8_t block, uint16_t address, uint16_t length, uint8_t *destination) {
  return w5500_dma_start(block, address, NULL, length, true, destination);
}

static bool w5500_dma_start_write(uint8_t block, uint16_t address, const uint8_t *data, uint16_t length) {
  return w5500_dma_start(block, address, data, length, false, NULL);
}

static uint16_t tcp_rx_free(void) {
  uint32_t used = tcp_rx_head - tcp_rx_tail;
  return used >= TCP_RX_QUEUE_SIZE ? 0U : (uint16_t)(TCP_RX_QUEUE_SIZE - used);
}

static void w5500_rx_kick(void) {
  if (w5500_dma_busy) {
    w5500_irq_pending = true;
    return;
  }
  if (tcp_rx_free() == 0U) {
    w5500_irq_pending = true;
    return;
  }

  w5500_irq_pending = false;
  w5500_rx_state = W5500_RX_READ_INTERRUPT;
  if (!w5500_dma_start_read(SOCKET0_REG, SN_IR, 1U,
                &w5500_rx_interrupt_status)) {
    w5500_rx_state = W5500_RX_IDLE;
  }
}

uint16_t tcp_read(uint8_t *buffer, uint16_t length) {
  if (buffer == NULL || length == 0U) {
    return 0U;
  }

  uint32_t tail = tcp_rx_tail;
  uint32_t head = tcp_rx_head;
  uint32_t available = head - tail;
  uint16_t count = (uint16_t)(available < length ? available : length);
  uint16_t offset = (uint16_t)(tail & (TCP_RX_QUEUE_SIZE - 1U));
  uint16_t first_part = count;
  if (first_part > TCP_RX_QUEUE_SIZE - offset) {
    first_part = TCP_RX_QUEUE_SIZE - offset;
  }

  memcpy(buffer, &tcp_rx_queue[offset], first_part);
  if (count > first_part) {
    memcpy(&buffer[first_part], tcp_rx_queue, count - first_part);
  }
  __DMB();
  tcp_rx_tail = tail + count;

  if (count != 0U && (w5500_irq_pending ||
    HAL_GPIO_ReadPin(W5500_INT_GPIO_Port, W5500_INT_Pin) == GPIO_PIN_RESET)) {
    w5500_rx_kick();
  }

  return count;
}

static void w5500_rx_start_data_read(void) {
  uint16_t offset = w5500_rx_pointer & (SOCKET0_RX_BUFFER_SIZE - 1U);
  uint16_t bytes_to_end = SOCKET0_RX_BUFFER_SIZE - offset;
  uint16_t part_length = w5500_rx_transfer_length - w5500_rx_bytes_read;
  if (part_length > bytes_to_end) {
    part_length = bytes_to_end;
  }

  w5500_rx_state = W5500_RX_READ_DATA;
  if (!w5500_dma_start_read(SOCKET0_RX, offset, part_length,
                &w5500_rx_stage[w5500_rx_bytes_read])) {
    w5500_rx_state = W5500_RX_IDLE;
  }
}

static void w5500_rx_finish_data_read(void) {
  uint32_t head = tcp_rx_head;
  uint16_t offset = (uint16_t)(head & (TCP_RX_QUEUE_SIZE - 1U));
  uint16_t first_part = w5500_rx_transfer_length;
  if (first_part > TCP_RX_QUEUE_SIZE - offset) {
    first_part = TCP_RX_QUEUE_SIZE - offset;
  }
  memcpy(&tcp_rx_queue[offset], w5500_rx_stage, first_part);
  if (w5500_rx_transfer_length > first_part) {
    memcpy(tcp_rx_queue, &w5500_rx_stage[first_part],
         w5500_rx_transfer_length - first_part);
  }
  __DMB();
  tcp_rx_head = head + w5500_rx_transfer_length;
  w5500_rx_bytes_total += w5500_rx_transfer_length;

  uint16_t new_pointer = w5500_rx_pointer + w5500_dma_payload_length;
  w5500_rx_command_data[0] = new_pointer >> 8;
  w5500_rx_command_data[1] = new_pointer & 0xFFU;
  w5500_rx_state = W5500_RX_WRITE_POINTER;
  if (!w5500_dma_start_write(SOCKET0_REG, SN_RX_RD,
                 w5500_rx_command_data, 2U)) {
    w5500_rx_state = W5500_RX_IDLE;
  }
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) {
  if (hspi != &hspi1) {
    return;
  }

  HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_SET);
  if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
    SCB_InvalidateDCache_by_Addr((uint32_t *)w5500_dma_rx,
      (int32_t)w5500_dma_cache_length(w5500_dma_payload_length + 3U));
  }
  w5500_dma_busy = false;

  if (w5500_dma_is_read && w5500_dma_read_target != NULL) {
    memcpy(w5500_dma_read_target, &w5500_dma_rx[3],
         w5500_dma_payload_length);
  }

  switch (w5500_rx_state) {
  case W5500_RX_READ_INTERRUPT:
    if ((w5500_rx_interrupt_status & INT_RECV) != 0U) {
      w5500_rx_state = W5500_RX_READ_SIZE;
      if (!w5500_dma_start_read(SOCKET0_REG, SN_RX_RSR, 2U,
                    w5500_rx_register_data)) {
        w5500_rx_state = W5500_RX_IDLE;
      }
    } else if (w5500_rx_interrupt_status != 0U) {
      w5500_rx_state = W5500_RX_CLEAR_INTERRUPT;
      if (!w5500_dma_start_write(SOCKET0_REG, SN_IR,
                     &w5500_rx_interrupt_status, 1U)) {
        w5500_rx_state = W5500_RX_IDLE;
      }
    } else {
      w5500_rx_state = W5500_RX_IDLE;
    }
    break;

  case W5500_RX_READ_SIZE:
    w5500_rx_available = ((uint16_t)w5500_rx_register_data[0] << 8) |
               w5500_rx_register_data[1];
    if (w5500_rx_available == 0U) {
      w5500_rx_state = W5500_RX_CLEAR_INTERRUPT;
      if (!w5500_dma_start_write(SOCKET0_REG, SN_IR,
                     &w5500_rx_interrupt_status, 1U)) {
        w5500_rx_state = W5500_RX_IDLE;
      }
      break;
    }
    w5500_rx_transfer_length = w5500_rx_available;
    if (w5500_rx_transfer_length > tcp_rx_free()) {
      w5500_rx_transfer_length = tcp_rx_free();
    }
    if (w5500_rx_transfer_length > SOCKET0_RX_BUFFER_SIZE) {
      w5500_rx_transfer_length = SOCKET0_RX_BUFFER_SIZE;
    }
    if (w5500_rx_transfer_length == 0U) {
      w5500_rx_state = W5500_RX_IDLE;
      w5500_irq_pending = true;
      break;
    }
    w5500_rx_state = W5500_RX_READ_POINTER;
    if (!w5500_dma_start_read(SOCKET0_REG, SN_RX_RD, 2U,
                  w5500_rx_register_data)) {
      w5500_rx_state = W5500_RX_IDLE;
    }
    break;

  case W5500_RX_READ_POINTER:
    w5500_rx_pointer = ((uint16_t)w5500_rx_register_data[0] << 8) |
               w5500_rx_register_data[1];
    w5500_rx_bytes_read = 0U;
    w5500_rx_start_data_read();
    break;

  case W5500_RX_READ_DATA:
    w5500_rx_bytes_read += w5500_dma_payload_length;
    if (w5500_rx_bytes_read < w5500_rx_transfer_length) {
      w5500_rx_pointer += w5500_dma_payload_length;
      w5500_rx_start_data_read();
    } else {
      w5500_rx_finish_data_read();
    }
    break;

  case W5500_RX_WRITE_POINTER:
    w5500_rx_state = W5500_RX_ISSUE_RECV;
    w5500_rx_command_data[0] = CMD_RECV;
    if (!w5500_dma_start_write(SOCKET0_REG, SN_CR,
                   w5500_rx_command_data, 1U)) {
      w5500_rx_state = W5500_RX_IDLE;
    }
    break;

  case W5500_RX_ISSUE_RECV:
  case W5500_RX_CLEAR_INTERRUPT:
    w5500_rx_state = W5500_RX_IDLE;
    if (w5500_irq_pending ||
      HAL_GPIO_ReadPin(W5500_INT_GPIO_Port, W5500_INT_Pin) == GPIO_PIN_RESET) {
      w5500_rx_kick();
    }
    break;

  case W5500_RX_IDLE:
  default:
    break;
  }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi) {
  if (hspi == &hspi1) {
    w5500_spi_errors++;
    HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_SET);
    w5500_dma_busy = false;
    w5500_rx_state = W5500_RX_IDLE;
    w5500_irq_pending = true;
  }
}

static void process_tcp_byte(uint8_t byte) {
  if (tcp_frame_length == 0U) {
    if (byte == PICO_ROUTE_MAGIC_1 || byte == DAC_ROUTE_MAGIC_1) {
      tcp_frame[0] = byte;
      tcp_frame_length = 1U;
    }
    return;
  }

  if (tcp_frame_length == 1U) {
    bool pico_magic = tcp_frame[0] == PICO_ROUTE_MAGIC_1 &&
                      byte == PICO_ROUTE_MAGIC_2;
    bool dac_magic = tcp_frame[0] == DAC_ROUTE_MAGIC_1 &&
                     byte == DAC_ROUTE_MAGIC_2;
    if (pico_magic || dac_magic) {
      tcp_frame[1] = byte;
      tcp_frame_length = 2U;
    } else {
      tcp_frame_length = (byte == PICO_ROUTE_MAGIC_1 ||
                          byte == DAC_ROUTE_MAGIC_1) ? 1U : 0U;
      if (tcp_frame_length != 0U) {
        tcp_frame[0] = byte;
      }
    }
    return;
  }

  if (tcp_frame_length >= TCP_FRAME_CAPACITY) {
    tcp_frame_length = 0U;
    tcp_frame_expected = 0U;
    return;
  }

  tcp_frame[tcp_frame_length++] = byte;

  if (tcp_frame_length == HEADER_SIZE) {
    bool pico_route = tcp_frame[0] == PICO_ROUTE_MAGIC_1 &&
                      tcp_frame[1] == PICO_ROUTE_MAGIC_2;
    bool dac_route = tcp_frame[0] == DAC_ROUTE_MAGIC_1 &&
                     tcp_frame[1] == DAC_ROUTE_MAGIC_2;
    if ((!pico_route && !dac_route) || tcp_frame[2] != P_DATA) {
      tcp_frame_length = 0U;
      tcp_frame_expected = 0U;
      return;
    }

    uint8_t channel_id = tcp_frame[3];
    uint16_t payload_length = ((uint16_t)tcp_frame[4] << 8) | tcp_frame[5];
    if (payload_length > MAX_PAYLOAD_SIZE ||
      payload_length != COMMAND_PAYLOAD_SIZE ||
      (dac_route && (channel_id < 1U || channel_id > ANALOG_CHANNEL_COUNT)) ||
      (pico_route && channel_id != 0U)) {
      tcp_frame_length = 0U;
      tcp_frame_expected = 0U;
      return;
    }
    tcp_frame_expected = HEADER_SIZE + payload_length;
  }

  if (tcp_frame_expected != 0U && tcp_frame_length == tcp_frame_expected) {
    memcpy(last_tcp_rx_frame, tcp_frame, tcp_frame_length);
    last_tcp_rx_length = tcp_frame_length;
    bool dac_route = tcp_frame[0] == DAC_ROUTE_MAGIC_1 &&
                     tcp_frame[1] == DAC_ROUTE_MAGIC_2;
    bool command_payload_valid = true;
    for (uint16_t index = 0U; index < COMMAND_PAYLOAD_SIZE; index++) {
      if (tcp_frame[HEADER_SIZE + index] != COMMAND_PAYLOAD_BYTE) {
        command_payload_valid = false;
        break;
      }
    }
    if (!command_payload_valid) {
      printf("Rejected command: payload must be nine 0x09 bytes\r\n");
      tcp_frame_length = 0U;
      tcp_frame_expected = 0U;
      return;
    }
    if (dac_route) {
#if DAC_ROUTE_ENABLED
      uint8_t channel_id = tcp_frame[3];
      uint8_t channel = (uint8_t)(channel_id - 1U);
      dac_followup_channel = channel_id;
      dac_followup_counter = ((uint32_t)tcp_frame[6] << 24) |
                             ((uint32_t)tcp_frame[7] << 16) |
                             ((uint32_t)tcp_frame[8] << 8) |
                             tcp_frame[9];
      uint16_t code = MCP4728_DEFAULT_CODE;
      pico_i2c_tx_frame[0] = (uint8_t)(0x40U | (channel << 1));
      pico_i2c_tx_frame[1] = (uint8_t)(code >> 8);
      pico_i2c_tx_frame[2] = (uint8_t)code;
      pico_i2c_tx_length = 3U;
      pico_i2c_tx_address = MCP4728_I2C_ADDRESS;
      dac_i2c_attempts = 0U;
      #else
        printf("DE ED route disabled; DAC write ignored\r\n");
        tcp_frame_length = 0U;
        tcp_frame_expected = 0U;
        return;
      #endif
    } else {
      memcpy(pico_i2c_tx_frame, tcp_frame, tcp_frame_length);
      pico_i2c_tx_length = tcp_frame_length;
      pico_i2c_tx_address = PICO_I2C_ADDRESS;
      HAL_Delay(2);
    }
    pico_i2c_tx_pending = true;
    tcp_frame_length = 0U;
    tcp_frame_expected = 0U;
  }
}

static void start_pico_i2c_transfer(void) {
  if (!pico_i2c_tx_pending || pico_i2c_tx_busy) {
    return;
  }

  pico_i2c_tx_busy = true;
  i2c_tx_inflight_length = pico_i2c_tx_length;
  i2c_tx_inflight_is_dac = pico_i2c_tx_address == MCP4728_I2C_ADDRESS;
  HAL_StatusTypeDef status = HAL_I2C_Master_Transmit_IT(
      &hi2c1,
      (uint16_t)(pico_i2c_tx_address << 1),
      pico_i2c_tx_frame,
      pico_i2c_tx_length
  );

  if (status == HAL_OK) {
    pico_i2c_tx_pending = false;
    memcpy(last_i2c_tx_frame, pico_i2c_tx_frame, pico_i2c_tx_length);
    last_i2c_tx_length = pico_i2c_tx_length;
    last_i2c_tx_address = pico_i2c_tx_address;
  } else {
    pico_i2c_tx_busy = false;
    if (status != HAL_BUSY) {
      pico_i2c_tx_errors++;
      pico_i2c_tx_pending = false;
      printf("I2C TX start failed: status=%d error=0x%08lX\r\n",
             (int)status, (unsigned long)HAL_I2C_GetError(&hi2c1));
    }
  }
}

static void queue_pico_adc_trigger(uint32_t counter, uint8_t channel) {
  pico_i2c_tx_frame[0] = ADC_TRIGGER_MAGIC_1;
  pico_i2c_tx_frame[1] = ADC_TRIGGER_MAGIC_2;
  pico_i2c_tx_frame[2] = P_DATA;
  pico_i2c_tx_frame[3] = channel;
  pico_i2c_tx_frame[4] = (uint8_t)(COMMAND_PAYLOAD_SIZE >> 8);
  pico_i2c_tx_frame[5] = (uint8_t)COMMAND_PAYLOAD_SIZE;
  pico_i2c_tx_frame[6] = (uint8_t)(counter >> 24);
  pico_i2c_tx_frame[7] = (uint8_t)(counter >> 16);
  pico_i2c_tx_frame[8] = (uint8_t)(counter >> 8);
  pico_i2c_tx_frame[9] = (uint8_t)counter;
  memset(&pico_i2c_tx_frame[HEADER_SIZE], COMMAND_PAYLOAD_BYTE,
         COMMAND_PAYLOAD_SIZE);
  pico_i2c_tx_length = HEADER_SIZE + COMMAND_PAYLOAD_SIZE;
  pico_i2c_tx_address = PICO_I2C_ADDRESS;
  pico_i2c_tx_pending = true;
}

static void service_tcp_to_pico(void) {
  start_pico_i2c_transfer();
  if (pico_i2c_tx_busy || pico_i2c_tx_pending) {
    return;
  }

  uint8_t byte;
  while (tcp_read(&byte, 1U) == 1U) {
    process_tcp_byte(byte);
    if (pico_i2c_tx_pending) {
      start_pico_i2c_transfer();
      return;
    }
  }
}

static void service_w5500_socket(void) {
  uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - w5500_last_socket_check_ms) < 100U) {
    return;
  }
  w5500_last_socket_check_ms = now;

  if (w5500_dma_busy || w5500_rx_state != W5500_RX_IDLE ||
      w5500_irq_pending ||
      HAL_GPIO_ReadPin(W5500_INT_GPIO_Port, W5500_INT_Pin) == GPIO_PIN_RESET) {
    return;
  }

  uint8_t socket_status = w5500_read_socket_register(SN_SR);
  w5500_socket_status = socket_status;
  if (socket_status == SOCK_CLOSE_WAIT) {
    uint8_t command = CMD_DISCON;
    w5500_write(SOCKET0_REG, SN_CR, &command, 1U);
    if (!wait_for_socket_command()) {
      return;
    }
    command = CMD_CLOSE;
    w5500_write(SOCKET0_REG, SN_CR, &command, 1U);
    if (!wait_for_socket_command()) {
      return;
    }
    tcp_frame_length = 0U;
    tcp_frame_expected = 0U;
    if (!w5500_start_tcp_server()) {
      printf("W5500 relisten failed after client close\r\n");
    }
  } else if (socket_status == SOCK_CLOSED) {
    tcp_frame_length = 0U;
    tcp_frame_expected = 0U;
    if (!w5500_start_tcp_server()) {
      printf("W5500 socket closed; relisten retrying\r\n");
    }
  }
}

static void idle_until_work(void) {
  __disable_irq();
  bool no_tcp_data = tcp_rx_head == tcp_rx_tail;
  bool no_i2c_transfer = !pico_i2c_tx_pending && !pico_i2c_tx_busy;
  bool no_w5500_transfer = !w5500_dma_busy && !w5500_irq_pending;
  if (no_tcp_data && no_i2c_transfer && no_w5500_transfer) {
    __WFI();
  }
  __enable_irq();
}

static void debug_print_hex(const char *label, const uint8_t *data, uint16_t length) {
  printf("%s |", label);
  for (uint16_t index = 0U; index < length; index++) {
    printf(" %02X", (unsigned)data[index]);
  }
  printf("\r\n");
}

static void debug_report_status(void) {
  uint32_t now = HAL_GetTick();
  uint32_t elapsed_ms = now - debug_last_report_ms;
  if (elapsed_ms < 100U) {
    return;
  }
  debug_last_report_ms = now;

  uint32_t completed = pico_i2c_tx_completed;
  uint32_t i2c_errors = pico_i2c_tx_errors;
  uint32_t spi_errors = w5500_spi_errors;
  uint32_t tcp_rx_bytes = w5500_rx_bytes_total;
  uint32_t i2c_tx_bytes = i2c_tx_bytes_total;
  uint32_t tcp_kbps = (tcp_rx_bytes - debug_previous_tcp_rx_bytes) * 8U / elapsed_ms;
  uint32_t i2c_kbps = (i2c_tx_bytes - debug_previous_i2c_tx_bytes) * 8U / elapsed_ms;
  debug_previous_tcp_rx_bytes = tcp_rx_bytes;
  debug_previous_i2c_tx_bytes = i2c_tx_bytes;
  char *status;
  switch (w5500_socket_status) {
    case SOCK_INIT:
    	status = "INIT"; break;
    case SOCK_LISTEN:
    	status = "LISTENING"; break;
    case SOCK_ESTABLISHED:
    	status = "CONNECTED"; break;
    case SOCK_CLOSE_WAIT:
    	status = "CLOSE_WAIT"; break;
    case SOCK_CLOSED: default:
    	status = "CLOSED"; break;
    }
	printf("\033[2J\033[H"
		"STM32 SERVER 1\r\n"
		"==============================\r\n"
		"TCP RX: %lu.%06lu MB | %lu Kbps\r\n",
		(unsigned long)(tcp_rx_bytes / 1000000U),
		(unsigned long)(tcp_rx_bytes % 1000000U),
		(unsigned long)tcp_kbps);
 	debug_print_hex("TCP RX", last_tcp_rx_frame, last_tcp_rx_length);
	printf("\r\nI2C TX -> 0x%02X: %lu.%06lu MB | %lu Kbps\r\n",
		(unsigned)last_i2c_tx_address,
		(unsigned long)(i2c_tx_bytes / 1000000U),
		(unsigned long)(i2c_tx_bytes % 1000000U),
		(unsigned long)i2c_kbps);
	debug_print_hex("I2C TX", last_i2c_tx_frame, last_i2c_tx_length);
	printf("\r\nTCP SOCKET: %s\r\n"
		"==============================\r\n", status);
	fflush(stdout);

	debug_reported_i2c_completed = completed;
	debug_reported_i2c_errors = i2c_errors;
	debug_reported_spi_errors = spi_errors;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_SPI1_Init();
  MX_I2C1_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
	setvbuf(stdout, NULL, _IONBF, 0);
	printf("\r\n=== STM32 TCP/I2C DEBUG BOOT ===\r\n");
	printf("USART3 ready: 115200 8-N-1; I2C1 master target=0x%02X\r\n", (unsigned)PICO_I2C_ADDRESS);

	HAL_NVIC_SetPriority(I2C1_EV_IRQn, 5, 0);
	HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
	HAL_NVIC_SetPriority(I2C1_ER_IRQn, 5, 0);
	HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);

	while (!reset_and_initialize_w5500()) {
		printf("W5500 init failed; retrying\r\n");
		HAL_Delay(500);
	}
	printf("W5500 detected and network registers configured\r\n");

	if(!w5500_start_tcp_server()) {
		printf("W5500 TCP listen setup failed\r\n");
		Error_Handler();
	}
	w5500_socket_status = w5500_read_socket_register(SN_SR);
	printf("TCP server listening: 192.168.9.1:%u\r\n", TCP_PORT);
	w5500_rx_kick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while(1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	service_tcp_to_pico();
	service_w5500_socket();
	if (!w5500_dma_busy && w5500_rx_state == W5500_RX_IDLE &&
			(w5500_irq_pending || HAL_GPIO_ReadPin(W5500_INT_GPIO_Port, W5500_INT_Pin) == GPIO_PIN_RESET)) {
		w5500_rx_kick();
	}
	debug_report_status();
	idle_until_work();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /*AXI clock gating */
  RCC->CKGAENR = 0xE003FFFF;

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_DIRECT_SMPS_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = 64;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 8;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00602173;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */
  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */
  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 0x0;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  hspi1.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi1.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi1.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi1.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi1.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi1.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */
  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
  /* DMA1_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(W5500_RST_GPIO_Port, W5500_RST_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : W5500_INT_Pin */
  GPIO_InitStruct.Pin = W5500_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(W5500_INT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : W5500_CS_Pin */
  GPIO_InitStruct.Pin = W5500_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(W5500_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : W5500_RST_Pin */
  GPIO_InitStruct.Pin = W5500_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(W5500_RST_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(W5500_INT_EXTI_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(W5500_INT_EXTI_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
int __io_putchar(int character) {
  uint8_t byte = (uint8_t)character;
  (void)HAL_UART_Transmit(&huart3, &byte, 1U, HAL_MAX_DELAY);
  return character;
}

void I2C1_EV_IRQHandler(void) {
  pico_i2c_event_irqs++;
  HAL_I2C_EV_IRQHandler(&hi2c1);
}

void I2C1_ER_IRQHandler(void) {
  pico_i2c_error_irqs++;
  HAL_I2C_ER_IRQHandler(&hi2c1);
}

void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c) {
  if (hi2c == &hi2c1) {
    pico_i2c_tx_completed++;
    i2c_tx_bytes_total += i2c_tx_inflight_length;
    if (i2c_tx_inflight_is_dac) {
      dac_i2c_attempts = 0U;
      pico_i2c_tx_busy = false;
      queue_pico_adc_trigger(dac_followup_counter, dac_followup_channel);
    } else {
      pico_i2c_tx_busy = false;
    }
  }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c) {
  if (hi2c == &hi2c1) {
    pico_i2c_tx_busy = false;
    pico_i2c_tx_errors++;
    if (i2c_tx_inflight_is_dac &&
        dac_i2c_attempts + 1U < MCP4728_I2C_MAX_ATTEMPTS) {
      dac_i2c_attempts++;
      pico_i2c_tx_pending = true;
      printf("MCP4728 write failed; retry %u/%u\r\n",
             (unsigned)(dac_i2c_attempts + 1U),
             (unsigned)MCP4728_I2C_MAX_ATTEMPTS);
    } else if (i2c_tx_inflight_is_dac) {
      dac_i2c_attempts = 0U;
      printf("MCP4728 write failed after %u attempts; channel not advanced\r\n",
             (unsigned)MCP4728_I2C_MAX_ATTEMPTS);
    }
  }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin == W5500_INT_Pin) {
    w5500_exti_count++;
  w5500_irq_pending = true;
    }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
