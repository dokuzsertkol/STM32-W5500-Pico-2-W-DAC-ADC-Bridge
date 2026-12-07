#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>

#define MAX_PAYLOAD_SIZE 1024
#define HEADER_SIZE sizeof(Header)

#define MAGIC_SIZE 2
#define MAGIC_BYTE_1 0xFA
#define MAGIC_BYTE_2 0xCE
#define PICO_ROUTE_MAGIC_1 0xDA
#define PICO_ROUTE_MAGIC_2 0x7A
#define DAC_ROUTE_MAGIC_1 0xDE
#define DAC_ROUTE_MAGIC_2 0xED
#define ADC_TRIGGER_MAGIC_1 0xAC
#define ADC_TRIGGER_MAGIC_2 0x51
#define ANALOG_CHANNEL_COUNT 3U
#define ANALOG_SAMPLE_BYTES 2U
#define COMMAND_PAYLOAD_SIZE 9U
#define COMMAND_PAYLOAD_BYTE 0x09U
#define ADC_SAMPLE_PAYLOAD_SIZE ANALOG_SAMPLE_BYTES
#define DAC_ROUTE_ENABLED 1U

typedef enum {
    P_DATA = 0,
    P_UART_HEARTBEAT,
} PacketID;

typedef struct __attribute__((packed)) {
    uint8_t magic[MAGIC_SIZE];
    uint8_t id;
    uint8_t channel_id;
    uint16_t payload_size;
    uint32_t counter;
} Header;


typedef struct __attribute__((packed)) {
    Header header;
    uint8_t payload[MAX_PAYLOAD_SIZE];
} Packet;

#endif