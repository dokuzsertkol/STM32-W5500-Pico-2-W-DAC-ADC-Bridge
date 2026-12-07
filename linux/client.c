#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>

#include "../shared/protocol.h"
#include "client.h"

static uint8_t last_tcp_tx_packet[HEADER_SIZE + MAX_PAYLOAD_SIZE];
static uint16_t last_tcp_tx_length;
static uint8_t last_uart_rx_packet[HEADER_SIZE + MAX_PAYLOAD_SIZE];
static uint16_t last_uart_rx_length;
static uint8_t client_cycle_step;

static double get_time_seconds(void){
	struct timespec timestamp;
	clock_gettime(CLOCK_MONOTONIC, &timestamp);
	return (double)timestamp.tv_sec + (double)timestamp.tv_nsec / 1e9;
}

static void print_hex_bytes(const char *label, const uint8_t *bytes, uint16_t length) {
    printf("%s |", label);
    for (uint16_t index = 0; index < length; index++) printf(" %02X", (unsigned)bytes[index]);
    putchar('\n');
}

static void print_stats(Stats *stats, bool tcp_connected, bool uart_connected, bool force) {
	double now = get_time_seconds();
	double elapsed = now - stats->last_stats_time;

	if (!force && elapsed < 0.25) return;

	if (elapsed > 0.0) {
		uint64_t tcp_interval = stats->tcp_sent_bytes - stats->previous_tcp_bytes;
		uint64_t uart_interval = stats->uart_received_bytes - stats->previous_uart_bytes;
		stats->tcp_sent_kbps = tcp_interval * 8.0 / elapsed / 1000.0;
		stats->uart_received_kbps = uart_interval * 8.0 / elapsed / 1000.0;
	}

	stats->previous_tcp_bytes = stats->tcp_sent_bytes;
	stats->previous_uart_bytes = stats->uart_received_bytes;
	stats->last_stats_time = now;

	printf("\033[2J\033[H"
		"LINUX CLIENT\n"
		"==============================\n"
		"TCP TX:  %.3f MB | %.3f Kbps\n",
		stats->tcp_sent_bytes / 1000000.0,
		stats->tcp_sent_kbps
	);

	print_hex_bytes("TCP TX", last_tcp_tx_packet, last_tcp_tx_length);

	printf("\nUART RX: %.3f MB | %.3f Kbps\n", stats->uart_received_bytes / 1000000.0, stats->uart_received_kbps);

	print_hex_bytes("UART RX", last_uart_rx_packet, last_uart_rx_length);

	printf("\nTCP:  %s\n"
		"UART: %s\n"
		"==============================\n",
		tcp_connected ? "CONNECTED" : "DISCONNECTED",
		uart_connected ? "CONNECTED" : "DISCONNECTED"
	);
	fflush(stdout);
}

static bool tcp_is_connected(int socket_fd) {
	if (socket_fd < 0) return false;

	int socket_error = 0;
	socklen_t error_length = sizeof(socket_error);
	if (getsockopt(socket_fd, SOL_SOCKET, SO_ERROR, &socket_error, &error_length) < 0) {
		return false;
	}
	if (socket_error != 0) {
		errno = socket_error;
		return false;
	}

	struct pollfd descriptor = {
		.fd = socket_fd,
		.events = POLLIN,
		.revents = 0
	};
	int poll_result = poll(&descriptor, 1, 0);
	if (poll_result < 0) {
		return errno == EINTR;
	}
	if (poll_result == 0) {
		return true;
	}

	if (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) {
		uint8_t byte;
		ssize_t result = recv(socket_fd, &byte, 1, MSG_PEEK | MSG_DONTWAIT);
		return result > 0;
	}
	if (descriptor.revents & POLLIN) {
		uint8_t byte;
		ssize_t result = recv(socket_fd, &byte, 1, MSG_PEEK | MSG_DONTWAIT);
		if (result == 0) {
			return false;
		}
		if (result < 0) {
			return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
		}
	}
	return true;
}

static int open_serial(void) {
	int fd = open(SERIAL_DEVICE, O_RDONLY | O_NOCTTY | O_NONBLOCK);
	if (fd < 0) {
		return -1;
	}

	struct termios tty;
	if (tcgetattr(fd, &tty) < 0) {
		close(fd);
		return -1;
	}
	cfmakeraw(&tty);
	cfsetispeed(&tty, SERIAL_BAUDRATE);
	cfsetospeed(&tty, SERIAL_BAUDRATE);
	tty.c_cflag &= ~(PARENB | CSTOPB | CSIZE);
	tty.c_cflag |= CS8 | CLOCAL | CREAD;
	tty.c_cc[VMIN] = 0;
	tty.c_cc[VTIME] = 0;

	if (tcsetattr(fd, TCSANOW, &tty) < 0) {
		close(fd);
		return -1;
	}
	return fd;
}

static bool read_uart_bytes(int *fd, uint8_t *buffer, size_t length, bool *uart_connected, double *last_heartbeat, 
							Stats *stats, int socket_fd, bool *tcp_connected) {
	size_t received = 0;
	while (received < length) {
		if (!tcp_is_connected(socket_fd)) {
			*tcp_connected = false;
			print_stats(stats, false, *uart_connected, true);
			return false;
		}

		struct pollfd descriptor = {
			.fd = *fd,
			.events = POLLIN,
			.revents = 0
		};
		int result = poll(&descriptor, 1, SERIAL_TIMEOUT);
		if (result < 0) {
			if (errno == EINTR) {
				continue;
			}
			close(*fd);
			*fd = -1;
			*uart_connected = false;
			return false;
		}
		if (result == 0) {
			if (*uart_connected && (get_time_seconds() - *last_heartbeat) * 1000.0 >= UART_HEARTBEAT_TIMEOUT_MS) {
				*uart_connected = false;
			}
			print_stats(stats, *tcp_connected, *uart_connected, false);
			continue;
		}
		if (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) {
			close(*fd);
			*fd = -1;
			*uart_connected = false;
			return false;
		}
		if (descriptor.revents & POLLIN) {
			ssize_t count = read(*fd, buffer + received, length - received);
			if (count > 0) {
				received += (size_t)count;
			}
			else if (count < 0 && errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) {
				close(*fd);
				*fd = -1;
				*uart_connected = false;
				return false;
			}
		}
	}
	return true;
}

static bool read_uart_header(int *fd, Header *header, bool *uart_connected, double *last_heartbeat,
							Stats *stats, int socket_fd, bool *tcp_connected) {
	uint8_t byte;
	uint8_t previous_magic = 0;
	while (true) {
		if (!read_uart_bytes(fd, &byte, 1, uart_connected, last_heartbeat, stats, socket_fd, tcp_connected)) {
			return false;
		}

		if ((previous_magic == MAGIC_BYTE_1 && byte == MAGIC_BYTE_2) ||
			(previous_magic == PICO_ROUTE_MAGIC_1 && byte == PICO_ROUTE_MAGIC_2) ||
			(previous_magic == DAC_ROUTE_MAGIC_1 && byte == DAC_ROUTE_MAGIC_2)) {
			uint8_t *header_bytes = (uint8_t *)header;
			header_bytes[0] = previous_magic;
			header_bytes[1] = byte;
			return read_uart_bytes(
				fd, header_bytes + MAGIC_SIZE, HEADER_SIZE - MAGIC_SIZE,
				uart_connected, last_heartbeat, stats, socket_fd, tcp_connected
			);
		}
		previous_magic = (byte == MAGIC_BYTE_1 || byte == PICO_ROUTE_MAGIC_1 ||
						  byte == DAC_ROUTE_MAGIC_1) ? byte : 0U;
	}
}

static bool send_packet(int socket_fd, Packet *packet, uint16_t packet_size) {
	if (packet_size < HEADER_SIZE || packet_size > sizeof(*packet)) {
		errno = EMSGSIZE;
		return false;
	}

	uint8_t *base = (uint8_t *)packet;
	last_tcp_tx_length = packet_size;
	memcpy(last_tcp_tx_packet, base, packet_size);

	size_t sent_total = 0;
	while (sent_total < packet_size) {
		ssize_t sent = send(socket_fd, base + sent_total, packet_size - sent_total, MSG_NOSIGNAL);
		if (sent > 0) {
			sent_total += (size_t)sent;
		}
		else if (sent < 0 && errno == EINTR) {
			continue;
		}
		else return false;
	}
	return true;
}

static bool send_cycle_command(int socket_fd, uint32_t counter, uint8_t cycle_step) {
	Packet packet = {
		.header = {
			.magic = { DAC_ROUTE_MAGIC_1, DAC_ROUTE_MAGIC_2 },
			.id = P_DATA,
			.channel_id = 1, // cycle_step,
			.payload_size = htons(COMMAND_PAYLOAD_SIZE),
			.counter = 0 // htonl(counter)
		}
	};

	if (cycle_step != 0U) {
		// packet.header.magic[0] = DAC_ROUTE_MAGIC_1;
		// packet.header.magic[1] = DAC_ROUTE_MAGIC_2;
	}
	memset(packet.payload, COMMAND_PAYLOAD_BYTE, COMMAND_PAYLOAD_SIZE);
	client_cycle_step = cycle_step;
	return send_packet(socket_fd, &packet, HEADER_SIZE + COMMAND_PAYLOAD_SIZE);
}

static int connect_to_server(void) {
	while (true) {
		int socket_fd = socket(AF_INET, SOCK_STREAM, 0);
		if (socket_fd < 0) {
			perror("socket");
			sleep(RECONNECT_DELAY);
			continue;
		}

		struct sockaddr_in server_address = {
			.sin_family = AF_INET,
			.sin_port = htons(SERVER_PORT)
		};
		if (inet_pton(AF_INET, SERVER_IP, &server_address.sin_addr) != 1) {
			fprintf(stderr, "Invalid server address: %s\n", SERVER_IP);
			close(socket_fd);
			return -1;
		}

		int enabled = 1;
		setsockopt(socket_fd, SOL_SOCKET, SO_KEEPALIVE, &enabled, sizeof(enabled));
		int keepalive_time = 2;
		setsockopt(socket_fd, IPPROTO_TCP, TCP_KEEPIDLE, &keepalive_time, sizeof(keepalive_time));
		int keepalive_interval = 1;
		setsockopt(socket_fd, IPPROTO_TCP, TCP_KEEPINTVL, &keepalive_interval, sizeof(keepalive_interval));
		int keepalive_probes = 3;
		setsockopt(socket_fd, IPPROTO_TCP, TCP_KEEPCNT, &keepalive_probes, sizeof(keepalive_probes));

		struct timeval send_timeout = {
			.tv_sec = TCP_CONNECT_TIMEOUT_MS / 1000,
			.tv_usec = (TCP_CONNECT_TIMEOUT_MS % 1000) * 1000
		};
		setsockopt(socket_fd, SOL_SOCKET, SO_SNDTIMEO, &send_timeout, sizeof(send_timeout));

		int original_flags = fcntl(socket_fd, F_GETFL, 0);
		if (original_flags < 0 ||
			fcntl(socket_fd, F_SETFL, original_flags | O_NONBLOCK) < 0) {
			perror("fcntl");
			close(socket_fd);
			sleep(RECONNECT_DELAY);
			continue;
		}

		int result = connect(socket_fd, (struct sockaddr *)&server_address, sizeof(server_address));
		if (result < 0 && errno != EINPROGRESS) {
			perror("connect");
			close(socket_fd);
			sleep(RECONNECT_DELAY);
			continue;
		}
		if (result < 0) {
			struct pollfd descriptor = {
				.fd = socket_fd,
				.events = POLLOUT,
				.revents = 0
			};
			result = poll(&descriptor, 1, TCP_CONNECT_TIMEOUT_MS);

			int socket_error = 0;
			socklen_t error_length = sizeof(socket_error);
			if (result <= 0 || !(descriptor.revents & POLLOUT) ||
				getsockopt(socket_fd, SOL_SOCKET, SO_ERROR, &socket_error, &error_length) < 0
				|| socket_error != 0
			) {
				errno = result == 0 ? ETIMEDOUT : (socket_error != 0 ? socket_error : errno);
				perror("connect");
				close(socket_fd);
				sleep(RECONNECT_DELAY);
				continue;
			}
		}

		if (fcntl(socket_fd, F_SETFL, original_flags) < 0) {
			perror("fcntl");
			close(socket_fd);
			sleep(RECONNECT_DELAY);
			continue;
		}
		return socket_fd;
	}
}

static bool reconnect_tcp(int *socket_fd, Stats *stats, bool *tcp_connected, uint32_t counter) {
	shutdown(*socket_fd, SHUT_RDWR);
	close(*socket_fd);

	*socket_fd = connect_to_server();
	if (*socket_fd < 0 ||
		!send_cycle_command(*socket_fd, counter, 0U)) {
		*tcp_connected = false;
		fprintf(stderr, "TCP send failed after reconnect.\n");
		return false;
	}

	*tcp_connected = true;
	client_cycle_step = 0U;

	stats->tcp_sent_bytes += HEADER_SIZE + COMMAND_PAYLOAD_SIZE;
	stats->packets_sent++;
	stats->awaiting_counter = counter;
	stats->awaiting_response = true;
	stats->timeout_reported = false;
	stats->last_packet_received_time = get_time_seconds();
	return true;
}

int main(void) {
	bool uart_connected = false;
	bool tcp_connected = false;
	double last_heartbeat = get_time_seconds();

	int socket_fd = connect_to_server();
	if (socket_fd < 0) {
		return EXIT_FAILURE;
	}
	tcp_connected = true;

	Stats stats = {
		.last_stats_time = get_time_seconds(),
		.last_received_counter = UINT32_MAX,
		.awaiting_counter = 0,
		.last_packet_received_time = get_time_seconds(),
		.awaiting_response = true
	};

	uint32_t next_counter = 1;
	int serial_fd = -1;

	uint8_t rx_payload[MAX_PAYLOAD_SIZE];
	Header rx_header;

	while (!send_cycle_command(socket_fd, 0U, 0U)) {
		close(socket_fd);
		socket_fd = connect_to_server();
		if (socket_fd < 0) {
			return EXIT_FAILURE;
		}
	}

	stats.tcp_sent_bytes += HEADER_SIZE + COMMAND_PAYLOAD_SIZE;
	stats.packets_sent++;
	print_stats(&stats, tcp_connected, uart_connected, true);

	while (true) {
		if (!tcp_connected || !tcp_is_connected(socket_fd)) {
			tcp_connected = false;
			print_stats(&stats, false, uart_connected, true);
			if (!reconnect_tcp(&socket_fd, &stats, &tcp_connected, stats.awaiting_counter)) {
				continue;
			}
		}

		if (serial_fd < 0) {
			serial_fd = open_serial();
			if (serial_fd < 0) {
				print_stats(&stats, tcp_connected, uart_connected, false);
				sleep(1);
				continue;
			}
		}

		if (!read_uart_header(&serial_fd, &rx_header, &uart_connected,
			&last_heartbeat, &stats, socket_fd, &tcp_connected)
		) continue;

		uint16_t received_size = ntohs(rx_header.payload_size);
		uint32_t received_counter = ntohl(rx_header.counter);

		if (rx_header.id == P_UART_HEARTBEAT) {
			if (received_size != 0U) {
				continue;
			}

			last_heartbeat = get_time_seconds();
			uart_connected = true;

			print_stats(&stats, tcp_connected, uart_connected, false);
			continue;
		}

		bool pico_data = rx_header.magic[0] == PICO_ROUTE_MAGIC_1 && rx_header.magic[1] == PICO_ROUTE_MAGIC_2;
		bool dac_data = rx_header.magic[0] == DAC_ROUTE_MAGIC_1 && rx_header.magic[1] == DAC_ROUTE_MAGIC_2;
		if (rx_header.id != P_DATA || (!pico_data && !dac_data)) {
			continue;
		}
		if (!read_uart_bytes(&serial_fd, rx_payload, received_size, &uart_connected,
			&last_heartbeat, &stats, socket_fd, &tcp_connected)
		) continue;

		stats.uart_received_bytes += HEADER_SIZE + received_size;
		stats.packets_received++;
		stats.last_packet_counter = received_counter;

		last_uart_rx_length = (uint16_t)(HEADER_SIZE + received_size);
		memcpy(last_uart_rx_packet, &rx_header, HEADER_SIZE);
		if (received_size > 0U) {
			memcpy(last_uart_rx_packet + HEADER_SIZE, rx_payload, received_size);
		}

		if (received_size == ADC_SAMPLE_PAYLOAD_SIZE &&
			rx_header.channel_id >= 1U &&
			rx_header.channel_id <= ANALOG_CHANNEL_COUNT) {
			stats.last_adc_channel = (uint8_t)(rx_header.channel_id - 1U);
			stats.last_adc_value = ((uint16_t)rx_payload[0] << 8) | rx_payload[1];
		}

		stats.awaiting_counter = next_counter++;
		uint8_t next_step = (uint8_t)((client_cycle_step + 1U) % (ANALOG_CHANNEL_COUNT + 1U));
		
		if (!send_cycle_command(socket_fd, stats.awaiting_counter, next_step)) {
			tcp_connected = false;
			if (!reconnect_tcp(&socket_fd, &stats, &tcp_connected, stats.awaiting_counter)) {
				continue;
			}
		}
		else {
			stats.tcp_sent_bytes += HEADER_SIZE + COMMAND_PAYLOAD_SIZE;
			stats.packets_sent++;
			stats.awaiting_response = true;
			stats.timeout_reported = false;
			stats.last_packet_received_time = get_time_seconds();
		}

		print_stats(&stats, tcp_connected, uart_connected, true);
	}
}
