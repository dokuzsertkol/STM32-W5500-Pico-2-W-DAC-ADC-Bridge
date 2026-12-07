# STM32 / W5500 / Pico 2 W DAC–ADC Bridge

A hardware communication project that carries binary packets from a Linux host through TCP, an STM32H7A3 Ethernet controller, I2C, a Raspberry Pi Pico 2 W ADC, and UART back to Linux.

The STM32 runs a W5500 TCP server at `192.168.9.1:5000`. The Linux client opens that TCP connection and a USB-UART connection. Route-specific magic bytes tell the STM32 whether a packet belongs on the Pico 2 W I2C bus or the MCP4728 DAC I2C bus.

## What This Project Demonstrates

- W5500 Ethernet communication and TCP socket handling on STM32
- SPI/DMA communication with a W5500 Ethernet controller
- Routing of binary protocol frames through I2C
- MCP4728 DAC output control
- Pico 2 W I2C slave and ADC sampling
- Pico-to-Linux UART transport
- Custom frame validation using magic bytes, packet IDs, channels, payload lengths, and counters
- TCP, I2C, and UART reconnection/recovery behavior
- Live throughput and packet statistics on the Linux terminal

## System Architecture

```text
┌──────────────────┐
│  Linux client    │<───────────────────────────────┐
│  TCP + UART      │               UART             │
└──────┬───────────┘                                │
       │  ▲                                         │
  TCP  │  │ /dev/ttyUSB0                            │
       │  │ 115200 8-N-1                            │
       ▼  │                                         │
┌─────────┴────────┐                       ┌────────┴─────────┐
│ STM32H7A3        │       I2C 0x42        │ Raspberry Pi     │
│ W5500 Ethernet   ├──────────────────────>│ Pico 2 W         │
│ TCP server       │                       │ I2C slave + ADC  │
└────────┬─────────┘                       └──────────────────┘
         │ I2C 0x60                   Pico ADC 0–2  ▲
         ▼                                          │
┌──────────────────┐      analog output             │
│ MCP4728 DAC      ├────────────────────────────────┘
│ Channel 1–3      │
└──────────────────┘
```

## Data Paths

### Pico routing: `DA 7A`

Frames beginning with `0xDA 0x7A` are routed directly from the Linux TCP connection to the Pico 2 W I2C slave at address `0x42`.

```text
Linux TCP → STM32/W5500 → I2C 0x42 → Pico 2 W
```

The Pico validates the packet and forwards qualifying frames over UART to the Linux host.

### DAC routing: `DE ED`

Frames beginning with `0xDE 0xED` are DAC command frames. The STM32 does not send the complete frame to the MCP4728.

```text
Linux TCP
  → STM32/W5500
  → I2C 0x60: MCP4728 channel/voltage command
  → MCP4728 output
  → Pico ADC GPIO
  → Pico ADC conversion
  → Pico UART
  → Linux TCP/UART client
```

The STM32:

1. Reads and validates the complete TCP frame.
2. Uses the packet channel to select the MCP4728 channel.
3. Writes the default 12-bit DAC code to the MCP4728 over I2C.
4. Saves the packet counter and channel.
5. Sends an ADC trigger frame to the Pico over I2C.

The Pico ADC result is returned as a two-byte big-endian 16-bit sample. The Linux client associates that sample with the trigger counter and ADC channel.

## Shared Packet Protocol

The protocol is defined in `shared/protocol.h`.

```text
Offset  Size  Field
0       2     Magic bytes
2       1     Packet ID
3       1     Channel ID
4       2     Payload size
6       4     32-bit counter
10      N     Payload
```

The header is packed and is `10` bytes in this project.

| Route/value            | Meaning                                                     |
| ---------------------- | ----------------------------------------------------------- |
| `0xFA 0xCE`            | General heartbeat/frame magic                               |
| `0xDA 0x7A`            | Route a complete packet to Pico I2C slave `0x42`            |
| `0xDE 0xED`            | Configure the MCP4728 DAC and trigger a Pico ADC conversion |
| `0xAC 0x51`            | STM32-to-Pico ADC trigger                                   |
| `P_DATA = 0`           | Application data packet                                     |
| `P_UART_HEARTBEAT = 1` | UART heartbeat packet                                       |

Command and ADC frames have fixed validation rules:

- Maximum payload size: `1024` bytes
- Command payload size: `9` bytes
- Command payload byte: `0x09`
- ADC sample size: `2` bytes
- ADC channels: `1`, `2`, and `3`
- Pico route channel: `0`
- DAC route channel: `1` through `3`

## Repository Layout

```text
linux/
  client.c             Linux TCP client, UART framing, statistics, and recovery
  client.h             Server address, serial device, baud, and timeout settings
pico2w/
  pico2w.c             Pico I2C slave, UART writer, and ADC sampling
  pico2w.h             I2C, UART, ADC, and GPIO configuration
shared/
  protocol.h           Shared packet header and route constants
stm32/
  Core/                STM32 application firmware
  Drivers/             STM32 HAL and CMSIS drivers
  yirmibirincigun.ioc  STM32CubeMX project configuration
build-linux/            Linux CMake build output (ignored)
build-pico/             Pico CMake build output (ignored)
```

## Hardware Connections

### STM32 / W5500

The STM32 communicates with the W5500 over SPI and uses GPIO interrupts, chip-select, and reset signals. Ethernet and SPI pins are defined by the STM32CubeMX project and HAL initialization.

Use the W5500 PHY and socket state to determine network status. The STM32 firmware initializes:

| Setting     | Default             |
| ----------- | ------------------- |
| IP address  | `192.168.9.1`       |
| Subnet mask | `255.255.255.0`     |
| Gateway     | `0.0.0.0`           |
| TCP port    | `5000`              |
| MAC         | `02:08:08:10:00:02` |

### STM32 / I2C devices

Both external I2C targets share the STM32 I2C bus:

| Target      | I2C address |
| ----------- | ----------- |
| Pico 2 W    | `0x42`      |
| MCP4728 DAC | `0x60`      |

Route `DE ED` frames are converted into MCP4728 fast-write bytes. Route `DA 7A` frames are forwarded unchanged to the Pico I2C slave.

### Pico 2 W

| Function      | GPIO        |
| ------------- | ----------- |
| I2C SDA       | GP4         |
| I2C SCL       | GP5         |
| UART TX       | GP0         |
| UART RX       | GP1         |
| ADC channel 1 | GP26 / ADC0 |
| ADC channel 2 | GP27 / ADC1 |
| ADC channel 3 | GP28 / ADC2 |

The Pico I2C bus runs at `400 kHz`. Pico UART uses `115200 8-N-1`.

Connect all grounds, and verify that the MCP4728 output voltage is compatible with Pico ADC input limits. Do not exceed the Pico 3.3 V analog input range.

## Default Linux Configuration

Configuration is in `linux/client.h`:

| Setting                | Default        |
| ---------------------- | -------------- |
| Server IP              | `192.168.9.1`  |
| Server port            | `5000`         |
| Serial device          | `/dev/ttyUSB0` |
| UART baud              | `115200`       |
| TCP reconnect delay    | `1` second     |
| UART heartbeat timeout | `3000` ms      |
| TCP connect timeout    | `3000` ms      |
| Packet timeout         | `10000` ms     |

## Building

### Linux client

Requirements:

- Linux
- CMake `3.16` or newer
- A C compiler
- POSIX socket and terminal APIs

```bash
cmake -S linux -B build-linux
cmake --build build-linux -j
```

The executable is:

```text
build-linux/linux_client
```

Allow access to the serial adapter:

```bash
sudo usermod -aG dialout "$USER"
```

Log out and back in, or use `sudo` for a one-time session. Update `SERIAL_DEVICE` if your USB-UART adapter uses another path.

### Pico 2 W firmware

Requirements:

- Raspberry Pi Pico C/C++ SDK
- CMake `3.13` or newer
- ARM cross compiler
- `PICO_SDK_PATH` set to the SDK installation

```bash
export PICO_SDK_PATH=/path/to/pico-sdk
cmake -S pico2w -B build-pico
cmake --build build-pico -j
```

Build output:

```text
build-pico/pico2w_bridge.uf2
```

While holding BOOTSEL, connect the Pico 2 W to USB and copy the UF2 file to the mounted Pico drive.

### STM32 firmware

Open `stm32/yirmibirincigun.ioc` in STM32CubeIDE, or import the `stm32/` project into an STM32CubeIDE workspace.

Build and flash the firmware to the STM32H7A3 target using the workspace configuration.

## Running the Complete System

1. Configure the Linux interface in the `192.168.9.0/24` network, for example:

   ```bash
   sudo ip addr add 192.168.9.10/24 dev eth0
   ```

   Replace `eth0` with the actual Ethernet interface.

2. Connect and power the W5500.
3. Connect the Pico I2C, UART, ADC, and MCP4728 lines.
4. Flash the STM32 firmware.
5. Flash the Pico 2 W firmware.
6. Connect `/dev/ttyUSB0` to the Pico UART return path.
7. Start the Linux client:

   ```bash
   ./build-linux/linux_client
   ```

The Linux client automatically attempts to reconnect to the TCP server and reopen the UART device.

## Runtime Dashboard

The Linux dashboard reports:

- TCP bytes sent and TCP throughput
- UART bytes received and UART throughput
- Last TCP and UART packet bytes
- Sent, received, lost, timed-out, and corrupted packets
- Last received ADC channel and 16-bit value
- TCP and UART connection states
- Packet counters and response status

The Pico dashboard reports I2C, ADC, and UART activity, including route frames and the latest forwarded packet.

## Packet Validation and Recovery

The receiver checks:

- Route magic bytes
- Packet ID
- Channel range
- Payload length
- Exact frame length
- Command payload contents
- 32-bit response counter
- UART heartbeat timing

Connection failures cause the Linux client to reconnect and resume from the pending packet counter. MCP4728 I2C failures are retried before the Pico ADC trigger is advanced.

## Troubleshooting

### No TCP connection

- Confirm the Linux interface is on `192.168.9.0/24`.
- Verify `192.168.9.1` is reachable.
- Check W5500 power, Ethernet cable, reset, interrupt, and SPI connections.
- Confirm port `5000` is open in the STM32 firmware.

### No UART packet return

- Verify Pico GP0 TX, GP1 RX, and shared ground.
- Check `/dev/ttyUSB0` permissions and adapter wiring.
- Confirm the baud rate is `115200 8-N-1`.
- Confirm UART RX is enabled on the Linux client.

### DAC route fails

- Verify MCP4728 address `0x60` and I2C pull-ups.
- Check STM32 SDA/SCL wiring.
- Confirm MCP4728 channel/fast-write I2C format.
- Confirm the frame channel is `1`, `2`, or `3`.

### Pico route fails

- Verify Pico address `0x42`.
- Check Pico GP4 SDA and GP5 SCL.
- Confirm the frame starts with `DA 7A`.
- Confirm channel ID is `0` and payload is nine `0x09` bytes.

### ADC samples remain unchanged or invalid

- Verify GP26/27/28 connections to the DAC or test voltage source.
- Keep the signal between `0 V` and `3.3 V`.
- Check MCP4728 output settling time and Pico ADC timing.
- Verify the ADC trigger reaches channel `1`, `2`, or `3`.
