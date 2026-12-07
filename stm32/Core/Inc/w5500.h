/*
 * w5500.h
 *
 *  Created on: 27 Nov 2026
 *      Author: dokuzsertkol
 */

#ifndef INC_W5500_H_
#define INC_W5500_H_

#include <string.h>
#include <stdint.h>
#include <stdbool.h>

#define TCP_PORT 5000

#define SOCKET0_REG  1
#define SOCKET0_RX   3
#define SOCKET0_RX_BUFFER_SIZE 2048U

#define GAR   0x0001
#define SUBR  0x0005
#define SHAR  0x0009
#define SIPR  0x000F

#define SN_MR           0x0000
#define SN_CR           0x0001
#define SN_IR           0x0002
#define SN_SR           0x0003
#define SN_PORT         0x0004
#define SN_RXBUF_SIZE   0x001E
#define SN_TXBUF_SIZE   0x001F
#define SN_RX_RSR       0x0026
#define SN_RX_RD        0x0028

#define CMD_OPEN    0x01
#define CMD_LISTEN  0x02
#define CMD_DISCON  0x08
#define CMD_CLOSE   0x10
#define CMD_RECV    0x40

#define SOCK_CLOSED       0x00
#define SOCK_INIT         0x13
#define SOCK_LISTEN       0x14
#define SOCK_ESTABLISHED  0x17
#define SOCK_CLOSE_WAIT   0x1C

#define SN_IMR  0x002C
#define SIMR    0x0018

#define INT_CON     0x01
#define INT_DISCON  0x02
#define INT_RECV    0x04
#define INT_TIMEOUT 0x08

#define PHYCFGR 0x002E
#define VERSIONR 0x0039

#endif /* INC_W5500_H_ */
