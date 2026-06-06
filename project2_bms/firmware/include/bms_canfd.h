/*
 * bms_canfd.h — CAN-FD Frame Types and API
 * Author: Sumedh Thakre
 * SPDX-License-Identifier: MIT
 */

#ifndef BMS_CANFD_H
#define BMS_CANFD_H

#include "bms_main.h"
#include "stm32g4xx_hal.h"

/* CAN-FD baud rate presets */
typedef enum {
    CANFD_BAUD_500K_2M = 0,   /* 500 Kbps nominal, 2 Mbps data */
    CANFD_BAUD_250K_2M,
    CANFD_BAUD_1M_4M,
} CANFD_Baud_t;

/* CAN-FD frame — supports up to 64-byte payload */
typedef struct {
    uint32_t id;
    uint32_t dlc;           /* FDCAN_DATA_BYTES_x constant */
    uint8_t  data[64];
} CANFD_Frame_t;

void CANFD_Init(CANFD_Baud_t baud);
int  CANFD_Transmit(const CANFD_Frame_t *frame);

/* PDU builders — one per message type */
void CANFD_BuildVoltageFrame(CANFD_Frame_t *f, const BMS_State_t *s);
void CANFD_BuildCurrentTempFrame(CANFD_Frame_t *f, const BMS_State_t *s);
void CANFD_BuildFaultFrame(CANFD_Frame_t *f, const BMS_State_t *s);

#endif /* BMS_CANFD_H */
