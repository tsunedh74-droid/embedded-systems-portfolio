/*
 * bms_canfd.c — CAN-FD PDU framing for BMS telemetry
 * Author: Sumedh Thakre
 *
 * PDU layout follows SAE J1939 PGN conventions.
 * CAN-FD: 500 Kbps nominal arbitration, 2 Mbps data phase.
 *
 * PDU 0x600 — Pack Voltage + Cell Voltages + SOC
 * PDU 0x601 — Pack Current + Temperature + SOH
 * PDU 0x602 — Fault Flags (event-driven)
 *
 * SPDX-License-Identifier: MIT
 */

#include "bms_canfd.h"
#include <string.h>

/* STM32 FDCAN HAL handle — defined in bsp.c */
extern FDCAN_HandleTypeDef hfdcan1;

/* -----------------------------------------------------------------------
 * Initialize FDCAN peripheral
 * --------------------------------------------------------------------- */
void CANFD_Init(CANFD_Baud_t baud)
{
    hfdcan1.Instance                  = FDCAN1;
    hfdcan1.Init.FrameFormat          = FDCAN_FRAME_FD_BRS;
    hfdcan1.Init.Mode                 = FDCAN_MODE_NORMAL;
    hfdcan1.Init.AutoRetransmission   = ENABLE;
    hfdcan1.Init.TransmitPause        = ENABLE;
    hfdcan1.Init.ProtocolException    = ENABLE;

    /* 500 Kbps nominal: 170 MHz / (prescaler * (seg1+seg2+1)) */
    hfdcan1.Init.NominalPrescaler     = 17;
    hfdcan1.Init.NominalSyncJumpWidth = 1;
    hfdcan1.Init.NominalTimeSeg1      = 10;
    hfdcan1.Init.NominalTimeSeg2      = 9;

    /* 2 Mbps data: fast timing */
    hfdcan1.Init.DataPrescaler        = 2;
    hfdcan1.Init.DataSyncJumpWidth    = 4;
    hfdcan1.Init.DataTimeSeg1         = 15;
    hfdcan1.Init.DataTimeSeg2         = 4;

    hfdcan1.Init.MessageRAMOffset     = 0;
    hfdcan1.Init.RxFifo0ElmtsNbr     = 8;
    hfdcan1.Init.RxFifo0ElmtSize     = FDCAN_DATA_BYTES_64;
    hfdcan1.Init.TxElmtsNbr          = 4;
    hfdcan1.Init.TxElmtSize          = FDCAN_DATA_BYTES_64;

    HAL_FDCAN_Init(&hfdcan1);
    HAL_FDCAN_Start(&hfdcan1);
}

/* -----------------------------------------------------------------------
 * Transmit a single CAN-FD frame
 * --------------------------------------------------------------------- */
int CANFD_Transmit(const CANFD_Frame_t *frame)
{
    FDCAN_TxHeaderTypeDef tx_hdr = {
        .Identifier          = frame->id,
        .IdType              = FDCAN_EXTENDED_ID,
        .TxFrameType         = FDCAN_DATA_FRAME,
        .DataLength          = frame->dlc,
        .BitRateSwitch       = FDCAN_BRS_ON,
        .FDFormat            = FDCAN_FD_CAN,
        .TxEventFifoControl  = FDCAN_NO_TX_EVENTS,
        .MessageMarker       = 0,
    };

    HAL_StatusTypeDef ret = HAL_FDCAN_AddMessageToTxFifoQ(
        &hfdcan1, &tx_hdr, (uint8_t *)frame->data);

    return (ret == HAL_OK) ? 0 : -1;
}

/* -----------------------------------------------------------------------
 * PDU builders
 * --------------------------------------------------------------------- */

/*
 * PDU 0x600 — 20 bytes
 * Byte  0-1 : pack_voltage (V * 100, uint16, big-endian)
 * Byte  2-3 : cell_mv[0] (uint16 BE)
 * Byte  4-5 : cell_mv[1]
 * Byte  6-7 : cell_mv[2]
 * Byte  8-9 : cell_mv[3]
 * Byte 10   : soc_pct (uint8, 0-100)
 * Byte 11   : reserved
 */
void CANFD_BuildVoltageFrame(CANFD_Frame_t *f, const BMS_State_t *s)
{
    f->id  = 0x600;
    f->dlc = FDCAN_DATA_BYTES_12;
    memset(f->data, 0, sizeof(f->data));

    uint16_t v_x100 = (uint16_t)(s->pack_voltage_v * 100.0f);
    f->data[0] = v_x100 >> 8;
    f->data[1] = v_x100 & 0xFF;

    for (int c = 0; c < 4; c++) {
        f->data[2 + c*2] = s->cell_mv[c] >> 8;
        f->data[3 + c*2] = s->cell_mv[c] & 0xFF;
    }
    f->data[10] = (uint8_t)s->soc_pct;
}

/*
 * PDU 0x601 — 10 bytes
 * Byte 0-1 : pack_current_ma (int16 BE, positive=discharge)
 * Byte 2   : temp_c (int8, offset 40°C)
 * Byte 3   : soh_pct (uint8)
 * Byte 4-7 : timestamp_ms (uint32 BE)
 */
void CANFD_BuildCurrentTempFrame(CANFD_Frame_t *f, const BMS_State_t *s)
{
    f->id  = 0x601;
    f->dlc = FDCAN_DATA_BYTES_8;
    memset(f->data, 0, sizeof(f->data));

    int16_t i_ma = (int16_t)CLAMP(s->pack_current_ma, -32768, 32767);
    f->data[0] = i_ma >> 8;
    f->data[1] = i_ma & 0xFF;
    f->data[2] = (uint8_t)(s->temp_c + 40.0f);   /* offset encoding */
    f->data[3] = (uint8_t)s->soh_pct;
    f->data[4] = (s->timestamp_ms >> 24) & 0xFF;
    f->data[5] = (s->timestamp_ms >> 16) & 0xFF;
    f->data[6] = (s->timestamp_ms >>  8) & 0xFF;
    f->data[7] = (s->timestamp_ms      ) & 0xFF;
}

/*
 * PDU 0x602 — 4 bytes
 * Byte 0-3 : fault_flags (uint32 BE bitmask)
 */
void CANFD_BuildFaultFrame(CANFD_Frame_t *f, const BMS_State_t *s)
{
    f->id  = 0x602;
    f->dlc = FDCAN_DATA_BYTES_4;
    f->data[0] = (s->fault_flags >> 24) & 0xFF;
    f->data[1] = (s->fault_flags >> 16) & 0xFF;
    f->data[2] = (s->fault_flags >>  8) & 0xFF;
    f->data[3] = (s->fault_flags      ) & 0xFF;
}
