/*
 * bms_main.h — BMS System Types, Constants, and Task Declarations
 * Author: Sumedh Thakre
 * SPDX-License-Identifier: MIT
 */

#ifndef BMS_MAIN_H
#define BMS_MAIN_H

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

/* -----------------------------------------------------------------------
 * Cell / Pack constants — LiFePO4 Grade-A (CATL 100Ah)
 * --------------------------------------------------------------------- */
#define BMS_CELL_COUNT          4U
#define BMS_NOMINAL_CAPACITY_AH 100.0f

#define BMS_CELL_OV_MV         3650U   /* Overvoltage  threshold */
#define BMS_CELL_UV_MV         2800U   /* Undervoltage threshold */
#define BMS_OVERCURRENT_MA    120000   /* 1.2C = 120 A           */
#define BMS_OVERTEMP_C         60.0f

/* -----------------------------------------------------------------------
 * Fault bitmask
 * --------------------------------------------------------------------- */
#define FAULT_NONE               0x00000000U
#define FAULT_CELL_OVERVOLTAGE   0x00000001U
#define FAULT_CELL_UNDERVOLTAGE  0x00000002U
#define FAULT_OVERCURRENT        0x00000004U
#define FAULT_OVERTEMPERATURE    0x00000008U
#define FAULT_ADC_QUEUE_OVERFLOW 0x00000010U
#define FAULT_TASK_TIMEOUT       0x00000020U

/* -----------------------------------------------------------------------
 * ADC sample (produced by ADC_Task, consumed by BMS_Task)
 * --------------------------------------------------------------------- */
typedef struct {
    uint16_t cell_mv[BMS_CELL_COUNT];  /* per-cell voltage in mV       */
    int32_t  pack_current_ma;          /* signed: + discharge, - charge */
    float    pack_voltage_v;           /* total pack voltage            */
    uint32_t timestamp_us;             /* TIM6 microsecond counter      */
} ADC_Sample_t;

/* -----------------------------------------------------------------------
 * BMS telemetry state (written by BMS_Task)
 * --------------------------------------------------------------------- */
typedef struct {
    float    soc_pct;
    float    soh_pct;
    float    pack_voltage_v;
    int32_t  pack_current_ma;
    float    temp_c;
    uint16_t cell_mv[BMS_CELL_COUNT];
    uint32_t fault_flags;
    uint32_t timestamp_ms;
} BMS_State_t;

/* -----------------------------------------------------------------------
 * Utility macros
 * --------------------------------------------------------------------- */
#ifndef CLAMP
#define CLAMP(x, lo, hi) ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))
#endif

/* -----------------------------------------------------------------------
 * AWS IoT configuration (override via build flags or NVS)
 * --------------------------------------------------------------------- */
#define AWS_IOT_ENDPOINT      "your-endpoint.iot.eu-west-1.amazonaws.com"
#define AWS_IOT_PORT          8883
#define AWS_CA_CERT           "/certs/AmazonRootCA1.pem"
#define AWS_CLIENT_CERT       "/certs/device.pem.crt"
#define AWS_CLIENT_KEY        "/certs/private.pem.key"
#define AWS_TOPIC_TELEMETRY   "dt/bms/edge-001/telemetry"
#define MQTT_QOS1             1

/* -----------------------------------------------------------------------
 * BSP stubs (implemented per target in bsp.c)
 * --------------------------------------------------------------------- */
void    SystemClock_Config(void);
void    BSP_PeripheralInit(void);
void    IWDG_Refresh(void);
uint32_t TIM_GetMicros(void);
float   NTC_ReadTempC(void);

void    INA226_Init(void);
void    INA226_ReadCurrentMA(int32_t *out_ma);
void    INA226_ReadBusVoltageV(float *out_v);

void    CellADC_Init(void);
void    CellADC_StartDMA(uint16_t *buf, uint8_t count);

void    MQTT_Connect(const char *client_id, const char *endpoint,
                     uint16_t port, const char *ca, const char *cert,
                     const char *key);
void    MQTT_Publish(const char *topic, const char *payload,
                     int len, int qos);
void    BMS_UpdateDeviceShadow(const BMS_State_t *state);
void    BMS_SafeShutdown(void);

#endif /* BMS_MAIN_H */
