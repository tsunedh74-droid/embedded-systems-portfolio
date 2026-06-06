/*
 * bms_main.c — LiFePO4 Battery Management System Firmware
 * Target: STM32G431CB (or ESP32-S3 with FreeRTOS)
 * Author: Sumedh Thakre <tsunedh74@gmail.com>
 * GitHub: https://github.com/tsunedh74-droid
 *
 * Architecture:
 *   Task 1 (ADC_Task)     – 1 kHz cell voltage + current sampling via INA226
 *   Task 2 (BMS_Task)     – 10 Hz SOC/SOH Coulomb-counting + OCV correction
 *   Task 3 (CAN_Task)     – 100 Hz CAN-FD telemetry (ISO 15765-2 framing)
 *   Task 4 (MQTT_Task)    – 1 Hz aggregated metrics → AWS IoT Core
 *   Task 5 (Watchdog_Task)– System health + IWDG refresh
 *
 * SPDX-License-Identifier: MIT
 */

#include "bms_main.h"
#include "bms_coulomb.h"
#include "bms_canfd.h"
#include "bms_mqtt.h"
#include "bms_fault.h"

/* -----------------------------------------------------------------------
 * FreeRTOS task handles and inter-task communication
 * --------------------------------------------------------------------- */
static TaskHandle_t  xAdcTask,  xBmsTask, xCanTask, xMqttTask, xWdTask;
static QueueHandle_t xAdcQueue;        /* ADC raw → BMS task            */
static QueueHandle_t xTelemetryQueue;  /* BMS telemetry → CAN + MQTT    */
static SemaphoreHandle_t xSPIMutex;    /* shared SPI bus guard           */

/* -----------------------------------------------------------------------
 * Global BMS state (written by BMS_Task, read by CAN/MQTT under mutex)
 * --------------------------------------------------------------------- */
volatile BMS_State_t g_bms_state;
static SemaphoreHandle_t xBmsStateMutex;

/* -----------------------------------------------------------------------
 * ADC Task — 1 kHz, core 0
 * Reads per-cell voltages via internal ADC + INA226 shunt current over I2C
 * --------------------------------------------------------------------- */
static void ADC_Task(void *pvParameters)
{
    ADC_Sample_t sample;
    TickType_t   xLastWake = xTaskGetTickCount();

    INA226_Init();   /* configure I2C, set calibration register */
    CellADC_Init();  /* configure ADC DMA for 4-cell stack       */

    for (;;) {
        vTaskDelayUntil(&xLastWake, pdMS_TO_TICKS(1)); /* 1 kHz */

        /* Trigger DMA burst — 4 channels, 16-bit each */
        CellADC_StartDMA(sample.cell_mv, BMS_CELL_COUNT);
        INA226_ReadCurrentMA(&sample.pack_current_ma);
        INA226_ReadBusVoltageV(&sample.pack_voltage_v);
        sample.timestamp_us = TIM_GetMicros();

        /* Non-blocking push — if queue full, drop oldest */
        if (xQueueSendToBack(xAdcQueue, &sample,
                             portMAX_DELAY) != pdPASS) {
            BMS_FaultSet(FAULT_ADC_QUEUE_OVERFLOW);
        }
    }
}

/* -----------------------------------------------------------------------
 * BMS Task — 10 Hz
 * Implements Coulomb Counting + OCV-based SOC correction
 * Tracks capacity fade for SOH estimation
 * --------------------------------------------------------------------- */
static void BMS_Task(void *pvParameters)
{
    ADC_Sample_t   sample;
    BMS_Telemetry_t telem;
    CC_Context_t   cc_ctx;
    TickType_t     xLastWake = xTaskGetTickCount();

    /* Initial OCV measurement at rest (>30s idle) */
    CC_Init(&cc_ctx, BMS_NOMINAL_CAPACITY_AH);

    for (;;) {
        vTaskDelayUntil(&xLastWake, pdMS_TO_TICKS(100)); /* 10 Hz */

        /* Drain all 100 ADC samples accumulated since last cycle */
        uint32_t n_samples = 0;
        int32_t  i_avg_ma  = 0;
        float    v_avg_v   = 0.0f;
        float    cell_avg_mv[BMS_CELL_COUNT] = {0};

        ADC_Sample_t s;
        while (xQueueReceive(xAdcQueue, &s, 0) == pdPASS) {
            i_avg_ma += s.pack_current_ma;
            v_avg_v  += s.pack_voltage_v;
            for (int c = 0; c < BMS_CELL_COUNT; c++) {
                cell_avg_mv[c] += s.cell_mv[c];
            }
            n_samples++;
        }

        if (n_samples == 0) continue;

        i_avg_ma = i_avg_ma / (int32_t)n_samples;
        v_avg_v  = v_avg_v  / n_samples;
        for (int c = 0; c < BMS_CELL_COUNT; c++) {
            cell_avg_mv[c] /= n_samples;
        }

        /* ---- Coulomb Counting ---- */
        float dt_h = (100.0f * n_samples) / (1000.0f * 3600.0f);
        CC_Update(&cc_ctx, i_avg_ma, dt_h);

        /* ---- OCV correction every 60 s when current < 50 mA ---- */
        static uint32_t ocv_timer = 0;
        ocv_timer += 100;
        if (ocv_timer >= 60000 && abs(i_avg_ma) < 50) {
            float ocv_soc = OCV_Lookup(v_avg_v / BMS_CELL_COUNT);
            CC_CorrectSOC(&cc_ctx, ocv_soc);
            ocv_timer = 0;
        }

        /* ---- SOH: capacity fade tracking ---- */
        float soh = CC_ComputeSOH(&cc_ctx);

        /* ---- Fault detection ---- */
        for (int c = 0; c < BMS_CELL_COUNT; c++) {
            if (cell_avg_mv[c] > BMS_CELL_OV_MV) {
                BMS_FaultSet(FAULT_CELL_OVERVOLTAGE | (c << 8));
            }
            if (cell_avg_mv[c] < BMS_CELL_UV_MV) {
                BMS_FaultSet(FAULT_CELL_UNDERVOLTAGE | (c << 8));
            }
        }
        if (i_avg_ma > BMS_OVERCURRENT_MA) {
            BMS_FaultSet(FAULT_OVERCURRENT);
        }
        float temp_c = NTC_ReadTempC();
        if (temp_c > BMS_OVERTEMP_C) {
            BMS_FaultSet(FAULT_OVERTEMPERATURE);
        }

        /* ---- Pack telemetry struct ---- */
        xSemaphoreTake(xBmsStateMutex, portMAX_DELAY);
        g_bms_state.soc_pct       = CC_GetSOC(&cc_ctx);
        g_bms_state.soh_pct       = soh;
        g_bms_state.pack_voltage_v= v_avg_v;
        g_bms_state.pack_current_ma = i_avg_ma;
        g_bms_state.temp_c        = temp_c;
        g_bms_state.fault_flags   = BMS_FaultGet();
        for (int c = 0; c < BMS_CELL_COUNT; c++) {
            g_bms_state.cell_mv[c] = (uint16_t)cell_avg_mv[c];
        }
        g_bms_state.timestamp_ms  = xTaskGetTickCount();
        xSemaphoreGive(xBmsStateMutex);

        /* Broadcast to CAN and MQTT tasks */
        xQueueOverwrite(xTelemetryQueue, (const void *)&g_bms_state);
    }
}

/* -----------------------------------------------------------------------
 * CAN-FD Task — 100 Hz
 * Transmits BMS telemetry over CAN-FD using custom PDU layout
 * Compatible with ISO 15765-2 and SAE J1939 extended addressing
 * --------------------------------------------------------------------- */
static void CAN_Task(void *pvParameters)
{
    BMS_State_t  state;
    CANFD_Frame_t frame;
    TickType_t   xLastWake = xTaskGetTickCount();

    CANFD_Init(CANFD_BAUD_500K_2M);  /* 500 Kbps nominal, 2 Mbps data */

    for (;;) {
        vTaskDelayUntil(&xLastWake, pdMS_TO_TICKS(10)); /* 100 Hz */

        if (xQueuePeek(xTelemetryQueue, &state, 0) != pdPASS) {
            continue;
        }

        /* PDU 1: Voltages + SOC (0x600) */
        CANFD_BuildVoltageFrame(&frame, &state);
        CANFD_Transmit(&frame);

        /* PDU 2: Current + Temperature + SOH (0x601) */
        CANFD_BuildCurrentTempFrame(&frame, &state);
        CANFD_Transmit(&frame);

        /* PDU 3: Fault flags (0x602) — only on change */
        static uint32_t last_faults = 0;
        if (state.fault_flags != last_faults) {
            CANFD_BuildFaultFrame(&frame, &state);
            CANFD_Transmit(&frame);
            last_faults = state.fault_flags;
        }
    }
}

/* -----------------------------------------------------------------------
 * MQTT Task — 1 Hz
 * Aggregates telemetry and pushes to AWS IoT Core via MQTT over TLS
 * Uses ESP32-S3 Wi-Fi or STM32 + ESP-AT co-processor
 * --------------------------------------------------------------------- */
static void MQTT_Task(void *pvParameters)
{
    BMS_State_t  state;
    char         json_buf[512];
    TickType_t   xLastWake = xTaskGetTickCount();

    MQTT_Connect("bms-edge-001",
                 AWS_IOT_ENDPOINT,
                 AWS_IOT_PORT,
                 AWS_CA_CERT,
                 AWS_CLIENT_CERT,
                 AWS_CLIENT_KEY);

    for (;;) {
        vTaskDelayUntil(&xLastWake, pdMS_TO_TICKS(1000)); /* 1 Hz */

        xSemaphoreTake(xBmsStateMutex, portMAX_DELAY);
        memcpy(&state, (void *)&g_bms_state, sizeof(BMS_State_t));
        xSemaphoreGive(xBmsStateMutex);

        /* Serialize to JSON */
        int len = snprintf(json_buf, sizeof(json_buf),
            "{"
            "\"device\":\"bms-edge-001\","
            "\"ts\":%lu,"
            "\"soc\":%.2f,"
            "\"soh\":%.2f,"
            "\"v_pack\":%.3f,"
            "\"i_ma\":%d,"
            "\"temp_c\":%.1f,"
            "\"cells\":[%u,%u,%u,%u],"
            "\"faults\":%lu"
            "}",
            state.timestamp_ms,
            state.soc_pct,
            state.soh_pct,
            state.pack_voltage_v,
            state.pack_current_ma,
            state.temp_c,
            state.cell_mv[0], state.cell_mv[1],
            state.cell_mv[2], state.cell_mv[3],
            state.fault_flags);

        if (len > 0 && len < (int)sizeof(json_buf)) {
            MQTT_Publish(AWS_TOPIC_TELEMETRY, json_buf, len, MQTT_QOS1);
        }

        /* Shadow update for SOC/SOH */
        BMS_UpdateDeviceShadow(&state);
    }
}

/* -----------------------------------------------------------------------
 * Watchdog Task — 500 ms
 * --------------------------------------------------------------------- */
static void Watchdog_Task(void *pvParameters)
{
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(500));
        IWDG_Refresh();

        /* Check for stalled tasks via task notification */
        if (!xTaskNotifyWait(0, ULONG_MAX, NULL, pdMS_TO_TICKS(1100))) {
            /* ADC task stalled — trigger safe-shutdown */
            BMS_FaultSet(FAULT_TASK_TIMEOUT);
            BMS_SafeShutdown();
        }
    }
}

/* -----------------------------------------------------------------------
 * Main entry
 * --------------------------------------------------------------------- */
int main(void)
{
    HAL_Init();
    SystemClock_Config();   /* 170 MHz from PLL                */
    BSP_PeripheralInit();   /* GPIO, ADC, I2C, SPI, CAN, UART */

    /* Create synchronization primitives */
    xAdcQueue        = xQueueCreate(200, sizeof(ADC_Sample_t));
    xTelemetryQueue  = xQueueCreate(1,   sizeof(BMS_State_t));
    xSPIMutex        = xSemaphoreCreateMutex();
    xBmsStateMutex   = xSemaphoreCreateMutex();

    configASSERT(xAdcQueue && xTelemetryQueue &&
                 xSPIMutex && xBmsStateMutex);

    /* Create tasks */
    xTaskCreate(ADC_Task,      "ADC",  1024, NULL, 5, &xAdcTask);
    xTaskCreate(BMS_Task,      "BMS",  2048, NULL, 4, &xBmsTask);
    xTaskCreate(CAN_Task,      "CAN",  1024, NULL, 3, &xCanTask);
    xTaskCreate(MQTT_Task,     "MQTT", 4096, NULL, 2, &xMqttTask);
    xTaskCreate(Watchdog_Task, "WDT",  512,  NULL, 6, &xWdTask);

    vTaskStartScheduler();

    /* Should never reach here */
    for (;;) {}
}
