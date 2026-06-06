/*
 * bms_fault.h / bms_fault.c — Atomic fault flag manager
 * Author: Sumedh Thakre
 * SPDX-License-Identifier: MIT
 *
 * Fault flags are set atomically from any task context.
 * BMS_FaultGet() returns a snapshot; hardware protection
 * (relay cutoff) is triggered synchronously within BMS_Task
 * before the telemetry queue is updated.
 */

#ifndef BMS_FAULT_H
#define BMS_FAULT_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"

/* Atomic read-modify-write using FreeRTOS critical section */
static volatile uint32_t s_fault_flags = 0;

static inline void BMS_FaultSet(uint32_t mask)
{
    taskENTER_CRITICAL();
    s_fault_flags |= mask;
    taskEXIT_CRITICAL();
}

static inline void BMS_FaultClear(uint32_t mask)
{
    taskENTER_CRITICAL();
    s_fault_flags &= ~mask;
    taskEXIT_CRITICAL();
}

static inline uint32_t BMS_FaultGet(void)
{
    uint32_t flags;
    taskENTER_CRITICAL();
    flags = s_fault_flags;
    taskEXIT_CRITICAL();
    return flags;
}

#endif /* BMS_FAULT_H */
