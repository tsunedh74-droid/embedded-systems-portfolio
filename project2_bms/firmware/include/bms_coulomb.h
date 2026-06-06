/*
 * bms_coulomb.h — Coulomb Counter / SOC / SOH API
 * Author: Sumedh Thakre
 * SPDX-License-Identifier: MIT
 */

#ifndef BMS_COULOMB_H
#define BMS_COULOMB_H

#include <stdint.h>
#include <stdbool.h>

#ifndef CLAMP
#define CLAMP(x, lo, hi) ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))
#endif

typedef struct {
    float    soc_pct;               /* State of Charge [0–100]         */
    float    nominal_capacity_ah;   /* As-new rated capacity           */
    float    measured_capacity_ah;  /* EMA-tracked actual capacity     */
    float    coulombs_accumulated;  /* Ah accumulated since last reset */
    float    cycle_start_ah;        /* Ah at start of current cycle    */
    uint32_t cycle_count;           /* Total discharge cycles          */
    bool     full_cycle_started;
} CC_Context_t;

void  CC_Init(CC_Context_t *ctx, float nominal_capacity_ah);
void  CC_Update(CC_Context_t *ctx, int32_t i_ma, float dt_h);
void  CC_CorrectSOC(CC_Context_t *ctx, float ocv_soc);
float CC_GetSOC(const CC_Context_t *ctx);
float CC_ComputeSOH(const CC_Context_t *ctx);

/* OCV → SOC lookup (LiFePO4 25°C discharge curve) */
float OCV_Lookup(float cell_voltage_v);

#endif /* BMS_COULOMB_H */
