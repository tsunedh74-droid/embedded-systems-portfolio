/*
 * bms_coulomb.c — Coulomb Counting + OCV-based SOC/SOH estimation
 * Author: Sumedh Thakre
 *
 * Algorithm:
 *   SOC(t) = SOC(t-1) - (I * dt) / Q_nominal
 *   SOH    = Q_measured / Q_nominal * 100
 *
 * OCV lookup table sourced from LiFePO4 datasheet (CATL Grade-A cells).
 * 25°C, 0.05C discharge rate.
 *
 * SPDX-License-Identifier: MIT
 */

#include "bms_coulomb.h"
#include <string.h>

/* -----------------------------------------------------------------------
 * OCV → SOC lookup table  (LiFePO4, 3.2V nominal, 25°C)
 * Voltage in mV, SOC in percent * 100 (fixed-point)
 * --------------------------------------------------------------------- */
typedef struct {
    uint16_t ocv_mv;
    uint16_t soc_pct_x100;
} OCV_Point_t;

static const OCV_Point_t k_ocv_table[] = {
    { 2800,     0 },
    { 3000,   200 },
    { 3100,   500 },
    { 3200,  2000 },
    { 3250,  3500 },
    { 3300,  5000 },
    { 3320,  6000 },
    { 3340,  7000 },
    { 3360,  8000 },
    { 3380,  9000 },
    { 3400, 10000 },  /* 100% */
};
#define OCV_TABLE_LEN  (sizeof(k_ocv_table) / sizeof(k_ocv_table[0]))

/* -----------------------------------------------------------------------
 * OCV → SOC linear interpolation
 * --------------------------------------------------------------------- */
float OCV_Lookup(float cell_voltage_v)
{
    uint16_t mv = (uint16_t)(cell_voltage_v * 1000.0f);

    if (mv <= k_ocv_table[0].ocv_mv) {
        return 0.0f;
    }
    if (mv >= k_ocv_table[OCV_TABLE_LEN - 1].ocv_mv) {
        return 100.0f;
    }

    for (int i = 1; i < (int)OCV_TABLE_LEN; i++) {
        if (mv <= k_ocv_table[i].ocv_mv) {
            float v0 = k_ocv_table[i-1].ocv_mv;
            float v1 = k_ocv_table[i].ocv_mv;
            float s0 = k_ocv_table[i-1].soc_pct_x100 / 100.0f;
            float s1 = k_ocv_table[i].soc_pct_x100   / 100.0f;
            float frac = (mv - v0) / (v1 - v0);
            return s0 + frac * (s1 - s0);
        }
    }
    return 100.0f;
}

/* -----------------------------------------------------------------------
 * Coulomb counter initialization
 * Sets initial SOC from OCV reading (assumes system starts at rest)
 * --------------------------------------------------------------------- */
void CC_Init(CC_Context_t *ctx, float nominal_capacity_ah)
{
    memset(ctx, 0, sizeof(*ctx));
    ctx->nominal_capacity_ah  = nominal_capacity_ah;
    ctx->measured_capacity_ah = nominal_capacity_ah; /* assume new cell */
    ctx->soc_pct              = 100.0f;              /* corrected on 1st OCV */
    ctx->coulombs_accumulated = 0.0f;
    ctx->full_cycle_started   = false;
}

/* -----------------------------------------------------------------------
 * Per-cycle update
 * dt_h: time elapsed in hours  (typically 100ms = 100/(1000*3600) h)
 * i_ma: signed current in mA (positive = discharge, negative = charge)
 * --------------------------------------------------------------------- */
void CC_Update(CC_Context_t *ctx, int32_t i_ma, float dt_h)
{
    /* Coulombs this tick (mAh) */
    float delta_mah = (float)i_ma * 1000.0f * dt_h;  /* mAh */
    float delta_ah  = delta_mah / 1000.0f;

    /* Accumulate for capacity measurement */
    ctx->coulombs_accumulated += delta_ah;

    /* Update SOC */
    ctx->soc_pct -= (delta_ah / ctx->measured_capacity_ah) * 100.0f;
    ctx->soc_pct  = CLAMP(ctx->soc_pct, 0.0f, 100.0f);

    /* Detect full discharge cycle for SOH update */
    if (ctx->soc_pct < 5.0f && !ctx->full_cycle_started) {
        ctx->cycle_start_ah   = ctx->coulombs_accumulated;
        ctx->full_cycle_started = true;
    }
    if (ctx->soc_pct > 95.0f && ctx->full_cycle_started) {
        float measured = ctx->coulombs_accumulated - ctx->cycle_start_ah;
        if (measured > 0.1f) {  /* sanity check */
            /* Exponential moving average over cycles */
            ctx->measured_capacity_ah =
                0.9f * ctx->measured_capacity_ah + 0.1f * measured;
        }
        ctx->full_cycle_started = false;
        ctx->cycle_count++;
    }
}

/* -----------------------------------------------------------------------
 * OCV correction — call when current < 50 mA for 30+ seconds
 * --------------------------------------------------------------------- */
void CC_CorrectSOC(CC_Context_t *ctx, float ocv_soc)
{
    /* Weighted blend: trust OCV more when delta is large */
    float delta = ocv_soc - ctx->soc_pct;
    float alpha = (delta > 10.0f || delta < -10.0f) ? 0.8f : 0.3f;
    ctx->soc_pct = ctx->soc_pct + alpha * delta;
    ctx->soc_pct = CLAMP(ctx->soc_pct, 0.0f, 100.0f);
}

float CC_GetSOC(const CC_Context_t *ctx)  { return ctx->soc_pct; }

float CC_ComputeSOH(const CC_Context_t *ctx)
{
    return (ctx->measured_capacity_ah / ctx->nominal_capacity_ah) * 100.0f;
}
