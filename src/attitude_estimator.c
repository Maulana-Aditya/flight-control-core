/**
 * @file attitude_estimator.c
 * @brief Implementation of complementary-filter attitude estimator.
 */

#include "attitude_estimator.h"
#include <math.h>
#include <stddef.h>

attitude_status_t attitude_init(attitude_state_t *state, double alpha)
{
    if (state == NULL) {
        return ATT_ERR_INVALID_INPUT;
    }
    if (!isfinite(alpha) || (alpha < 0.0) || (alpha > 1.0)) {
        return ATT_ERR_INVALID_INPUT;
    }

    state->alpha = alpha;
    state->roll_deg = 0.0;
    state->pitch_deg = 0.0;
    state->initialized = true;

    return ATT_OK;
}

attitude_status_t attitude_update(attitude_state_t *state,
                                   double gyro_roll_dps,
                                   double gyro_pitch_dps,
                                   double accel_roll_deg,
                                   double accel_pitch_deg,
                                   double dt)
{
    if ((state == NULL) || (!state->initialized)) {
        return ATT_ERR_INVALID_INPUT;
    }
    if (!isfinite(gyro_roll_dps) || !isfinite(gyro_pitch_dps) ||
        !isfinite(accel_roll_deg) || !isfinite(accel_pitch_deg) ||
        !isfinite(dt)) {
        return ATT_ERR_INVALID_INPUT;
    }
    if (dt <= 0.0) {
        return ATT_ERR_INVALID_INPUT;
    }

    /* LLR-003a: complementary filter blend */
    const double gyro_roll_estimate = state->roll_deg + (gyro_roll_dps * dt);
    const double gyro_pitch_estimate = state->pitch_deg + (gyro_pitch_dps * dt);

    state->roll_deg = (state->alpha * gyro_roll_estimate) +
                       ((1.0 - state->alpha) * accel_roll_deg);
    state->pitch_deg = (state->alpha * gyro_pitch_estimate) +
                        ((1.0 - state->alpha) * accel_pitch_deg);

    return ATT_OK;
}