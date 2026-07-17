/**
 * @file attitude_estimator.h
 * @brief Complementary filter for roll/pitch estimation. Traces to HLR-003.
 */

#ifndef ATTITUDE_ESTIMATOR_H
#define ATTITUDE_ESTIMATOR_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    ATT_OK = 0,
    ATT_ERR_INVALID_INPUT = 1
} attitude_status_t;

typedef struct {
    double alpha;        /* Weight for gyro integration, 0..1. Default 0.98 (LLR-003a). */
    double roll_deg;
    double pitch_deg;
    bool   initialized;
} attitude_state_t;

/**
 * @brief Initialize attitude estimator state.
 * @param[out] state  Caller-owned state struct.
 * @param[in]  alpha  Complementary filter weight, must be in [0.0, 1.0].
 */
attitude_status_t attitude_init(attitude_state_t *state, double alpha);

/**
 * @brief Update roll/pitch estimate from one IMU sample.
 * Traces to LLR-003a, LLR-004a.
 *
 * @param[in,out] state         Estimator state (roll_deg/pitch_deg updated).
 * @param[in] gyro_roll_dps     Gyro angular rate around roll axis, deg/s.
 * @param[in] gyro_pitch_dps    Gyro angular rate around pitch axis, deg/s.
 * @param[in] accel_roll_deg    Roll angle derived from accelerometer, deg.
 * @param[in] accel_pitch_deg   Pitch angle derived from accelerometer, deg.
 * @param[in] dt                Time step in seconds, must be > 0 and finite.
 */
attitude_status_t attitude_update(attitude_state_t *state,
                                   double gyro_roll_dps,
                                   double gyro_pitch_dps,
                                   double accel_roll_deg,
                                   double accel_pitch_deg,
                                   double dt);

#endif /* ATTITUDE_ESTIMATOR_H */