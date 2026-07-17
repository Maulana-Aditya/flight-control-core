/**
 * @file pid_controller.h
 * @brief PID controller module. Traces to HLR-001, HLR-002, HLR-004, HLR-005.
 *
 * Coding conventions (MISRA C-inspired subset):
 *  - Fixed-width types only (stdint.h), no plain int/float ambiguity.
 *  - No dynamic memory allocation.
 *  - All public functions return a status code; no exceptions/crashes on bad input.
 *  - No global mutable state; all state passed explicitly via struct pointer.
 */

#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    PID_OK = 0,
    PID_ERR_INVALID_INPUT = 1,
    PID_ERR_INVALID_CONFIG = 2
} pid_status_t;

/** Immutable tuning configuration. Set once at init. */
typedef struct {
    double kp;
    double ki;
    double kd;
    double output_min;   /* LLR-002a: saturation lower bound */
    double output_max;   /* LLR-002a: saturation upper bound */
} pid_config_t;

/** Mutable controller state. Caller owns the memory (LLR-005a: no malloc). */
typedef struct {
    pid_config_t config;
    double integral;
    double prev_error;
    bool   initialized;
} pid_controller_t;

/**
 * @brief Initialize a PID controller instance.
 * @param[out] ctrl    Pointer to caller-owned controller instance.
 * @param[in]  config  Tuning configuration. output_min must be < output_max.
 * @return PID_OK on success, PID_ERR_INVALID_CONFIG if bounds are invalid.
 */
pid_status_t pid_init(pid_controller_t *ctrl, pid_config_t config);

/**
 * @brief Compute one PID update step. Traces to LLR-001a/b/c, LLR-002a, LLR-004a.
 * @param[in,out] ctrl        Controller instance (integral/prev_error updated).
 * @param[in]      setpoint   Desired value. Must be finite (HLR-004).
 * @param[in]      measurement Measured value. Must be finite (HLR-004).
 * @param[in]      dt         Time step in seconds. Must be > 0 and finite.
 * @param[out]     output     Resulting control output, clamped to config bounds.
 * @return PID_OK on success, PID_ERR_INVALID_INPUT if any input is non-finite or dt <= 0.
 */
pid_status_t pid_update(pid_controller_t *ctrl,
                         double setpoint,
                         double measurement,
                         double dt,
                         double *output);

#endif /* PID_CONTROLLER_H */