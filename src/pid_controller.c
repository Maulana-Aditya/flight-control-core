/**
 * @file pid_controller.c
 * @brief Implementation of PID controller. See pid_controller.h for contracts.
 */

#include "pid_controller.h"
#include <math.h>
#include <stddef.h>

static double clamp(double value, double min_value, double max_value)
{
    double result = value;
    if (result > max_value) {
        result = max_value;
    }
    if (result < min_value) {
        result = min_value;
    }
    return result;
}

pid_status_t pid_init(pid_controller_t *ctrl, pid_config_t config)
{
    if (ctrl == NULL) {
        return PID_ERR_INVALID_INPUT;
    }
    if (!(config.output_min < config.output_max)) {
        return PID_ERR_INVALID_CONFIG;
    }

    ctrl->config = config;
    ctrl->integral = 0.0;
    ctrl->prev_error = 0.0;
    ctrl->initialized = true;

    return PID_OK;
}

pid_status_t pid_update(pid_controller_t *ctrl,
                         double setpoint,
                         double measurement,
                         double dt,
                         double *output)
{
    /* LLR-004a: reject invalid pointers and non-finite inputs */
    if ((ctrl == NULL) || (output == NULL) || (!ctrl->initialized)) {
        return PID_ERR_INVALID_INPUT;
    }
    if (!isfinite(setpoint) || !isfinite(measurement) || !isfinite(dt)) {
        return PID_ERR_INVALID_INPUT;
    }
    if (dt <= 0.0) {
        return PID_ERR_INVALID_INPUT;
    }

    /* LLR-001a */
    const double error = setpoint - measurement;

    /* Tentative integral before anti-windup check (LLR-001b) */
    const double tentative_integral = ctrl->integral + (error * dt);

    /* LLR-001c */
    const double derivative = (error - ctrl->prev_error) / dt;

    const double p_term = ctrl->config.kp * error;
    const double i_term = ctrl->config.ki * tentative_integral;
    const double d_term = ctrl->config.kd * derivative;

    const double raw_output = p_term + i_term + d_term;

    /* LLR-002a: saturate output */
    const double clamped_output = clamp(raw_output,
                                         ctrl->config.output_min,
                                         ctrl->config.output_max);

    /* LLR-001b: anti-windup — only commit integral growth if output is not
     * saturated in the same direction as the integral would push it. */
    const bool is_saturated = (clamped_output != raw_output);
    if (!is_saturated) {
        ctrl->integral = tentative_integral;
    }

    ctrl->prev_error = error;
    *output = clamped_output;

    return PID_OK;
}