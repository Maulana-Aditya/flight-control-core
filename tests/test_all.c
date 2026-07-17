/**
 * @file test_all.c
 * @brief Verification cases traced to docs/REQUIREMENTS.md section 3.
 *
 * Minimal hand-rolled test harness (no external framework dependency)
 * so the project builds fully offline/air-gapped, matching how a lot of
 * embedded toolchains work in restricted/certified environments.
 */

#include "pid_controller.h"
#include "attitude_estimator.h"
#include <stdio.h>
#include <math.h>

static int g_tests_run = 0;
static int g_tests_failed = 0;

#define CHECK(cond, msg) do { \
    g_tests_run++; \
    if (!(cond)) { \
        g_tests_failed++; \
        printf("  [FAIL] %s (line %d)\n", msg, __LINE__); \
    } else { \
        printf("  [PASS] %s\n", msg); \
    } \
} while (0)

/* Traces: LLR-001a, LLR-001c */
static void test_pid_basic_response(void)
{
    printf("test_pid_basic_response (LLR-001a, LLR-001c)\n");
    pid_controller_t ctrl;
    pid_config_t cfg = { .kp = 1.0, .ki = 0.0, .kd = 0.0,
                          .output_min = -100.0, .output_max = 100.0 };
    CHECK(pid_init(&ctrl, cfg) == PID_OK, "init succeeds with valid config");

    double output = 0.0;
    pid_status_t status = pid_update(&ctrl, 10.0, 4.0, 0.01, &output);
    CHECK(status == PID_OK, "update succeeds with valid input");
    CHECK(fabs(output - 6.0) < 1e-9, "P-only output equals kp * error");
}

/* Traces: LLR-002a */
static void test_pid_output_saturation(void)
{
    printf("test_pid_output_saturation (LLR-002a)\n");
    pid_controller_t ctrl;
    pid_config_t cfg = { .kp = 100.0, .ki = 0.0, .kd = 0.0,
                          .output_min = -10.0, .output_max = 10.0 };
    pid_init(&ctrl, cfg);

    double output = 0.0;
    pid_update(&ctrl, 1000.0, 0.0, 0.01, &output);
    CHECK(output == 10.0, "output clamped to output_max");

    pid_update(&ctrl, -1000.0, 0.0, 0.01, &output);
    CHECK(output == -10.0, "output clamped to output_min");
}

/* Traces: LLR-001b (anti-windup) */
static void test_pid_integral_windup(void)
{
    printf("test_pid_integral_windup (LLR-001b)\n");
    pid_controller_t ctrl;
    pid_config_t cfg = { .kp = 0.0, .ki = 10.0, .kd = 0.0,
                          .output_min = -1.0, .output_max = 1.0 };
    pid_init(&ctrl, cfg);

    double output = 0.0;
    /* Drive the controller into saturation repeatedly */
    for (int i = 0; i < 1000; i++) {
        pid_update(&ctrl, 100.0, 0.0, 0.1, &output);
    }
    CHECK(output == 1.0, "output stays at max, not overshooting due to windup");
    CHECK(ctrl.integral < 1.0, "integral term did not runaway (anti-windup engaged)");
}

/* Traces: LLR-004a */
static void test_reject_nan_input(void)
{
    printf("test_reject_nan_input (LLR-004a)\n");
    pid_controller_t ctrl;
    pid_config_t cfg = { .kp = 1.0, .ki = 0.0, .kd = 0.0,
                          .output_min = -1.0, .output_max = 1.0 };
    pid_init(&ctrl, cfg);

    double output = 0.0;
    pid_status_t status = pid_update(&ctrl, NAN, 0.0, 0.01, &output);
    CHECK(status == PID_ERR_INVALID_INPUT, "NaN setpoint rejected without crash");

    status = pid_update(&ctrl, 0.0, 0.0, -1.0, &output);
    CHECK(status == PID_ERR_INVALID_INPUT, "non-positive dt rejected");
}

/* Traces: LLR-003a */
static void test_attitude_converges_to_accel_when_static(void)
{
    printf("test_attitude_converges_to_accel_when_static (LLR-003a)\n");
    attitude_state_t state;
    attitude_init(&state, 0.98);

    /* No rotation (gyro = 0), accel says roll=5deg, pitch=-3deg.
     * Run many steps so the filter converges toward the accel reading. */
    for (int i = 0; i < 2000; i++) {
        attitude_update(&state, 0.0, 0.0, 5.0, -3.0, 0.01);
    }
    CHECK(fabs(state.roll_deg - 5.0) < 0.5, "roll converges near accel reading when static");
    CHECK(fabs(state.pitch_deg - (-3.0)) < 0.5, "pitch converges near accel reading when static");
}

int main(void)
{
    test_pid_basic_response();
    test_pid_output_saturation();
    test_pid_integral_windup();
    test_reject_nan_input();
    test_attitude_converges_to_accel_when_static();

    printf("\n%d/%d tests passed.\n", g_tests_run - g_tests_failed, g_tests_run);
    return (g_tests_failed == 0) ? 0 : 1;
}