/*
 * Trackball compensation for the cover/support geometry of this board.
 *
 * With the 3D-printed ball cover fitted, vertical tracking is weak and
 * straight-down rolls drift diagonally; without the cover both are fine.
 * This processor compensates in firmware while keeping fine movement
 * untouched:
 *
 * 1. Vertical gain curve: Y movement is amplified from
 *    Y_GAIN_MIN_X256/256 at slow speed up to Y_GAIN_MAX_X256/256 when
 *    fast. Slow vertical rolls lose counts to cover friction, so even
 *    fine movement needs gain; fractional parts are carried in a
 *    remainder so small steps stay smooth.
 * 2. Diagonal correction: when the previous report was Y-dominant, a
 *    fraction of that Y is subtracted from X to straighten the drift.
 *    Flip DIAG_CORRECTION_SIGN if the drift gets worse instead.
 * 3. Smoothing: each axis passes through a one-pole low-pass
 *    (state += (value - state) / SMOOTH_DIV) so stick-slip bursts and
 *    dropouts at constant speed even out. Total movement is conserved;
 *    the cost is roughly one report of lag and a short tail on stop.
 * 4. Per-report cap with carry-over: a single report is capped at
 *    REPORT_CAP counts per axis and the excess is added to the next
 *    report instead of being truncated downstream, which evens out
 *    large flicks. Counts the sensor itself drops cannot be recovered.
 *
 * Tuning constants are grouped at the top on purpose: adjust, rebuild,
 * compare.
 */

#define DT_DRV_COMPAT zmk_input_processor_trackball_comp

#include <stdint.h>
#include <stdlib.h>

#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/input/input.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/logging/log.h>

#include <drivers/input_processor.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

/* Y gain: Y_GAIN_MIN_X256/256 at |y| <= Y_GAIN_START, rising linearly
 * to Y_GAIN_MAX_X256/256 at |y| >= Y_GAIN_FULL. */
#define Y_GAIN_START 2
#define Y_GAIN_FULL 12
#define Y_GAIN_MIN_X256 384 /* 1.5x, also for slow/fine movement */
#define Y_GAIN_MAX_X256 448 /* 1.75x */

/* Diagonal correction: x -= last_y * DIAG_NUM / DIAG_DEN when the
 * previous report was Y-dominant. */
#define DIAG_NUM 1
#define DIAG_DEN 8
#define DIAG_CORRECTION_SIGN 1

/* Smoothing divisor: 2 = halfway to each new value per report.
 * Larger is smoother but laggier; 1 disables smoothing. */
#define SMOOTH_DIV 2

/* Per-report cap per axis; excess carries into the next report. */
#define REPORT_CAP 60

struct trackball_comp_state {
    int32_t last_y;
    int32_t y_remainder; /* fixed point, 1/256 count */
    int32_t carry_x;
    int32_t carry_y;
    int32_t smooth_x; /* fixed point, 1/256 count */
    int32_t smooth_y;
    int64_t last_x_time;
    int64_t last_y_time;
};

static struct trackball_comp_state comp_state;

static int32_t clamp_report(int32_t value, int32_t *carry) {
    value += *carry;
    if (value > REPORT_CAP) {
        *carry = value - REPORT_CAP;
        return REPORT_CAP;
    }
    if (value < -REPORT_CAP) {
        *carry = value + REPORT_CAP;
        return -REPORT_CAP;
    }
    *carry = 0;
    return value;
}

static int32_t apply_y_gain(int32_t y) {
    int32_t magnitude = abs(y);
    int32_t gain_x256;

    if (magnitude <= Y_GAIN_START) {
        gain_x256 = Y_GAIN_MIN_X256;
    } else if (magnitude >= Y_GAIN_FULL) {
        gain_x256 = Y_GAIN_MAX_X256;
    } else {
        gain_x256 = Y_GAIN_MIN_X256 + (Y_GAIN_MAX_X256 - Y_GAIN_MIN_X256) * (magnitude - Y_GAIN_START) /
                              (Y_GAIN_FULL - Y_GAIN_START);
    }

    int32_t scaled = y * gain_x256 + comp_state.y_remainder;
    int32_t result = scaled / 256;
    comp_state.y_remainder = scaled - result * 256;
    return result;
}

static int32_t smooth(int32_t value, int32_t *state, int64_t *last_time) {
    int64_t now = k_uptime_get();
    if (now - *last_time > 24) {
        /* Movement restarted after a pause: no stale state, no jump. */
        *state = value * 256;
    } else {
        *state += (value * 256 - *state) / SMOOTH_DIV;
    }
    *last_time = now;
    return *state / 256;
}

static int trackball_comp_handle_event(const struct device *dev, struct input_event *event,
                                       uint32_t param1, uint32_t param2,
                                       struct zmk_input_processor_state *state) {
    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    switch (event->code) {
    case INPUT_REL_X: {
        int32_t x = event->value;
        if (abs(comp_state.last_y) > abs(x)) {
            x -= DIAG_CORRECTION_SIGN * comp_state.last_y * DIAG_NUM / DIAG_DEN;
        }
        event->value = clamp_report(smooth(x, &comp_state.smooth_x, &comp_state.last_x_time), &comp_state.carry_x);
        break;
    }
    case INPUT_REL_Y: {
        int32_t y = apply_y_gain(event->value);
        comp_state.last_y = y;
        event->value = clamp_report(smooth(y, &comp_state.smooth_y, &comp_state.last_y_time), &comp_state.carry_y);
        break;
    }
    default:
        break;
    }

    return ZMK_INPUT_PROC_CONTINUE;
}

static int trackball_comp_init(const struct device *dev) { return 0; }

static struct zmk_input_processor_driver_api trackball_comp_driver_api = {
    .handle_event = trackball_comp_handle_event,
};

#define TRACKBALL_COMP_INST(n)                                                                     \
    DEVICE_DT_INST_DEFINE(n, trackball_comp_init, NULL, NULL, NULL, POST_KERNEL,                   \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &trackball_comp_driver_api);

DT_INST_FOREACH_STATUS_OKAY(TRACKBALL_COMP_INST)
