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
 * 3. Smoothing: each axis passes through a (1,6,15,20,15,6,1)/64 weighted
 *    average of the last seven reports (remainder carried) so stick-slip bursts
 *    and dropouts at constant speed even out. Total movement is
 *    conserved; the cost is roughly one report of lag.
 * 4. Per-report cap with carry-over: a single report is capped at
 *    REPORT_CAP counts per axis and the excess is added to the next
 *    report instead of being truncated downstream, which evens out
 *    large flicks. Counts the sensor itself drops cannot be recovered.
 *
 * Scroll mode (param1 = 1, placed before the scroll mapper): constant
 * vertical gain plus smoothing only. No diagonal correction (that would
 * fight the axis lock) and no report cap (wheel units are small).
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
#define Y_GAIN_MIN_X256 288 /* 1.125x */
#define Y_GAIN_MAX_X256 320 /* 1.25x */

/* Diagonal correction: x -= last_y * DIAG_NUM / DIAG_DEN when the
 * previous report was Y-dominant. */
#define DIAG_NUM 1
#define DIAG_DEN 8
#define DIAG_CORRECTION_SIGN 1

/* Per-report cap per axis; excess carries into the next report. */
#define REPORT_CAP 40

/* Dynamic-range compression curve (cursor mode): gain falls smoothly
 * with per-report magnitude, lifting small movements a little and
 * holding large ones back, so constant-speed rolls look even instead
 * of alternating between creeping and jumping.
 * ACCEL_GAIN_LOW at |v| <= ACCEL_V_LOW, 1.0x at ACCEL_V_MID,
 * ACCEL_GAIN_HIGH at |v| >= ACCEL_V_HIGH, linear in between. */
#define ACCEL_V_LOW 1
#define ACCEL_V_MID 6
#define ACCEL_V_HIGH 20
#define ACCEL_GAIN_LOW_X256 256  /* 1.0x: compression curve off for now (2026-12-14) */
#define ACCEL_GAIN_MID_X256 256  /* 1.0x */
#define ACCEL_GAIN_HIGH_X256 256 /* 1.0x */

/* Scroll mode vertical gain. */
#define SCROLL_Y_GAIN_X256 256 /* 1.0x */

struct trackball_comp_state {
    int32_t last_raw_y; /* pre-gain cursor Y, for diagonal correction */
    int32_t cursor_y_remainder; /* fixed point, 1/256 count */
    int32_t scroll_y_remainder; /* kept separate so modes cannot leak into each other */
    int32_t carry_x;
    int32_t carry_y;
    int32_t prev_x;
    int32_t prev2_x;
    int32_t prev3_x;
    int32_t prev4_x;
    int32_t prev5_x;
    int32_t prev6_x;
    int32_t prev_y;
    int32_t prev2_y;
    int32_t prev3_y;
    int32_t prev4_y;
    int32_t prev5_y;
    int32_t prev6_y;
    int32_t smooth_rem_x;
    int32_t smooth_rem_y;
    int32_t accel_rem_x;
    int32_t accel_rem_y;
    int64_t last_x_time;
    int64_t last_y_time;
};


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

static int32_t apply_y_gain(struct trackball_comp_state *comp, int32_t y, bool scroll_mode) {
    int32_t magnitude = abs(y);
    int32_t gain_x256;

    if (scroll_mode) {
        gain_x256 = SCROLL_Y_GAIN_X256;
    } else if (magnitude <= Y_GAIN_START) {
        gain_x256 = Y_GAIN_MIN_X256;
    } else if (magnitude >= Y_GAIN_FULL) {
        gain_x256 = Y_GAIN_MAX_X256;
    } else {
        gain_x256 = Y_GAIN_MIN_X256 + (Y_GAIN_MAX_X256 - Y_GAIN_MIN_X256) * (magnitude - Y_GAIN_START) /
                              (Y_GAIN_FULL - Y_GAIN_START);
    }

    int32_t *remainder = scroll_mode ? &comp->scroll_y_remainder : &comp->cursor_y_remainder;
    int32_t scaled = y * gain_x256 + *remainder;
    int32_t result = scaled / 256;
    *remainder = scaled - result * 256;
    return result;
}

static int32_t smooth(int32_t value, int32_t *prev, int32_t *prev2, int32_t *prev3,
                      int32_t *prev4, int32_t *prev5, int32_t *prev6, int32_t *remainder,
                      int64_t *last_time) {
    int64_t now = k_uptime_get();
    int32_t result;
    if (now - *last_time > 24) {
        /* Movement restarted after a pause: no stale state, no jump. */
        result = value;
        *prev = value;
        *prev2 = value;
        *prev3 = value;
        *prev4 = value;
        *prev5 = value;
        *prev6 = value;
        *remainder = 0;
    } else {
        int32_t sum = value + 6 * *prev + 15 * *prev2 + 20 * *prev3 + 15 * *prev4 +
                      6 * *prev5 + *prev6 + *remainder;
        result = sum / 64;
        *remainder = sum - result * 64;
        *prev6 = *prev5;
        *prev5 = *prev4;
        *prev4 = *prev3;
        *prev3 = *prev2;
        *prev2 = *prev;
        *prev = value;
    }
    *last_time = now;
    return result;
}

static int32_t apply_accel(int32_t value, int32_t *remainder) {
    int32_t magnitude = abs(value);
    int32_t gain_x256;
    if (magnitude <= ACCEL_V_LOW) {
        gain_x256 = ACCEL_GAIN_LOW_X256;
    } else if (magnitude < ACCEL_V_MID) {
        gain_x256 = ACCEL_GAIN_LOW_X256 +
                    (ACCEL_GAIN_MID_X256 - ACCEL_GAIN_LOW_X256) * (magnitude - ACCEL_V_LOW) /
                        (ACCEL_V_MID - ACCEL_V_LOW);
    } else if (magnitude < ACCEL_V_HIGH) {
        gain_x256 = ACCEL_GAIN_MID_X256 +
                    (ACCEL_GAIN_HIGH_X256 - ACCEL_GAIN_MID_X256) * (magnitude - ACCEL_V_MID) /
                        (ACCEL_V_HIGH - ACCEL_V_MID);
    } else {
        gain_x256 = ACCEL_GAIN_HIGH_X256;
    }
    int32_t scaled = value * gain_x256 + *remainder;
    int32_t result = scaled / 256;
    *remainder = scaled - result * 256;
    return result;
}

static int trackball_comp_handle_event(const struct device *dev, struct input_event *event,
                                       uint32_t param1, uint32_t param2,
                                       struct zmk_input_processor_state *state) {
    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    struct trackball_comp_state *comp = dev->data;
    bool scroll_mode = param1 != 0;

    switch (event->code) {
    case INPUT_REL_X: {
        if (k_uptime_get() - comp->last_x_time > 50) {
            /* Drop stale carry-over after a stall (e.g. BLE hiccup) so a
             * queued burst cannot fling the cursor to the screen edge. */
            comp->carry_x = 0;
            comp->accel_rem_x = 0;
            comp->last_raw_y = 0;
        }
        int32_t x = event->value;
        if (!scroll_mode && abs(comp->last_raw_y) > abs(x)) {
            x -= DIAG_CORRECTION_SIGN * comp->last_raw_y * DIAG_NUM / DIAG_DEN;
        }
        int32_t smoothed_x = smooth(x, &comp->prev_x, &comp->prev2_x, &comp->prev3_x, &comp->prev4_x, &comp->prev5_x, &comp->prev6_x,
                   &comp->smooth_rem_x, &comp->last_x_time);
        event->value = scroll_mode ? smoothed_x
                                   : clamp_report(apply_accel(smoothed_x, &comp->accel_rem_x),
                                                  &comp->carry_x);
        break;
    }
    case INPUT_REL_Y: {
        if (k_uptime_get() - comp->last_y_time > 50) {
            comp->carry_y = 0;
            comp->accel_rem_y = 0;
            comp->cursor_y_remainder = 0;
            comp->scroll_y_remainder = 0;
        }
        int32_t raw_y = event->value;
        int32_t y = apply_y_gain(comp, raw_y, scroll_mode);
        comp->last_raw_y = scroll_mode ? 0 : raw_y;
        int32_t smoothed_y = smooth(y, &comp->prev_y, &comp->prev2_y, &comp->prev3_y, &comp->prev4_y, &comp->prev5_y, &comp->prev6_y,
                   &comp->smooth_rem_y, &comp->last_y_time);
        event->value = scroll_mode ? smoothed_y
                                   : clamp_report(apply_accel(smoothed_y, &comp->accel_rem_y),
                                                  &comp->carry_y);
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
    static struct trackball_comp_state trackball_comp_state_##n;                                   \
    DEVICE_DT_INST_DEFINE(n, trackball_comp_init, NULL, &trackball_comp_state_##n, NULL,           \
                          POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT,                        \
                          &trackball_comp_driver_api);

DT_INST_FOREACH_STATUS_OKAY(TRACKBALL_COMP_INST)
