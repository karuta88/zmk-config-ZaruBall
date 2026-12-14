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
 * 5. Slip limiter (Y only, cursor mode): with the cover, slow vertical
 *    rolls stick for 0.3-0.5 s and then slip, so the cursor stops and
 *    jumps. The smoothing above only spans a few milliseconds and cannot
 *    bridge that. Once a stick has been seen mid-movement (Y silent for
 *    FILL_STALL_MS..FILL_REST_MS, then the same direction again), Y output
 *    is speed-limited: it goes into a bank released at about the average
 *    hand speed plus bank/FILL_CATCHUP_MS, so a slip is spread into the
 *    following stick instead of jumping. Total movement is kept.
 *    Starting from rest and continuous movement (no stick for
 *    FILL_CONTINUOUS_MS) are not limited, so flicks are not delayed;
 *    the first slip after rest therefore still jumps. Set
 *    FILL_LIMIT_FROM_REST to 1 to soften it too, at the cost of delaying
 *    short flicks from rest by roughly FILL_CATCHUP_REST_MS.
 *    Held counts are dropped on a direction change so the cursor turns
 *    at once. Cost: during stick-slip the cursor trails the ball and
 *    settles a little after the ball stops. Raise FILL_CATCHUP_MS (or
 *    lower FILL_RATE_MULT_X16) for smaller jumps but more trailing.
 *    Releases between sensor reports are driven by a timer that injects
 *    marker events (FILL_TICK_CODE) through the input device; they pass
 *    the transform/scaler untouched and are turned into Y movement here,
 *    so all state stays on the input thread.
 *    Set GAP_FILL_ENABLE to 0 to compare against the old behaviour.
 *
 * Scroll mode (param1 = 1, placed before the scroll mapper): constant
 * vertical gain plus smoothing only. No diagonal correction (that would
 * fight the axis lock) and no report cap (wheel units are small).
 * The slip limiter is off in scroll mode.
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
#include <zephyr/sys/util.h>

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

/* Per-report cap per axis; excess carries into the next report. */
#define REPORT_CAP 60

/* Dynamic-range compression curve (cursor mode): gain falls smoothly
 * with per-report magnitude, lifting small movements a little and
 * holding large ones back, so constant-speed rolls look even instead
 * of alternating between creeping and jumping.
 * ACCEL_GAIN_LOW at |v| <= ACCEL_V_LOW, 1.0x at ACCEL_V_MID,
 * ACCEL_GAIN_HIGH at |v| >= ACCEL_V_HIGH, linear in between. */
#define ACCEL_V_LOW 1
#define ACCEL_V_MID 6
#define ACCEL_V_HIGH 20
#define ACCEL_GAIN_LOW_X256 320  /* 1.25x */
#define ACCEL_GAIN_MID_X256 256  /* 1.0x */
#define ACCEL_GAIN_HIGH_X256 192 /* 0.75x */

/* Scroll mode vertical gain. */
#define SCROLL_Y_GAIN_X256 320 /* 1.25x */

/* Slip limiter (see 5. above). Units are output counts (what the host sees). */
#ifndef GAP_FILL_ENABLE
#define GAP_FILL_ENABLE 1
#endif
#define FILL_TICK_MS 8            /* release period between reports, ~BLE interval */
#ifndef FILL_STALL_MS
#define FILL_STALL_MS 40          /* Y silent at least this long = a stick */
#endif
#define FILL_REST_MS 800          /* ... longer than this = starting from rest */
#ifndef FILL_CONTINUOUS_MS
#define FILL_CONTINUOUS_MS 150    /* moving this long without a stick = unlimit */
#endif
#ifndef FILL_AVG_WINDOW_MS
#define FILL_AVG_WINDOW_MS 600    /* hand speed averaging window (sticks included) */
#endif
#ifndef FILL_RATE_MULT_X16
#define FILL_RATE_MULT_X16 16     /* release at 1.0x the average speed ... */
#endif
#ifndef FILL_CATCHUP_MS
#define FILL_CATCHUP_MS 500       /* ... plus bank/500ms, so nothing trails long */
#endif
#ifndef FILL_LIMIT_FROM_REST
#define FILL_LIMIT_FROM_REST 0    /* 1: also soften the first slip after rest */
#endif
#ifndef FILL_CATCHUP_REST_MS
#define FILL_CATCHUP_REST_MS 60   /* ... released over ~this (delays flicks a bit) */
#endif
#define FILL_RATE_MIN_Q12 410     /* never slower than 0.1 counts/ms */
#ifndef FILL_BANK_MAX
#define FILL_BANK_MAX 256         /* never hold back more than this */
#endif
#define FILL_UNLIMIT_TAU_MS 40    /* leaving the limiter: drain held counts over ~this */
#define FILL_REVERSE_MIN 2        /* opposite report this big = direction change */
#define FILL_TICK_CODE INPUT_REL_MISC

struct trackball_comp_state {
    int32_t last_y;
    int32_t y_remainder; /* fixed point, 1/256 count */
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
    /* slip limiter */
    const struct device *src_dev;
    struct k_work_delayable fill_work;
    int64_t fill_last_real_ms;
    int64_t fill_last_emit_ms;
    int64_t fill_run_start_ms; /* start of the current stick-free run */
    int32_t fill_avg_q12;      /* average hand speed, counts/ms * 4096 */
    int32_t fill_bank;         /* real counts received but not sent yet */
    int32_t fill_rem_q12;
    int32_t fill_dir;          /* direction of the current movement */
    bool fill_limited;
    bool fill_fresh;           /* no stick seen yet in this movement */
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

    int32_t scaled = y * gain_x256 + comp->y_remainder;
    int32_t result = scaled / 256;
    comp->y_remainder = scaled - result * 256;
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

#if GAP_FILL_ENABLE
static inline int32_t sign32(int32_t v) { return (v > 0) - (v < 0); }

/* Average hand speed, faded linearly over a window of silence. */
static int32_t fill_avg_now(const struct trackball_comp_state *comp, int64_t now) {
    int64_t gap = now - comp->fill_last_real_ms;
    if (gap >= FILL_AVG_WINDOW_MS) {
        return 0;
    }
    return (int32_t)((int64_t)comp->fill_avg_q12 * (FILL_AVG_WINDOW_MS - gap) /
                     FILL_AVG_WINDOW_MS);
}

/* Release part of the bank. Limited: about the average hand speed plus
 * bank/FILL_CATCHUP_MS. Not limited (left over after unlimiting): drain
 * over ~FILL_UNLIMIT_TAU_MS. On ticks at least one count goes out so the
 * tail always finishes. Anything above FILL_BANK_MAX goes out at once. */
static int32_t fill_release(struct trackball_comp_state *comp, int64_t now, bool tick) {
    int32_t step = (int32_t)CLAMP(now - comp->fill_last_emit_ms, 0, 2 * FILL_TICK_MS);
    comp->fill_last_emit_ms = now;
    int32_t held = abs(comp->fill_bank);
    if (held == 0) {
        comp->fill_rem_q12 = 0;
        return 0;
    }

    int64_t rate_q12; /* counts/ms * 4096 */
    if (comp->fill_limited) {
        int64_t base = (int64_t)abs(fill_avg_now(comp, now)) * FILL_RATE_MULT_X16 / 16;
        int32_t catchup = comp->fill_fresh ? FILL_CATCHUP_REST_MS : FILL_CATCHUP_MS;
        rate_q12 = MAX(base, FILL_RATE_MIN_Q12) + (int64_t)held * 4096 / catchup;
    } else {
        rate_q12 = (int64_t)held * 4096 / FILL_UNLIMIT_TAU_MS;
    }
    int64_t amount_q12 = rate_q12 * step + comp->fill_rem_q12;
    int32_t e = (int32_t)(amount_q12 / 4096);
    comp->fill_rem_q12 = (int32_t)(amount_q12 - (int64_t)e * 4096);

    if (e == 0 && tick) {
        e = 1;
    }
    if (held - e > FILL_BANK_MAX) {
        e = held - FILL_BANK_MAX;
    }
    if (e >= held) {
        e = held;
        comp->fill_rem_q12 = 0;
    }
    e *= sign32(comp->fill_bank);
    comp->fill_bank -= e;
    return e;
}

static void fill_reset(struct trackball_comp_state *comp) {
    k_work_cancel_delayable(&comp->fill_work);
    comp->fill_avg_q12 = 0;
    comp->fill_bank = 0;
    comp->fill_rem_q12 = 0;
    comp->fill_limited = false;
}

static void fill_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct trackball_comp_state *comp =
        CONTAINER_OF(dwork, struct trackball_comp_state, fill_work);
    const struct device *src = comp->src_dev;

    if (src != NULL) {
        /* Marker only; the amount is worked out on the input thread. */
        input_report(src, INPUT_EV_REL, FILL_TICK_CODE, 0, true, K_NO_WAIT);
    }
}

/* Real Y output in cursor mode: track the movement, decide whether to
 * limit, and return what to send now. */
static int32_t fill_on_real_y(struct trackball_comp_state *comp, const struct device *src,
                              int32_t out) {
    int64_t now = k_uptime_get();
    int64_t gap = now - comp->fill_last_real_ms;

    comp->src_dev = src;

    /* avg = avg * (1 - dt/window) + out/window: hand speed averaged over
     * the window, sticks included. */
    if (gap >= FILL_AVG_WINDOW_MS) {
        comp->fill_avg_q12 = 0;
    } else {
        comp->fill_avg_q12 = (int32_t)((int64_t)comp->fill_avg_q12 *
                                       (FILL_AVG_WINDOW_MS - gap) / FILL_AVG_WINDOW_MS);
    }
    comp->fill_avg_q12 += out * 4096 / FILL_AVG_WINDOW_MS;

    if (out != 0) {
        bool reversed = abs(out) >= FILL_REVERSE_MIN && comp->fill_dir != 0 &&
                        sign32(out) != comp->fill_dir;
        if (reversed || gap >= FILL_REST_MS || comp->fill_dir == 0) {
            /* Fresh movement: drop what is held so the cursor turns at
             * once, and do not limit (flicks from rest stay instant). */
            comp->fill_bank = 0;
            comp->fill_rem_q12 = 0;
            comp->fill_limited = FILL_LIMIT_FROM_REST;
            comp->fill_fresh = true;
            comp->fill_run_start_ms = now;
            comp->fill_dir = sign32(out);
        } else if (gap >= FILL_STALL_MS) {
            /* Same direction again after a stick: from here on, limit. */
            comp->fill_limited = true;
            comp->fill_fresh = false;
            comp->fill_run_start_ms = now;
        } else if (comp->fill_limited && now - comp->fill_run_start_ms >= FILL_CONTINUOUS_MS) {
            /* Moving steadily without sticking: stop limiting. */
            comp->fill_limited = false;
        }
    }
    comp->fill_last_real_ms = now;

    if (comp->fill_bank == 0) {
        comp->fill_last_emit_ms = now;
        comp->fill_rem_q12 = 0;
    }
    int32_t e;
    if (comp->fill_limited) {
        comp->fill_bank += out;
        e = fill_release(comp, now, false);
    } else {
        /* New counts go straight out; only a leftover bank drains. */
        e = out + fill_release(comp, now, false);
    }
    if (comp->fill_bank != 0) {
        k_work_reschedule(&comp->fill_work, K_MSEC(FILL_TICK_MS));
    }
    return e;
}

/* Injected marker: release held counts between sensor reports. */
static int fill_on_tick(struct trackball_comp_state *comp, struct input_event *event) {
    int32_t e = fill_release(comp, k_uptime_get(), true);

    if (comp->fill_bank != 0) {
        k_work_reschedule(&comp->fill_work, K_MSEC(FILL_TICK_MS));
    }
    if (e == 0) {
        return ZMK_INPUT_PROC_STOP;
    }
    event->code = INPUT_REL_Y;
    event->value = e;
    event->sync = 1;
    return ZMK_INPUT_PROC_CONTINUE;
}
#endif /* GAP_FILL_ENABLE */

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
        int32_t x = event->value;
        if (!scroll_mode && abs(comp->last_y) > abs(x)) {
            x -= DIAG_CORRECTION_SIGN * comp->last_y * DIAG_NUM / DIAG_DEN;
        }
        int32_t smoothed_x = smooth(x, &comp->prev_x, &comp->prev2_x, &comp->prev3_x, &comp->prev4_x, &comp->prev5_x, &comp->prev6_x,
                   &comp->smooth_rem_x, &comp->last_x_time);
        event->value = scroll_mode ? smoothed_x
                                   : clamp_report(apply_accel(smoothed_x, &comp->accel_rem_x),
                                                  &comp->carry_x);
        break;
    }
    case INPUT_REL_Y: {
        int32_t y = apply_y_gain(comp, event->value, scroll_mode);
        comp->last_y = y;
        int32_t smoothed_y = smooth(y, &comp->prev_y, &comp->prev2_y, &comp->prev3_y, &comp->prev4_y, &comp->prev5_y, &comp->prev6_y,
                   &comp->smooth_rem_y, &comp->last_y_time);
        event->value = scroll_mode ? smoothed_y
                                   : clamp_report(apply_accel(smoothed_y, &comp->accel_rem_y),
                                                  &comp->carry_y);
#if GAP_FILL_ENABLE
        if (!scroll_mode) {
            event->value = fill_on_real_y(comp, event->dev, event->value);
        }
#endif
        break;
    }
#if GAP_FILL_ENABLE
    case FILL_TICK_CODE:
        if (scroll_mode) {
            /* Switched to scrolling mid-fill: drop the rest. */
            fill_reset(comp);
            return ZMK_INPUT_PROC_STOP;
        }
        return fill_on_tick(comp, event);
#endif
    default:
        break;
    }

    return ZMK_INPUT_PROC_CONTINUE;
}

static int trackball_comp_init(const struct device *dev) {
#if GAP_FILL_ENABLE
    struct trackball_comp_state *comp = dev->data;
    k_work_init_delayable(&comp->fill_work, fill_work_handler);
#endif
    return 0;
}

static struct zmk_input_processor_driver_api trackball_comp_driver_api = {
    .handle_event = trackball_comp_handle_event,
};

#define TRACKBALL_COMP_INST(n)                                                                     \
    static struct trackball_comp_state trackball_comp_state_##n;                                   \
    DEVICE_DT_INST_DEFINE(n, trackball_comp_init, NULL, &trackball_comp_state_##n, NULL,           \
                          POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT,                        \
                          &trackball_comp_driver_api);

DT_INST_FOREACH_STATUS_OKAY(TRACKBALL_COMP_INST)
