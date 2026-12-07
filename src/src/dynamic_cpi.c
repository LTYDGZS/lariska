/*
 * Dynamic CPI (gear) switching -- instantaneous-speed driven, hard switch
 *
 * Design rules (mandatory):
 *   1. Trigger uses instantaneous speed only. No EMA, no moving average,
 *      no filtering whatsoever.
 *   2. Narrow hysteresis: up-threshold and down-threshold differ slightly
 *      to stop borderline oscillation. Width is a tunable parameter.
 *   3. Hard switch: once the threshold is crossed, the very next packet
 *      arrives with the new CPI already applied. No S-curve, no blend.
 *   4. Multi-gear: up to DCP_MAX_GEARS gears, each CPI independently
 *      configurable, non-doubling spacing.
 *   5. No retro-correction: switching only scales FUTURE displacement.
 *      Never compensate, interpolate or replay already-sent motion.
 *   6. Mutual exclusion: the host-side pointer acceleration
 *      (Windows "Enhance pointer precision") MUST be disabled, otherwise
 *      two nonlinear mappings stack. See DCP_HOST_ACCEL_MUST_BE_OFF.
 *
 * NOTE: this file is standalone; it does not replace threshold_accel.c.
 *       Enable it by adding the node to the overlay and putting
 *       &dynamic_cpi into the input-processors chain instead of (or
 *       before) &threshold_accel.
 */

#define DT_DRV_COMPAT zmk_input_processor_dynamic_cpi

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/time_units.h>
#include <paw3395.h>
#include <drivers/input_processor.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <string.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define DCP_MAX_GEARS 4

/* Host-side acceleration must be OFF while this processor is active:
 * Windows: Control Panel > Mouse > Pointer Options >
 *          uncheck "Enhance pointer precision", slider at 6/11.
 * Two nonlinear mappings stacked would make the feel unpredictable. */
#define DCP_HOST_ACCEL_MUST_BE_OFF 1

/* ------------------------------------------------------------------ */

struct dcp_rt {
    int32_t gears;       /* active gear count, 1..4 */
    int32_t cpi[4];      /* CPI per gear */
    int32_t up[3];       /* up thresholds, signed Q? -> 0.01 counts/ms */
    int32_t hyst;        /* hysteresis width, 0.01 counts/ms */
    int32_t vmin;        /* below this (0.01 counts/ms) no switching */
};

/* "extreme responsiveness" defaults, see doc block at end of file */
static struct dcp_rt g_dcp = {
    .gears = 3,
    .cpi = {800, 1200, 1600, 2000},
    .up = {200, 600, 1200}, /* 2.00 / 6.00 / 12.00 counts/ms */
    .hyst = 50,             /* 0.50 counts/ms */
    .vmin = 30,             /* 0.30 counts/ms */
};

static struct dcp_rt g_dcp_defaults;
static int32_t g_cur_gear;
static int32_t g_applied_cpi;

/* ------------------------------------------------------------------ */
/* integer sqrt                                                        */
/* ------------------------------------------------------------------ */

static uint32_t dcp_isqrt(uint32_t v) {
    uint32_t r = 0;
    uint32_t bit = 1u << 30;

    while (bit > v) {
        bit >>= 2;
    }
    while (bit != 0) {
        if (v >= r + bit) {
            v -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    return r;
}

/* ------------------------------------------------------------------ */
/* hard CPI switch                                                     */
/* ------------------------------------------------------------------ */

static void dcp_apply_cpi(int32_t cpi) {
    const struct device *dev = DEVICE_DT_GET(DT_NODELABEL(mou0));

    if (!dev || !device_is_ready(dev)) {
        return;
    }
    if (cpi == g_applied_cpi) {
        return;
    }

    struct sensor_value v = {.val1 = cpi, .val2 = 0};
    if (sensor_attr_set(dev, SENSOR_CHAN_ALL, (enum sensor_attribute)PAW3395_ATTR_CPI, &v) == 0) {
        g_applied_cpi = cpi;
    }
}

/* ------------------------------------------------------------------ */
/* gear selection                                                      */
/* ------------------------------------------------------------------ */

/* v01 = instantaneous speed in 0.01 counts/ms */
static int32_t dcp_gear_for(int32_t v01, int32_t cur) {
    int32_t gears = g_dcp.gears;
    int32_t next = cur;

    if (gears < 1) {
        gears = 1;
    } else if (gears > DCP_MAX_GEARS) {
        gears = DCP_MAX_GEARS;
    }

    /* low-speed guard: no decision below vmin (avoids divide-by-noise) */
    if (v01 < g_dcp.vmin) {
        return cur;
    }

    /* upshift one gear at a time, hard */
    while (next < gears - 1 && v01 >= g_dcp.up[next]) {
        next++;
    }

    /* downshift uses up[i] - hyst: narrow hysteresis band */
    while (next > 0 && v01 <= (g_dcp.up[next - 1] - g_dcp.hyst)) {
        next--;
    }

    return next;
}

/* ------------------------------------------------------------------ */
/* input processor                                                     */
/* ------------------------------------------------------------------ */

struct dcp_data {
    int32_t last_x;
    int32_t last_y;
    uint32_t last_cyc;
};

static int dcp_handle_event(const struct device *dev, struct input_event *event, uint32_t param1,
                            uint32_t param2, struct zmk_input_processor_state *state) {
    struct dcp_data *d = dev->data;

    ARG_UNUSED(param1);
    ARG_UNUSED(param2);
    ARG_UNUSED(state);

    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }
    if (event->code != INPUT_REL_X && event->code != INPUT_REL_Y) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    if (event->code == INPUT_REL_X) {
        d->last_x = event->value;
    } else {
        d->last_y = event->value;
    }

    /* --- exact dt from hardware cycle counter (no tick counting) --- */
    uint32_t now = k_cycle_get_32();
    uint32_t delta = now - d->last_cyc;
    d->last_cyc = now;

    uint32_t dt_us = k_cyc_to_us_floor32(delta);
    if (dt_us < 200) {
        dt_us = 200; /* clamp: sub-200us is noise, avoids speed explosion */
    } else if (dt_us > 100000) {
        dt_us = 1000;
    }

    int32_t a = d->last_x;
    int32_t b = d->last_y;
    uint32_t mag = dcp_isqrt((uint32_t)(a * a) + (uint32_t)(b * b));

    if (mag == 0) {
        return ZMK_INPUT_PROC_CONTINUE; /* no motion -> no decision */
    }

    /* instantaneous speed: counts/ms * 100 */
    int32_t v01 = (int32_t)(((uint64_t)mag * 100000u) / dt_us);

    int32_t next = dcp_gear_for(v01, g_cur_gear);
    if (next != g_cur_gear) {
        g_cur_gear = next;
        /* hard switch: affects only future displacement, no retro-correction */
        dcp_apply_cpi(g_dcp.cpi[next]);
    }

    return ZMK_INPUT_PROC_CONTINUE;
}

static const struct zmk_input_processor_driver_api dcp_driver_api = {
    .handle_event = dcp_handle_event,
};

/* ------------------------------------------------------------------ */
/* runtime configuration (shared console with threshold_accel)         */
/* ------------------------------------------------------------------ */

bool dcp_set(const char *name, int32_t v) {
    if (!strcmp(name, "gears")) {
        g_dcp.gears = v;
    } else if (!strcmp(name, "cpi0")) {
        g_dcp.cpi[0] = v;
    } else if (!strcmp(name, "cpi1")) {
        g_dcp.cpi[1] = v;
    } else if (!strcmp(name, "cpi2")) {
        g_dcp.cpi[2] = v;
    } else if (!strcmp(name, "cpi3")) {
        g_dcp.cpi[3] = v;
    } else if (!strcmp(name, "dup1")) {
        g_dcp.up[0] = v;
    } else if (!strcmp(name, "dup2")) {
        g_dcp.up[1] = v;
    } else if (!strcmp(name, "dup3")) {
        g_dcp.up[2] = v;
    } else if (!strcmp(name, "chyst")) {
        g_dcp.hyst = v;
    } else if (!strcmp(name, "cvmin")) {
        g_dcp.vmin = v;
    } else if (!strcmp(name, "cdpi")) {
        /* force current gear CPI right now (manual override) */
        g_applied_cpi = -1;
        dcp_apply_cpi(v);
    } else {
        return false;
    }
    return true;
}

void dcp_print(void) {
#if DT_NODE_EXISTS(DT_NODELABEL(cdc_acm_uart0))
    const struct device *uart = DEVICE_DT_GET(DT_NODELABEL(cdc_acm_uart0));
    char buf[96];
    int n = 0;

#define P(s)                                                                                       \
    do {                                                                                           \
        const char *q = s;                                                                         \
        while (*q && n < (int)sizeof(buf) - 1) {                                                   \
            buf[n++] = *q++;                                                                       \
        }                                                                                          \
    } while (0)
#define PI(v)                                                                                      \
    do {                                                                                           \
        int32_t x = (v);                                                                           \
        char t[12];                                                                                \
        int i = 0;                                                                                 \
        if (x < 0) {                                                                               \
            P("-");                                                                                \
            x = -x;                                                                                \
        }                                                                                          \
        do {                                                                                       \
            t[i++] = '0' + (x % 10);                                                               \
            x /= 10;                                                                               \
        } while (x && i < 11);                                                                     \
        while (i-- && n < (int)sizeof(buf) - 1) {                                                  \
            buf[n++] = t[i];                                                                       \
        }                                                                                          \
    } while (0)

    P(" gears=");
    PI(g_dcp.gears);
    P(" cpi0=");
    PI(g_dcp.cpi[0]);
    P(" cpi1=");
    PI(g_dcp.cpi[1]);
    P(" cpi2=");
    PI(g_dcp.cpi[2]);
    P(" cpi3=");
    PI(g_dcp.cpi[3]);
    P(" dup1=");
    PI(g_dcp.up[0]);
    P(" dup2=");
    PI(g_dcp.up[1]);
    P(" dup3=");
    PI(g_dcp.up[2]);
    P(" chyst=");
    PI(g_dcp.hyst);
    P(" cvmin=");
    PI(g_dcp.vmin);
    P(" cgear=");
    PI(g_cur_gear);
    P("\r\n");

    for (int i = 0; i < n; i++) {
        uart_poll_out(uart, buf[i]);
    }
#undef P
#undef PI
#endif
}

void dcp_reset_defaults(void) { g_dcp = g_dcp_defaults; }

/* ------------------------------------------------------------------ */
/* device init                                                         */
/* ------------------------------------------------------------------ */

#define DCP_INST(n)                                                                                \
    static struct dcp_data dcp_data_##n;                                                           \
    static int dcp_init_##n(const struct device *dev) {                                            \
        ARG_UNUSED(dev);                                                                           \
        g_dcp_defaults = g_dcp;                                                                    \
        g_cur_gear = 0;                                                                            \
        g_applied_cpi = g_dcp.cpi[0];                                                              \
        return 0;                                                                                  \
    }                                                                                              \
    DEVICE_DT_INST_DEFINE(n, dcp_init_##n, NULL, &dcp_data_##n, NULL, POST_KERNEL,                 \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &dcp_driver_api);

DT_INST_FOREACH_STATUS_OKAY(DCP_INST)

/*
 * ==== Parameter reference ====
 *
 * gears   Number of active gears.
 *         Larger -> finer speed tracking, more segment feel.
 *         Smaller -> simpler, fewer transitions.
 *
 * cpi0..3 CPI of each gear (must be ascending).
 *         Bigger spread -> bigger cursor jump per gear change (more
 *         pronounced "gear step"), bigger speed range covered.
 *         Small spread -> smoother progression, weaker effect.
 *
 * dup1..3 Upshift thresholds, unit 0.01 counts/ms.
 *         Lower  -> gears engage earlier: very responsive but twitchy,
 *                   normal aiming may already sit in gear 2/3.
 *         Higher -> only fast flicks engage: stable but less "instant".
 *
 * chyst   Hysteresis width, unit 0.01 counts/ms.
 *         Downshift happens at dup[i] - chyst.
 *         Too small -> borderline oscillation (gear flapping) -> visible
 *                     speed flicker at the cursor.
 *         Too large -> gear stays up after slowing down -> sluggish return.
 *
 * cvmin   Low-speed gate, unit 0.01 counts/ms.
 *         Below it no switching at all. Keeps near-zero motion from
 *         triggering gear changes from sensor noise / single counts.
 *         Raise it if micro-aim jitters between gears.
 *
 * ==== Numerical stability at low speed ====
 *   - dt clamped to >= 200us  -> speed cannot explode when two packets
 *     arrive almost simultaneously
 *   - dt > 100ms treated as 1ms (first packet after a pause)
 *   - mag == 0 -> early return, no decision at all
 *   - v01 is integer, so no division by zero and no float
 *   - cvmin gate absorbs sub-threshold noise
 *
 * ==== "Extreme responsiveness" defaults ====
 *   gears = 3
 *   cpi   = 800 / 1200 / 1600
 *   dup1  = 2.00 counts/ms   (~4.2 cm/s @1200cpi)
 *   dup2  = 6.00 counts/ms   (~12.7 cm/s)
 *   chyst = 0.50 counts/ms   (~1.1 cm/s)
 *   cvmin = 0.30 counts/ms
 *
 *   Side effects:
 *   - Noticeable "gear steps": cursor velocity jumps discretely at each
 *     threshold instead of ramping.
 *   - Boundary flicker if you hover exactly at a threshold; chyst=0.5 is
 *     the practical minimum with 1000Hz polling. Drop below it only if
 *     you accept visible oscillation.
 *   - Because there is no smoothing at all, single noisy packets can
 *     cause a one-packet gear change; cvmin is the only defence.
 *   - Combined with host-side acceleration ON this will feel chaotic;
 *     DCP_HOST_ACCEL_MUST_BE_OFF must hold.
 *
 * ==== Host side requirement ====
 *   Windows: Mouse > Pointer Options
 *     - speed slider at 6/11 (center)
 *     - "Enhance pointer precision" UNCHECKED
 *   Otherwise two nonlinear mappings stack and the feel is unpredictable.
 */
