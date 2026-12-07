/*
 * Mouse input processor -- 3-stage speed thresholds + smoothed gain follower
 *
 * Speed per packet from a hardware cycle-counter timestamp:
 *   v = sqrt(dx^2 + dy^2) / dt      [unit: 0.01 counts/ms]
 *
 * Stage gain (pure function of speed):
 *   v <  t1            -> x1.00
 *   t1 <= v < t2       -> k1
 *   t2 <= v < t3       -> k2
 *   v >= t3            -> k3
 *
 * ramp = 1 interpolates linearly between the control points so the change is
 * continuous rather than a jump.
 *
 * The stage gain then goes through a one-pole (first-order IIR) follower:
 *   cur += (stage - cur) >> softup     when rising
 *   cur += (stage - cur) >> softdown   when falling
 * softup / softdown are plain "softness" numbers: 0 = instant, higher = the
 * change happens more slowly. Splitting them gives an asymmetric feel
 * (fast attack, longer release = glide).
 *
 * mouseaccel and mousespeed are applied AFTER the follower: they are plain
 * global multipliers and must not be smoothed by it.
 *
 * X and Y of one poll share one dt and one gain, otherwise the second axis
 * would get a hugely overestimated speed and run faster than the first.
 *
 * maxdelta caps the per-report delta so a big gain cannot flood the OS
 * (which can make the Windows shell stutter). The excess stays in the
 * remainder, so no motion is lost.
 *
 * All tunables are hundredths fixed point; the console accepts decimals.
 * Saves are deferred 8s and limited to one per 15s because a flash write
 * stalls the CPU and can drop USB HID reports.
 */

#define DT_DRV_COMPAT zmk_input_processor_threshold_accel

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/settings/settings.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/time_units.h>
#include <paw3395.h>
#include <drivers/input_processor.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <string.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define TA_Q8 256
#define TA_MAX_ST 3

struct ta_rt {
    int32_t mousespeed; /* 100 = 1.00x */
    int32_t mouseaccel; /* 100 = 1.00x */
    int32_t nstage;     /* 1..3 */
    int32_t dz;         /* dead zone: below it the gain is lo */
    int32_t lo;         /* gain below the dead zone, 100 = 1.00x, may be < 100 */
    int32_t o[TA_MAX_ST]; /* offsets, measured after the dead zone */
    int32_t kg[TA_MAX_ST];
    int32_t ramp;
    int32_t softup;   /* rising smoothing: 0 = instant */
    int32_t softdown; /* falling smoothing: 0 = instant */
    int32_t filter;   /* 0 = low-pass, 1 = high-pass (baseline 1.0), 2 = off */
    int32_t maxdelta;
    int32_t dpi;
    int32_t scroll;
};

static struct ta_rt g_rt = {
    .mousespeed = 100,
    .mouseaccel = 100,
    .nstage = 3,
    .dz = 20,                  /* 0.20 counts/ms dead zone */
    .lo = 70,                  /* x0.70 at crawl speed: finer aim */
    .o = {30, 380, 1180},      /* offsets after the dead zone */
    .kg = {200, 250, 400},     /* x2.00 x2.50 x4.00 */
    .ramp = 1,
    .softup = 2,
    .softdown = 1,           /* quicker release: less glide */
    .filter = 0,
    .maxdelta = 127,
    .dpi = 1200,
    .scroll = 100,
};

static struct ta_rt g_defaults;
static int64_t g_last_save_ms;
static bool g_dirty;
static int32_t g_applied_cpi = -1;
static int32_t g_cur_gain_q8 = TA_Q8;
static int32_t g_live_v;
static int32_t g_live_g = 100;
static int32_t g_hp;       /* high-pass state, Q8 gain deviation */
static int32_t g_hp_prev;  /* previous target, Q8 */

uint8_t ta_btn_map[5] = {1, 2, 3, 4, 5};

/* ------------------------------------------------------------------ */
/* persistence                                                         */
/* ------------------------------------------------------------------ */

static void ta_save_now(void);
static void ta_save_work_handler(struct k_work *work);

static K_WORK_DELAYABLE_DEFINE(ta_save_work, ta_save_work_handler);

static void ta_save_work_handler(struct k_work *work) {
    ARG_UNUSED(work);

    int64_t now = k_uptime_get();
    if (now - g_last_save_ms < 15000) {
        k_work_reschedule(&ta_save_work, K_MSEC(15000 - (now - g_last_save_ms)));
        return;
    }
    if (!g_dirty) {
        return;
    }
    g_dirty = false;
    g_last_save_ms = now;
    ta_save_now();
}

static void ta_save_now(void) { settings_save_one("ta/rt", &g_rt, sizeof(g_rt)); }

static void ta_save_deferred(void) {
    g_dirty = true;
    k_work_reschedule(&ta_save_work, K_MSEC(8000));
}

static int ta_settings_load_cb(const char *name, size_t len, settings_read_cb read_cb,
                               void *cb_arg) {
    const char *next;

    if (settings_name_steq(name, "rt", &next) && !next) {
        if (len != sizeof(struct ta_rt)) {
            return -EINVAL;
        }
        if (read_cb(cb_arg, &g_rt, sizeof(g_rt)) < 0) {
            return -EIO;
        }
        if (g_rt.nstage < 1 || g_rt.nstage > TA_MAX_ST || g_rt.dpi <= 0 || g_rt.dpi > 40000 ||
            g_rt.scroll <= 0 || g_rt.mousespeed <= 0 || g_rt.mouseaccel <= 0) {
            g_rt = g_defaults;
        }
        g_applied_cpi = -1;
        return 0;
    }
    return -ENOENT;
}

SETTINGS_STATIC_HANDLER_DEFINE(ta_cfg, "ta", NULL, ta_settings_load_cb, NULL, NULL);

/* ------------------------------------------------------------------ */
/* sensor                                                              */
/* ------------------------------------------------------------------ */

static bool ta_write_cpi(int32_t cpi) {
    const struct device *dev = DEVICE_DT_GET(DT_NODELABEL(mou0));

    if (!dev || !device_is_ready(dev)) {
        return false;
    }
    if (cpi == g_applied_cpi) {
        return true;
    }

    struct sensor_value v = {.val1 = cpi, .val2 = 0};
    if (sensor_attr_set(dev, SENSOR_CHAN_ALL, (enum sensor_attribute)PAW3395_ATTR_CPI, &v) == 0) {
        g_applied_cpi = cpi;
        return true;
    }
    return false;
}

static void ta_dpi_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    ta_write_cpi(g_rt.dpi);
}

static K_WORK_DELAYABLE_DEFINE(ta_dpi_work, ta_dpi_work_handler);

/* ------------------------------------------------------------------ */
/* integer sqrt                                                        */
/* ------------------------------------------------------------------ */

static uint32_t ta_isqrt(uint32_t v) {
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
/* stage gain (no global multipliers here)                             */
/* ------------------------------------------------------------------ */

static int ta_stage_of(int32_t ve) {
    int n = g_rt.nstage;
    int i = 0;

    if (n < 1) {
        n = 1;
    } else if (n > TA_MAX_ST) {
        n = TA_MAX_ST;
    }

    while (i < n && ve >= g_rt.o[i]) {
        i++;
    }
    return i;
}

static int32_t ta_stage_gain_q8(int32_t ve) {
    int n = g_rt.nstage;
    int st;
    int64_t g;

    if (n < 1) {
        n = 1;
    } else if (n > TA_MAX_ST) {
        n = TA_MAX_ST;
    }

    if (ve < 0) {
        ve = 0;
    }

    st = ta_stage_of(ve);

    int64_t lg = (int64_t)g_rt.lo * TA_Q8 / 100;
    if (lg < 1) {
        lg = 1;
    }

    if (g_rt.ramp == 0) {
        g = (st == 0) ? lg : (int64_t)g_rt.kg[st - 1] * TA_Q8 / 100;
    } else {
        int32_t x0 = (st == 0) ? 0 : g_rt.o[st - 1];
        int64_t g0 = (st == 0) ? lg : (int64_t)g_rt.kg[st - 1] * TA_Q8 / 100;

        if (st >= n) {
            g = g0;
        } else {
            int32_t x1 = g_rt.o[st];
            int64_t g1 = (int64_t)g_rt.kg[st] * TA_Q8 / 100;

            if (x1 <= x0) {
                g = g1;
            } else {
                int64_t t = (int64_t)(ve - x0) * TA_Q8 / (x1 - x0);
                if (t < 0) {
                    t = 0;
                } else if (t > TA_Q8) {
                    t = TA_Q8;
                }
                g = g0 + (g1 - g0) * t / TA_Q8;
            }
        }
    }

    if (g < 1) {
        g = 1;
    }
    if (g > 65536) {
        g = 65536;
    }
    return (int32_t)g;
}

/* approximate g^(a/100) in Q8, a = 0..400. No floating point.
 * Uses log2 decomposition: g = 256 * 2^sh * (1 + f/256). */
static int32_t ta_pow_q8(int32_t g, int32_t a) {
    if (a == 100) {
        return g;
    }
    if (a <= 0) {
        return TA_Q8;
    }
    if (g < 1) {
        g = 1;
    }

    int32_t x = g;
    int32_t sh = 0; /* g == 256 * 2^sh * (1 + f/256) */

    while (x >= 512) {
        x >>= 1;
        sh++;
    }
    while (x < 256) {
        x <<= 1;
        sh--;
    }

    /* log2(g) in Q16 : (sh << 16) + fraction */
    int32_t f = x - 256; /* 0..255 */
    int64_t log2q16 = ((int64_t)sh << 16) + (((int64_t)f << 16) / 256);

    /* multiply the exponent, then rebuild 2^(e) */
    int64_t e = log2q16 * a / 100;
    int32_t esh = (int32_t)(e >> 16);
    int32_t efrac = (int32_t)(e & 0xFFFF); /* 0..65535 */

    /* 2^efrac/65536 approximated linearly: 1 + frac */
    int64_t mant = TA_Q8 + ((int64_t)efrac * TA_Q8 / 65536);

    /* apply 2^esh by shifting */
    if (esh > 0) {
        if (esh > 8) {
            return 65536;
        }
        mant <<= esh;
    } else if (esh < 0) {
        if (esh < -8) {
            return 1;
        }
        mant >>= (-esh);
    }

    if (mant < 1) {
        mant = 1;
    }
    if (mant > 65536) {
        mant = 65536;
    }
    return (int32_t)mant;
}

/* ------------------------------------------------------------------ */
/* input processor                                                     */
/* ------------------------------------------------------------------ */

struct ta_data {
    int32_t rem_x;
    int32_t rem_y;
    int32_t rem_wheel;
    int32_t last_x;
    int32_t last_y;
    uint32_t last_cyc;
    int32_t last_gain;
    bool gain_valid;
};

static int32_t ta_scale(int32_t val, int32_t g, int32_t *rem) {
    int32_t lim = g_rt.maxdelta;

    if (lim < 1) {
        lim = 127;
    }
    if (lim > 32767) {
        lim = 32767;
    }

    if (val > 1024) {
        val = 1024;
    } else if (val < -1024) {
        val = -1024;
    }

    int64_t num = (int64_t)val * g + *rem;
    int32_t out = (int32_t)(num / TA_Q8);
    *rem = (int32_t)(num - (int64_t)out * TA_Q8);

    if (out > lim) {
        *rem += (int32_t)(((int64_t)(out - lim)) * TA_Q8);
        out = lim;
    } else if (out < -lim) {
        *rem += (int32_t)(((int64_t)(out + lim)) * TA_Q8);
        out = -lim;
    }

    return out;
}

static int ta_handle_event(const struct device *dev, struct input_event *event, uint32_t param1,
                           uint32_t param2, struct zmk_input_processor_state *state) {
    struct ta_data *d = dev->data;

    ARG_UNUSED(param1);
    ARG_UNUSED(param2);
    ARG_UNUSED(state);

    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    if (event->code == INPUT_REL_WHEEL || event->code == INPUT_REL_HWHEEL) {
        int32_t v = event->value;

        if (v == 0 || g_rt.scroll == 100) {
            return ZMK_INPUT_PROC_CONTINUE;
        }
        int32_t scaled = v * g_rt.scroll + d->rem_wheel;
        int32_t out = scaled / 100;
        d->rem_wheel = scaled - out * 100;
        event->value = (int16_t)out;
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

    uint32_t now = k_cycle_get_32();
    uint32_t delta = now - d->last_cyc;
    uint32_t dt_us = k_cyc_to_us_floor32(delta);

    int32_t g;

    /* one poll cycle shares dt and gain between both axes */
    if (dt_us < 250 && d->gain_valid) {
        g = d->last_gain;
    } else {
        d->last_cyc = now;

        if (dt_us < 200) {
            dt_us = 200;
        } else if (dt_us > 100000) {
            dt_us = 1000;
        }

        int32_t a = d->last_x;
        int32_t b = d->last_y;
        uint32_t mag = ta_isqrt((uint32_t)(a * a) + (uint32_t)(b * b));

        if (mag == 0) {
            return ZMK_INPUT_PROC_CONTINUE;
        }

        int32_t v = (int32_t)(((uint64_t)mag * 100000u) / dt_us);
        if (v < 0) {
            v = 0;
        }

        /* dead zone: below dz nothing is accelerated at all */
        int32_t ve = v - g_rt.dz;
        if (ve < 0) {
            ve = 0;
        }

        int32_t target = (v < g_rt.dz) ? (int32_t)((int64_t)g_rt.lo * TA_Q8 / 100)
                                       : ta_stage_gain_q8(ve);
        if (target < 1) {
            target = 1;
        }

        if (g_rt.filter == 0) {
            /* low-pass: gain follows its target, both directions.
             * The slower the hand moves, the faster the gain is allowed to
             * fall back, so deceleration is tracked more tightly than
             * acceleration. */
            int32_t su = g_rt.softup;
            int32_t sd = g_rt.softdown;

            if (target < g_cur_gain_q8) {
                int32_t slow_ref = g_rt.dz + g_rt.o[0];
                if (slow_ref > 0 && v < slow_ref) {
                    sd -= 1; /* crawling: drop faster */
                    if (v * 2 < slow_ref) {
                        sd -= 1; /* very slow: drop even faster */
                    }
                }
                if (sd < 0) {
                    sd = 0;
                }
            }

            int32_t sh = (target > g_cur_gain_q8) ? su : sd;
            if (sh > 0) {
                if (sh > 8) {
                    sh = 8;
                }
                g_cur_gain_q8 += (target - g_cur_gain_q8) >> sh;
            } else {
                g_cur_gain_q8 = target;
            }
            g = g_cur_gain_q8;
        } else if (g_rt.filter == 1) {
            /* high-pass around a 1.0x baseline:
             *   hp += (target - target_prev) - hp/2^sh
             *   gain = 1.0 + hp
             * reacts to changes only; a steady speed falls back to 1.0x. */
            int32_t sh = g_rt.softup;
            if (sh < 1) {
                sh = 1;
            } else if (sh > 8) {
                sh = 8;
            }
            int32_t d = target - g_hp_prev;
            g_hp_prev = target;
            g_hp += d - (g_hp >> sh);
            g = TA_Q8 + g_hp;
            if (g < 1) {
                g = 1;
            }
        } else {
            g = target; /* no filtering */
        }

        /* global multipliers AFTER the filter.
         * mouseaccel is non-linear: it raises the gain to a power, so 1.00
         * keeps the curve, >1.00 bends it up, <1.00 flattens it.
         * mousespeed stays a plain linear multiplier. */
        g = ta_pow_q8(g, g_rt.mouseaccel);
        g = (int32_t)(((int64_t)g * g_rt.mousespeed) / 100);

        if (g < 1) {
            g = 1;
        }
        if (g > 98304) {
            g = 98304; /* 384x */
        }

        d->last_gain = g;
        d->gain_valid = true;

        g_live_v = v > 100000 ? 100000 : v;
        g_live_g = (int32_t)((int64_t)g * 100 / TA_Q8);
        if (g_live_g < 1) {
            g_live_g = 1;
        }
    }

    if (event->code == INPUT_REL_X) {
        event->value = (int16_t)ta_scale(event->value, g, &d->rem_x);
    } else {
        event->value = (int16_t)ta_scale(event->value, g, &d->rem_y);
    }

    return ZMK_INPUT_PROC_CONTINUE;
}

static const struct zmk_input_processor_driver_api ta_driver_api = {
    .handle_event = ta_handle_event,
};

/* ------------------------------------------------------------------ */
/* serial console                                                      */
/* ------------------------------------------------------------------ */

#if DT_NODE_EXISTS(DT_NODELABEL(cdc_acm_uart0))
#define TA_HAS_CDC 1
#else
#define TA_HAS_CDC 0
#endif

#if TA_HAS_CDC
static const struct device *const ta_uart = DEVICE_DT_GET(DT_NODELABEL(cdc_acm_uart0));

static void ta_puts(const char *s) {
    while (*s) {
        uart_poll_out(ta_uart, *s++);
    }
}

static void ta_put_int(int32_t v) {
    char b[12];
    int i = 0;
    bool neg = v < 0;

    if (neg) {
        v = -v;
    }
    do {
        b[i++] = '0' + (v % 10);
        v /= 10;
    } while (v && i < 11);

    if (neg) {
        ta_puts("-");
    }
    while (i--) {
        uart_poll_out(ta_uart, b[i]);
    }
}

static void ta_put_fix2(int32_t v) {
    bool neg = v < 0;

    if (neg) {
        v = -v;
    }
    ta_put_int(v / 100);
    ta_puts(".");
    int32_t f = v % 100;
    if (f < 10) {
        ta_puts("0");
    }
    ta_put_int(f);
}

static void ta_print_cfg(void) {
    ta_puts("nstage=");
    ta_put_int(g_rt.nstage);
    ta_puts(" dz=");
    ta_put_fix2(g_rt.dz);
    ta_puts(" lo=");
    ta_put_fix2(g_rt.lo);
    for (int i = 0; i < TA_MAX_ST; i++) {
        ta_puts(" o");
        ta_put_int(i + 1);
        ta_puts("=");
        ta_put_fix2(g_rt.o[i]);
        ta_puts(" k");
        ta_put_int(i + 1);
        ta_puts("=");
        ta_put_fix2(g_rt.kg[i]);
    }
    ta_puts(" ramp=");
    ta_put_int(g_rt.ramp);
    ta_puts(" softup=");
    ta_put_int(g_rt.softup);
    ta_puts(" softdown=");
    ta_put_int(g_rt.softdown);
    ta_puts(" filter=");
    ta_put_int(g_rt.filter);
    ta_puts(" mousespeed=");
    ta_put_fix2(g_rt.mousespeed);
    ta_puts(" mouseaccel=");
    ta_put_fix2(g_rt.mouseaccel);
    ta_puts(" maxdelta=");
    ta_put_int(g_rt.maxdelta);
    ta_puts(" dpi=");
    ta_put_int(g_rt.dpi);
    ta_puts(" scroll=");
    ta_put_fix2(g_rt.scroll);
    ta_puts("\r\n");
}

static bool ta_parse_fix2(const char *s, int32_t *out) {
    bool neg = false;
    int32_t ip = 0, fp = 0, fd = 0;

    while (*s == ' ') {
        s++;
    }
    if (*s == '-') {
        neg = true;
        s++;
    } else if (*s == '+') {
        s++;
    }
    if (*s < '0' || *s > '9') {
        return false;
    }
    while (*s >= '0' && *s <= '9') {
        ip = ip * 10 + (*s - '0');
        if (ip > 2000000) {
            ip = 2000000;
        }
        s++;
    }
    if (*s == '.') {
        s++;
        while (*s >= '0' && *s <= '9' && fd < 2) {
            fp = fp * 10 + (*s - '0');
            fd++;
            s++;
        }
        while (fd < 2) {
            fp *= 10;
            fd++;
        }
    }
    *out = ip * 100 + fp;
    if (neg) {
        *out = -*out;
    }
    return true;
}

static bool ta_set(const char *name, int32_t v) {
    if (!strcmp(name, "mousespeed")) {
        g_rt.mousespeed = v;
    } else if (!strcmp(name, "mouseaccel")) {
        g_rt.mouseaccel = v;
    } else if (!strcmp(name, "nstage")) {
        g_rt.nstage = v;
    } else if (!strcmp(name, "dz")) {
        g_rt.dz = v;
    } else if (!strcmp(name, "lo")) {
        g_rt.lo = v;
    } else if (!strcmp(name, "ramp")) {
        g_rt.ramp = v;
    } else if (!strcmp(name, "softup")) {
        g_rt.softup = v;
    } else if (!strcmp(name, "softdown")) {
        g_rt.softdown = v;
    } else if (!strcmp(name, "filter")) {
        g_rt.filter = v;
    } else if (!strcmp(name, "sym")) {
        g_rt.softup = v;
        g_rt.softdown = v;
    } else if (!strcmp(name, "maxdelta")) {
        g_rt.maxdelta = v;
    } else if (!strcmp(name, "dpi")) {
        g_rt.dpi = v;
        ta_write_cpi(v);
    } else if (!strcmp(name, "scroll")) {
        g_rt.scroll = v;
    } else if (name[0] == 'o' && name[1] >= '1' && name[1] <= '3' && name[2] == '\0') {
        g_rt.o[name[1] - '1'] = v;
    } else if (name[0] == 'k' && name[1] >= '1' && name[1] <= '3' && name[2] == '\0') {
        g_rt.kg[name[1] - '1'] = v;
    } else {
        return false;
    }
    return true;
}

static void ta_cmd_thread(void *a, void *b, void *c) {
    char line[64];
    int len = 0;

    ta_puts("\r\nTA ready. type help\r\n");

    while (1) {
        uint8_t ch;

        if (uart_poll_in(ta_uart, &ch) != 0) {
            k_msleep(20);
            continue;
        }

        if (ch == '\r' || ch == '\n') {
            if (len == 0) {
                continue;
            }
            line[len] = 0;
            len = 0;

            if (!strcmp(line, "get")) {
                ta_print_cfg();
            } else if (!strcmp(line, "getl")) {
                ta_puts("live=");
                ta_put_fix2(g_live_v);
                ta_puts(",");
                ta_put_fix2(g_live_g);
                ta_puts("\r\n");
            } else if (!strcmp(line, "save")) {
                g_dirty = false;
                g_last_save_ms = k_uptime_get();
                ta_save_now();
                ta_puts("saved\r\n");
            } else if (!strcmp(line, "reset")) {
                g_rt = g_defaults;
                g_applied_cpi = -1;
                g_cur_gain_q8 = TA_Q8;
                g_hp = 0;
                g_hp_prev = TA_Q8;
                ta_write_cpi(g_rt.dpi);
                g_dirty = false;
                g_last_save_ms = k_uptime_get();
                ta_save_now();
                ta_puts("reset ok\r\n");
            } else if (!strcmp(line, "help")) {
                ta_puts("get | getl | set <name> <val> | save | reset | help\r\n");
                ta_puts("names: dz lo o1..o3 k1..k3 nstage ramp softup softdown\r\n");
                ta_puts("       mousespeed mouseaccel maxdelta dpi scroll\r\n");
                ta_puts("decimals allowed, e.g. set t1 0.75\r\n");
                ta_puts("softup/softdown: 0 = instant, higher = softer (slower)\r\n");
                ta_puts("filter: 0=low-pass 1=high-pass(baseline 1.0) 2=off\r\n");
            } else if (!strncmp(line, "set ", 4)) {
                char *name = line + 4;
                char *sp = strchr(name, ' ');
                int32_t v = 0;

                if (!sp) {
                    ta_puts("err: usage set <name> <val>\r\n");
                    continue;
                }
                *sp = 0;

                if (!ta_parse_fix2(sp + 1, &v)) {
                    ta_puts("err: bad number\r\n");
                    continue;
                }

                if (!strcmp(name, "dpi") || !strcmp(name, "ramp") || !strcmp(name, "nstage") ||
                    !strcmp(name, "maxdelta") || !strcmp(name, "sym") ||
                    !strcmp(name, "softup") || !strcmp(name, "softdown") ||
                    !strcmp(name, "filter")) {
                    ta_set(name, v / 100);
                    ta_save_deferred();
                    ta_puts("ok\r\n");
                } else if (ta_set(name, v)) {
                    ta_save_deferred();
                    ta_puts("ok\r\n");
                } else {
                    ta_puts("err: unknown name\r\n");
                }
            } else {
                ta_puts("err: unknown cmd\r\n");
            }
        } else if (len < (int)sizeof(line) - 2) {
            line[len++] = (char)ch;
        }
    }
}

K_THREAD_STACK_DEFINE(ta_cmd_stack, 2048);
static struct k_thread ta_cmd_thread_data;

static int ta_cmd_start(void) {
    if (!device_is_ready(ta_uart)) {
        return 0;
    }
    k_thread_create(&ta_cmd_thread_data, ta_cmd_stack, K_THREAD_STACK_SIZEOF(ta_cmd_stack),
                    ta_cmd_thread, NULL, NULL, NULL, K_PRIO_PREEMPT(12), 0, K_NO_WAIT);
    return 0;
}

SYS_INIT(ta_cmd_start, APPLICATION, 90);
#endif /* TA_HAS_CDC */

/* ------------------------------------------------------------------ */
/* device init                                                         */
/* ------------------------------------------------------------------ */

#define TA_INST(n)                                                                                 \
    static struct ta_data ta_data_##n;                                                             \
    static int ta_init_##n(const struct device *dev) {                                             \
        ARG_UNUSED(dev);                                                                           \
        g_defaults.mousespeed = 100;                                                               \
        g_defaults.mouseaccel = 100;                                                               \
        g_defaults.nstage = 3;                                                                     \
        g_defaults.dz = 20;                                                                        \
        g_defaults.lo = 70;                                                                        \
        g_defaults.o[0] = 30;                                                                      \
        g_defaults.o[1] = 380;                                                                     \
        g_defaults.o[2] = 1180;                                                                    \
        g_defaults.kg[0] = 200;                                                                    \
        g_defaults.kg[1] = 250;                                                                    \
        g_defaults.kg[2] = 400;                                                                    \
        g_defaults.ramp = 1;                                                                       \
        g_defaults.softup = 2;                                                                     \
        g_defaults.softdown = 1;                                                                   \
        g_defaults.filter = 0;                                                                   \
        g_defaults.maxdelta = 127;                                                                 \
        g_defaults.dpi = 1200;                                                                     \
        g_defaults.scroll = 100;                                                                   \
        g_rt = g_defaults;                                                                         \
        k_work_schedule(&ta_dpi_work, K_MSEC(3000));                                               \
        return 0;                                                                                  \
    }                                                                                              \
    DEVICE_DT_INST_DEFINE(n, ta_init_##n, NULL, &ta_data_##n, NULL, POST_KERNEL,                   \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &ta_driver_api);

DT_INST_FOREACH_STATUS_OKAY(TA_INST)
