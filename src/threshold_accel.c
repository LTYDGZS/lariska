/*
 * Mouse input processor -- one symmetric speed->gain curve
 *
 * The whole model is three numbers:
 *
 *   pivot : the speed (0.01 counts/ms) where the gain is exactly 1.00x
 *   R     : the gain at the fast end
 *   ratio : how many times pivot the fast end sits at
 *
 * The curve is symmetric around pivot in speed-ratio space:
 *
 *   v <= pivot/ratio        -> 1/R            (red zone, slower than 1:1)
 *   pivot/ratio .. pivot    -> 1/R .. 1.00    (red zone ramps up)
 *   pivot .. pivot*ratio    -> 1.00 .. R      (green zone ramps up)
 *   v >= pivot*ratio        -> R              (green zone, faster)
 *
 * so a doubling of speed above the pivot is mirrored by a halving below it.
 *
 * X and Y of one poll share one dt and one gain, otherwise the second axis
 * would get a hugely overestimated speed and run faster than the first.
 *
 * maxdelta caps the per-report delta so a big gain cannot flood the OS.
 * The excess stays in the remainder, so no motion is lost.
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

#define TA_MAX_TL 4

struct ta_rt {
    int32_t nline;      /* how many threshold lines are active, 1..TA_MAX_TL */
    int32_t tl_slope[TA_MAX_TL]; /* per line slope, 0 = disabled */
    int32_t tl_mult[TA_MAX_TL];  /* per line multiplier, 100 = 1.00x */
    int32_t center;     /* crossing speed, 0.01 counts/ms */
    int32_t tslope;     /* (legacy) first threshold line slope */
    int32_t cslope;     /* dividing curve slope -> how hard it accelerates */
    int32_t curv;       /* curvature exponent, 100 = 1.00 (linear) */
    int32_t acc;        /* acceleration (speed derivative) boost, 0 = off */
    int32_t mult;       /* unified multiplier on the curve */
    int32_t mousespeed; /* plain global multiplier, 100 = 1.00x */
    int32_t maxdelta;   /* per-report delta cap */
    int32_t dpi;
    int32_t scroll;
};

static struct ta_rt g_rt = {
    .nline = 1,
    .tl_slope = {200, 300, 400, 500},
    .tl_mult = {100, 100, 100, 100},
    .center = 200,  /* 2.00 counts/ms */
    .tslope = 200,
    .cslope = 100,  /* curve tilt, ~21 deg */
    .curv = 100,    /* 1.00 = no shaping */
    .acc = 0,       /* acceleration term off by default */
    .mult = 100,
    .mousespeed = 100,
    .maxdelta = 127,
    .dpi = 1200,
    .scroll = 100,
};

static struct ta_rt g_defaults;
static int64_t g_last_save_ms;
static bool g_dirty;
static int32_t g_applied_cpi = -1;
static int32_t g_live_v;
static int32_t g_live_g = 100;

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
        if (g_rt.nline < 0 || g_rt.nline > TA_MAX_TL || g_rt.center <= 0 ||
            g_rt.mult <= 0 || g_rt.curv <= 0 ||
            g_rt.mousespeed <= 0 || g_rt.dpi <= 0 || g_rt.dpi > 40000 ||
            g_rt.scroll <= 0) {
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
/* symmetric gain curve                                                */
/* ------------------------------------------------------------------ */

/* v = 0.01 counts/ms -> Q8 gain
 *
 * The dividing curve is completely independent of the threshold line:
 *
 *       dev  = cslope * (v - center) * mult
 *       gain = 1 + MX * dev / (MX + |dev|)      saturating tilt
 *
 * `tslope` only describes where the acceleration / deceleration zones
 * begin (the threshold line drawn on the chart); turning its angle never
 * moves or reshapes this curve.
 */
#define TA_MX 768 /* saturation = 3.00x either way */

/* |x|^(ph/100) in Q8, x in Q8. Fast log2/exp2 approximation, no floats. */
static int32_t ta_pow_q8(int32_t x, int32_t ph) {
    if (ph == 100 || x < 1) {
        return x < 1 ? 0 : x;
    }

    int32_t m = x;
    int32_t sh = 0;

    while (m >= 512) {
        m >>= 1;
        sh++;
    }
    while (m < 256) {
        m <<= 1;
        sh--;
    }

    int32_t f = m - 256; /* 0..255 */
    int64_t log2q16 = ((int64_t)sh << 16) + (((int64_t)f << 16) / 256);
    int64_t e = log2q16 * ph / 100;

    int32_t esh = (int32_t)(e >> 16);
    int32_t efrac = (int32_t)(e & 0xFFFF);

    int64_t mant = TA_Q8 + ((int64_t)efrac * TA_Q8 / 65536);

    if (esh > 0) {
        if (esh > 10) {
            return 65536;
        }
        mant <<= esh;
    } else if (esh < 0) {
        if (esh < -10) {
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

static int32_t ta_base_q8(int32_t v) {
    int32_t cs = g_rt.cslope;

    int64_t dev = (int64_t)(v - g_rt.center) * cs / 100;
    dev = dev * g_rt.mult / 100;

    /* curvature shaping: |dev|^curv keeps the sign */
    if (g_rt.curv != 100 && dev != 0) {
        int32_t ad0 = (int32_t)(dev < 0 ? -dev : dev);
        int32_t shaped = ta_pow_q8(ad0, g_rt.curv);
        dev = (dev < 0) ? -(int64_t)shaped : (int64_t)shaped;
    }

    int64_t a = dev < 0 ? -dev : dev;
    int64_t sat = dev * TA_MX / (TA_MX + a);

    int64_t g = TA_Q8 + sat;

    if (g < 4) {
        g = 4;
    }
    if (g > 16384) {
        g = 16384;
    }
    return (int32_t)g;
}

/* Threshold lines only scale the base curve inside their zone; they never
 * reshape it. Every active line the current speed has passed contributes its
 * own multiplier, and the multipliers of several passed lines compound. */
static int32_t ta_gain_q8(int32_t v) {
    int64_t g = ta_base_q8(v);
    int64_t m = 100;
    int n = g_rt.nline;

    if (n < 0) {
        n = 0;
    } else if (n > TA_MAX_TL) {
        n = TA_MAX_TL;
    }

    int64_t d0 = (int64_t)v - g_rt.center;
    int64_t ad0 = d0 < 0 ? -d0 : d0;

    for (int i = 0; i < n; i++) {
        int32_t s = g_rt.tl_slope[i];
        int32_t mu;

        if (s == 0) {
            continue;
        }

        int64_t d = (int64_t)12800 / (s > 0 ? s : -s);
        if (d < 5) {
            d = 5;
        }
        if (ad0 < d) {
            continue;
        }

        mu = g_rt.tl_mult[i];
        if (mu > 0) {
            m = m * mu / 100;
        }
    }

    g = g * m / 100;

    if (g < 4) {
        g = 4;
    }
    if (g > 16384) {
        g = 16384;
    }
    return (int32_t)g;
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
    int32_t last_v;   /* previous speed, for the acceleration term */
    int32_t acc_state; /* smoothed d(speed), Q8 gain units */
    bool v_valid;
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

        g = ta_gain_q8(v);

        /* speed-derivative term: extra punch only while the hand is speeding
         * up. d(speed) is smoothed so single packets cannot spike the gain. */
        if (g_rt.acc > 0) {
            int32_t dv = d->v_valid ? (v - d->last_v) : 0;

            d->last_v = v;
            d->v_valid = true;

            d->acc_state += (dv - d->acc_state) >> 2;

            int64_t term = (int64_t)d->acc_state * g_rt.acc / 10;

            if (term > 256) {
                term = 256;
            } else if (term < -256) {
                term = -256;
            }
            g += (int32_t)term;
        }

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
    ta_puts("center=");
    ta_put_fix2(g_rt.center);
    ta_puts(" nline=");
    ta_put_int(g_rt.nline);
    for (int i = 0; i < TA_MAX_TL; i++) {
        ta_puts(" a");
        ta_put_int(i + 1);
        ta_puts("=");
        ta_put_int(g_rt.tl_slope[i]);
        ta_puts(" m");
        ta_put_int(i + 1);
        ta_puts("=");
        ta_put_fix2(g_rt.tl_mult[i]);
    }
    ta_puts(" cslope=");
    ta_put_int(g_rt.cslope);
    ta_puts(" curv=");
    ta_put_fix2(g_rt.curv);
    ta_puts(" acc=");
    ta_put_fix2(g_rt.acc);
    ta_puts(" mult=");
    ta_put_fix2(g_rt.mult);
    ta_puts(" mousespeed=");
    ta_put_fix2(g_rt.mousespeed);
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
    if (!strcmp(name, "center")) {
        g_rt.center = v;
    } else if (!strcmp(name, "nline")) {
        g_rt.nline = v;
    } else if (name[0] == 'a' && name[1] >= '1' && name[1] <= '4' && name[2] == '\0') {
        g_rt.tl_slope[name[1] - '1'] = v;
    } else if (name[0] == 'm' && name[1] >= '1' && name[1] <= '4' && name[2] == '\0') {
        g_rt.tl_mult[name[1] - '1'] = v;
    } else if (!strcmp(name, "tslope")) {
        g_rt.tslope = v;
    } else if (!strcmp(name, "cslope")) {
        g_rt.cslope = v;
    } else if (!strcmp(name, "curv")) {
        g_rt.curv = v;
    } else if (!strcmp(name, "acc")) {
        g_rt.acc = v;
    } else if (!strcmp(name, "mult")) {
        g_rt.mult = v;
    } else if (!strcmp(name, "mousespeed")) {
        g_rt.mousespeed = v;
    } else if (!strcmp(name, "maxdelta")) {
        g_rt.maxdelta = v;
    } else if (!strcmp(name, "dpi")) {
        g_rt.dpi = v;
        ta_write_cpi(v);
    } else if (!strcmp(name, "scroll")) {
        g_rt.scroll = v;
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
                ta_write_cpi(g_rt.dpi);
                g_dirty = false;
                g_last_save_ms = k_uptime_get();
                ta_save_now();
                ta_puts("reset ok\r\n");
            } else if (!strcmp(line, "help")) {
                ta_puts("get | getl | set <name> <val> | save | reset | help\r\n");
                ta_puts("names: center cslope curv acc mult nline a1..a4 m1..m4\r\n");
                ta_puts("tslope sets the dead band, cslope sets how hard the zone acts\r\n");
                
                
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

                if (!strcmp(name, "maxdelta") || !strcmp(name, "dpi") || !strcmp(name, "tslope") || !strcmp(name, "cslope") ||
                    !strcmp(name, "nline") || !strcmp(name, "a1") || !strcmp(name, "a2") ||
                    !strcmp(name, "a3") || !strcmp(name, "a4")) {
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

#define TA_INST(n)                                                                             \
    static struct ta_data ta_data_##n;                                                         \
    static int ta_init_##n(const struct device *dev) {                                         \
        ARG_UNUSED(dev);                                                                       \
        g_defaults.nline = 1;                                                                  \
        g_defaults.tl_slope[0] = 200;                                                          \
        g_defaults.tl_slope[1] = 300;                                                          \
        g_defaults.tl_slope[2] = 400;                                                          \
        g_defaults.tl_slope[3] = 500;                                                          \
        g_defaults.tl_mult[0] = 100;                                                           \
        g_defaults.tl_mult[1] = 100;                                                           \
        g_defaults.tl_mult[2] = 100;                                                           \
        g_defaults.tl_mult[3] = 100;                                                           \
        g_defaults.tslope = 200;                                                               \
        g_defaults.cslope = 100;                                                               \
        g_defaults.curv = 100;                                                                 \
        g_defaults.acc = 0;                                                                    \
        g_defaults.center = 200;                                                               \
        g_defaults.mult = 100;                                                                 \
        g_defaults.mousespeed = 100;                                                           \
        g_defaults.maxdelta = 127;                                                             \
        g_defaults.dpi = 1200;                                                                 \
        g_defaults.scroll = 100;                                                               \
        g_rt = g_defaults;                                                                     \
        k_work_schedule(&ta_dpi_work, K_MSEC(3000));                                           \
        return 0;                                                                              \
    }                                                                                          \
    DEVICE_DT_INST_DEFINE(n, ta_init_##n, NULL, &ta_data_##n, NULL, POST_KERNEL,                   \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &ta_driver_api);

DT_INST_FOREACH_STATUS_OKAY(TA_INST)
