/*
 * Mouse input processor -- pixel-threshold acceleration levels
 *
 * Behaviour
 *   While the mouse has travelled less than level 1 it moves at 1:1.
 *   Reaching a level's pixel count fires that level. Crossing into a level
 *   jumps the gain straight to its "sensitive" value, then the
 *   gain eases over to its "smooth" value with a one-pole
 *   follower. Stopping resets the counter and the level.
 *
 *   acc adds a speed-derivative term: extra punch only while the hand is
 *   actually speeding up, so a steady flick does not stay boosted.
 *
 * Units
 *   speed    : 0.01 counts/ms, from a hardware cycle-counter timestamp
 *   pixels   : 0.01 counts (1200 dpi -> 1 count ~ 1 pixel)
 *   gains    : 100 = 1.00x
 *
 * maxdelta caps the per-report delta so a large gain cannot flood the OS; the
 * excess stays in the remainder. Saves are deferred 8s and limited to one per
 * 15s because a flash write stalls the CPU and can drop USB HID reports.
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
#define TA_MAX_LV 4

struct ta_rt {
    int32_t nlevel;              /* active levels, 0..TA_MAX_LV */
    int32_t lx[TA_MAX_LV];       /* pixel threshold, 100 = 1 count */
    int32_t ls[TA_MAX_LV];       /* sensitive gain, 100 = 1.00x */
    int32_t lm[TA_MAX_LV];       /* smooth gain, 100 = 1.00x */
    int32_t acc;                 /* speed-derivative boost, 0 = off */
    int32_t idle;                /* below this speed the counter resets */
    int32_t mousespeed;          /* plain global multiplier */
    int32_t maxdelta;            /* per-report delta cap */
    int32_t dpi;
    int32_t scroll;
};

static struct ta_rt g_rt = {
    .nlevel = 2,
    .lx = {800, 2000, 4000, 8000},
    .ls = {150, 250, 300, 400},
    .lm = {120, 200, 250, 300},
    .acc = 0,
    .idle = 30,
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
static int32_t g_live_acc;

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
            return -EINVAL; /* older layout: keep the defaults */
        }
        if (read_cb(cb_arg, &g_rt, sizeof(g_rt)) < 0) {
            return -EIO;
        }
        if (g_rt.nlevel < 0 || g_rt.nlevel > TA_MAX_LV || g_rt.idle < 0 ||
            g_rt.mousespeed <= 0 || g_rt.dpi <= 0 || g_rt.dpi > 40000 || g_rt.scroll <= 0) {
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
    int32_t acc_px;   /* counted movement since the last stop, 100 = 1 count */
    int32_t g_cur;    /* smoothed gain, Q8 */
    int32_t lvl_prev; /* level that was active last packet */
    int32_t last_v;
    int32_t acc_state;
    bool v_valid;
};

static int ta_clamp_levels(void) {
    int n = g_rt.nlevel;

    if (n < 0) {
        n = 0;
    } else if (n > TA_MAX_LV) {
        n = TA_MAX_LV;
    }
    return n;
}

static int ta_pick_level(int32_t px) {
    int n = ta_clamp_levels();
    int lv = -1;

    for (int i = 0; i < n; i++) {
        if (px >= g_rt.lx[i]) {
            lv = i;
        }
    }
    return lv;
}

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

    /* one poll cycle shares dt, speed and gain between both axes */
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

        /* stopped: counter and level restart */
        if (v < g_rt.idle) {
            d->acc_px = 0;
            d->lvl_prev = -1;
        }

        /* count the movement, clamped at the last active level */
        int n = ta_clamp_levels();
        int32_t cap = (n > 0) ? g_rt.lx[n - 1] : 0;
        if (d->acc_px < cap) {
            d->acc_px += mag * 100;
            if (d->acc_px > cap) {
                d->acc_px = cap;
            }
        }

        int lv = ta_pick_level(d->acc_px);
        int32_t sens = (lv >= 0) ? g_rt.ls[lv] : 100;
        int32_t smooth = (lv >= 0) ? g_rt.lm[lv] : 100;

        if (sens < 1) {
            sens = 1;
        }
        if (smooth < 1) {
            smooth = 1;
        }

        if (lv > d->lvl_prev) {
            /* crossed into a new level: jump straight to the sensitive gain */
            d->g_cur = (int32_t)((int64_t)sens * TA_Q8 / 100);
        } else {
            int32_t target = (int32_t)((int64_t)smooth * TA_Q8 / 100);
            d->g_cur += (target - d->g_cur) >> 4;
        }
        d->lvl_prev = lv;

        int32_t gq = d->g_cur;

        /* speed-derivative term: extra punch only while speeding up */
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
            gq += (int32_t)term;
        }

        gq = (int32_t)(((int64_t)gq * g_rt.mousespeed) / 100);

        if (gq < 1) {
            gq = 1;
        }
        if (gq > 98304) {
            gq = 98304; /* 384x */
        }

        g = gq;
        d->last_gain = g;
        d->gain_valid = true;

        g_live_v = v > 100000 ? 100000 : v;
        g_live_g = (int32_t)((int64_t)g * 100 / TA_Q8);
        if (g_live_g < 1) {
            g_live_g = 1;
        }
        g_live_acc = d->acc_px;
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
    ta_puts("nlevel=");
    ta_put_int(g_rt.nlevel);
    for (int i = 0; i < TA_MAX_LV; i++) {
        ta_puts(" x");
        ta_put_int(i + 1);
        ta_puts("=");
        ta_put_fix2(g_rt.lx[i]);
        ta_puts(" s");
        ta_put_int(i + 1);
        ta_puts("=");
        ta_put_fix2(g_rt.ls[i]);
        ta_puts(" m");
        ta_put_int(i + 1);
        ta_puts("=");
        ta_put_fix2(g_rt.lm[i]);
    }
    ta_puts(" acc=");
    ta_put_fix2(g_rt.acc);
    ta_puts(" idle=");
    ta_put_fix2(g_rt.idle);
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

static int ta_index(const char *name) {
    /* x1..x4 / s1..s4 / m1..m4 */
    if (name[1] < '1' || name[1] > '4' || name[2] != '\0') {
        return -1;
    }
    return name[1] - '1';
}

static bool ta_set(const char *name, int32_t v) {
    int idx;

    if (!strcmp(name, "nlevel")) {
        g_rt.nlevel = v;
    } else if (!strcmp(name, "acc")) {
        g_rt.acc = v;
    } else if (!strcmp(name, "idle")) {
        g_rt.idle = v;
    } else if (!strcmp(name, "mousespeed")) {
        g_rt.mousespeed = v;
    } else if (!strcmp(name, "maxdelta")) {
        g_rt.maxdelta = v;
    } else if (!strcmp(name, "dpi")) {
        g_rt.dpi = v;
        ta_write_cpi(v);
    } else if (!strcmp(name, "scroll")) {
        g_rt.scroll = v;
    } else if (name[0] == 'x' && (idx = ta_index(name)) >= 0) {
        g_rt.lx[idx] = v;
    } else if (name[0] == 's' && (idx = ta_index(name)) >= 0) {
        g_rt.ls[idx] = v;
    } else if (name[0] == 'm' && (idx = ta_index(name)) >= 0) {
        g_rt.lm[idx] = v;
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
                ta_puts(",");
                ta_put_fix2(g_live_acc);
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
                ta_puts("names: nlevel x1..x4 s1..s4 m1..m4 acc idle\r\n");
                ta_puts("       mousespeed maxdelta dpi scroll\r\n");
                ta_puts("x = pixel threshold, s = sensitive gain, m = smooth gain\r\n");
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

                if (!strcmp(name, "maxdelta") || !strcmp(name, "dpi") ||
                    !strcmp(name, "nlevel")) {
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
        g_defaults.nlevel = 2;                                                                     \
        g_defaults.lx[0] = 800;                                                                    \
        g_defaults.lx[1] = 2000;                                                                   \
        g_defaults.lx[2] = 4000;                                                                   \
        g_defaults.lx[3] = 8000;                                                                   \
        g_defaults.ls[0] = 150;                                                                    \
        g_defaults.ls[1] = 250;                                                                    \
        g_defaults.ls[2] = 300;                                                                    \
        g_defaults.ls[3] = 400;                                                                    \
        g_defaults.lm[0] = 120;                                                                    \
        g_defaults.lm[1] = 200;                                                                    \
        g_defaults.lm[2] = 250;                                                                    \
        g_defaults.lm[3] = 300;                                                                    \
        g_defaults.acc = 0;                                                                        \
        g_defaults.idle = 30;                                                                      \
        g_defaults.mousespeed = 100;                                                               \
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
