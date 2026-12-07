/*
 * Mouse input processor -- instantaneous-speed dual-threshold scaling
 *
 * Speed per packet from a hardware cycle-counter timestamp:
 *   v = sqrt(dx^2 + dy^2) / dt      [unit: 0.01 counts/ms]
 *
 * Stage gains:
 *   v <  th1            -> x1.00
 *   th1 <= v < th2      -> x k1
 *   v >= th2            -> x k1 * k2
 *   final = stage * mouseaccel * mousespeed
 *
 * ramp = 0 : hard steps (instant switch)
 * ramp = 1 : continuous ramp (default)
 *            th1..th2 interpolates 1.00 -> k1,
 *            th2..th2+span interpolates k1 -> k1*k2,
 *            so the acceleration builds up while you keep moving and is
 *            actually felt, instead of being an invisible discrete jump.
 *
 * All tunables are hundredths fixed point; the console accepts decimals.
 * No upper limit.
 *
 * Persistence: flash writes stall the CPU and can drop USB HID reports,
 * so saves are deferred 8s and rate-limited to one per 15s.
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

#define TA_Q8 256 /* 256 = 1.00x */

struct ta_rt {
    int32_t mousespeed; /* 100 = 1.00x */
    int32_t mouseaccel; /* 100 = 1.00x */
    int32_t th1;        /* 0.01 counts/ms */
    int32_t th2;        /* 0.01 counts/ms */
    int32_t k1;         /* stage-1 gain, 100 = 1.00x (200 -> 2.00x) */
    int32_t k2;         /* stage-2 extra, 100 = 1.00x on top of k1 */
    int32_t ramp;       /* 0 = hard steps, 1 = continuous ramp */
    int32_t dpi;        /* sensor CPI */
    int32_t scroll;     /* wheel, 100 = 1.00x */
};

static struct ta_rt g_rt = {
    .mousespeed = 100,
    .mouseaccel = 100,
    .th1 = 100,
    .th2 = 500,
    .k1 = 200,
    .k2 = 200,
    .ramp = 1,
    .dpi = 1200,
    .scroll = 100,
};

static struct ta_rt g_defaults;
static int64_t g_last_save_ms;
static bool g_dirty;
static int32_t g_applied_cpi = -1;

/* referenced by btn_remap.c; keymap uses &mkp so unused at runtime */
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
        if (g_rt.dpi <= 0 || g_rt.dpi > 40000 || g_rt.scroll <= 0 ||
            g_rt.mousespeed <= 0 || g_rt.mouseaccel <= 0) {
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
/* gain                                                                */
/* ------------------------------------------------------------------ */

static int32_t ta_gain_q8(int32_t v) {
    if (g_rt.th1 < 0) {
        g_rt.th1 = 0;
    }
    if (g_rt.th2 < g_rt.th1) {
        g_rt.th2 = g_rt.th1;
    }

    int64_t lo = TA_Q8;
    int64_t mid = (int64_t)g_rt.k1 * TA_Q8 / 100;
    int64_t hi = mid * g_rt.k2 / 100;
    int64_t g;

    if (g_rt.ramp == 0) {
        g = lo;
        if (v >= g_rt.th1) {
            g = mid;
        }
        if (g_rt.th2 > g_rt.th1 && v >= g_rt.th2) {
            g = hi;
        }
    } else {
        int32_t span = g_rt.th2 - g_rt.th1;
        if (span < 1) {
            span = 1;
        }
        if (v <= g_rt.th1) {
            g = lo;
        } else if (v < g_rt.th2) {
            int64_t t = (int64_t)(v - g_rt.th1) * TA_Q8 / span;
            g = lo + (mid - lo) * t / TA_Q8;
        } else {
            int64_t t = (int64_t)(v - g_rt.th2) * TA_Q8 / span;
            if (t > TA_Q8) {
                t = TA_Q8;
            }
            g = mid + (hi - mid) * t / TA_Q8;
        }
    }

    g = g * g_rt.mouseaccel / 100;
    g = g * g_rt.mousespeed / 100;

    if (g < 1) {
        g = 1;
    }
    if (g > 65536) {
        g = 65536;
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
    int32_t last_gain; /* gain computed for the current poll cycle */
    bool gain_valid;
};

static int32_t ta_scale(int32_t val, int32_t g, int32_t *rem) {
    if (val > 1024) {
        val = 1024;
    } else if (val < -1024) {
        val = -1024;
    }

    int64_t num = (int64_t)val * g + *rem;
    int32_t out = (int32_t)(num / TA_Q8);
    *rem = (int32_t)(num - (int64_t)out * TA_Q8);

    if (out > 32767) {
        out = 32767;
    } else if (out < -32767) {
        out = -32767;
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

    /* X and Y of the same poll arrives as two separate events a few tens of
     * microseconds apart. If we recomputed dt for the second one, its speed
     * would be hugely overestimated and that axis would get a bigger gain --
     * this is exactly why vertical used to run faster than horizontal.
     * So: inside one poll cycle both axes share one dt and one gain. */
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
        d->last_gain = g;
        d->gain_valid = true;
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
    ta_puts("mousespeed=");
    ta_put_fix2(g_rt.mousespeed);
    ta_puts(" mouseaccel=");
    ta_put_fix2(g_rt.mouseaccel);
    ta_puts(" th1=");
    ta_put_fix2(g_rt.th1);
    ta_puts(" th2=");
    ta_put_fix2(g_rt.th2);
    ta_puts(" k1=");
    ta_put_fix2(g_rt.k1);
    ta_puts(" k2=");
    ta_put_fix2(g_rt.k2);
    ta_puts(" ramp=");
    ta_put_int(g_rt.ramp);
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
    } else if (!strcmp(name, "th1")) {
        g_rt.th1 = v;
    } else if (!strcmp(name, "th2")) {
        g_rt.th2 = v;
    } else if (!strcmp(name, "k1")) {
        g_rt.k1 = v;
    } else if (!strcmp(name, "k2")) {
        g_rt.k2 = v;
    } else if (!strcmp(name, "ramp")) {
        g_rt.ramp = v;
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
            k_msleep(5);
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
                ta_puts("get | set <name> <val> | save | reset | help\r\n");
                ta_puts("names: mousespeed mouseaccel th1 th2 k1 k2 ramp dpi scroll\r\n");
                ta_puts("decimals allowed, e.g. set th1 0.75\r\n");
                ta_puts("speed unit: counts/ms (th1 1.00 = 1 count/ms)\r\n");
                ta_puts("ramp 0=hard step, 1=continuous build-up\r\n");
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

                if (!strcmp(name, "dpi") || !strcmp(name, "ramp")) {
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
        g_defaults.th1 = 100;                                                                      \
        g_defaults.th2 = 500;                                                                      \
        g_defaults.k1 = 200;                                                                       \
        g_defaults.k2 = 200;                                                                       \
        g_defaults.ramp = 1;                                                                       \
        g_defaults.dpi = 1200;                                                                     \
        g_defaults.scroll = 100;                                                                   \
        g_rt = g_defaults;                                                                         \
        k_work_schedule(&ta_dpi_work, K_MSEC(3000));                                               \
        return 0;                                                                                  \
    }                                                                                              \
    DEVICE_DT_INST_DEFINE(n, ta_init_##n, NULL, &ta_data_##n, NULL, POST_KERNEL,                   \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &ta_driver_api);

DT_INST_FOREACH_STATUS_OKAY(TA_INST)
