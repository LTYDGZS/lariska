/*
 * Windows Pointer Ballistics -- MCU implementation
 *
 * Strictly reproduces SmoothMouseXCurve / SmoothMouseYCurve:
 *   - 5 key points, piecewise-linear interpolation (no continuous fit)
 *   - beyond point 5: linear extrapolation with last-two-points slope
 *   - speed = |(dx,dy)| / dt, dt from hardware cycle counter
 *   - ONE scalar gain applied to the whole vector (never per-axis)
 *   - wmouse=0 -> pure passthrough
 *
 * Low-speed numerical stability:
 *   - dt clamped to [200us, ...]; long gap treated as 1ms
 *   - speed floored at 1
 *   - gain clamped to [1.0, 64.0]
 *
 * Persistence:
 *   - NVS write stalls the CPU, which can drop USB HID reports
 *   - therefore: deferred (8s idle) + 15s cooldown between writes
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
#include <stdlib.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define TA_ONE_Q8 256

/* Windows default ballistics curves (16.16 fixed point) */
static const int32_t WIN_X[5] = {0, 0x6E15, 0x14000, 0x3DC29, 0x280000};
static const int32_t WIN_Y[5] = {0, 0x111FD, 0x42400, 0x12FC00, 0x1BBC000};

/* first segment slope (~2.4889): normalises the curve so low speed == 1.0x */
#define WIN_BASE_SLOPE ((int64_t)70141 * 65536 / 28181)

/* ------------------------------------------------------------------ */

struct ta_rt {
    int32_t speed;  /* global base multiplier, percent */
    int32_t scroll; /* wheel multiplier, percent */
    int32_t dpi;    /* sensor CPI */
    int32_t wmouse; /* 0=passthrough 1=curve 2=curve+double above wth2 */
    int32_t wth1;   /* threshold 1, counts/10ms */
    int32_t wth2;   /* threshold 2, counts/10ms */
    int32_t waccel; /* extra multiplier, percent */
    int32_t alpha;  /* speed EMA shift, 0 = no smoothing */
    int32_t look;   /* lookahead k, percent */
    int32_t g1;     /* fixed gain in [wth1,wth2), 0 = use curve */
    int32_t g2;     /* fixed gain in [wth2,inf), 0 = use curve */
};

static struct ta_rt g_rt = {
    .speed = 100, .scroll = 100, .dpi = 1200, .wmouse = 1,
    .wth1 = 6, .wth2 = 10, .waccel = 100,
    .alpha = 0, .look = 0, .g1 = 0, .g2 = 0,
};

static struct ta_rt g_defaults;

static int64_t g_last_save_ms;
static bool g_dirty;

/* referenced by btn_remap.c; keymap uses &mkp so it is unused at runtime */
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
        /* only reject obviously uninitialised data; values otherwise unlimited */
        if (g_rt.speed <= 0 || g_rt.scroll <= 0 || g_rt.dpi <= 0 || g_rt.dpi > 40000) {
            g_rt = g_defaults;
        }
        return 0;
    }
    return -ENOENT;
}

SETTINGS_STATIC_HANDLER_DEFINE(ta_cfg, "ta", NULL, ta_settings_load_cb, NULL, NULL);

/* ------------------------------------------------------------------ */
/* DPI                                                                 */
/* ------------------------------------------------------------------ */

static bool ta_apply_dpi(void) {
    const struct device *dev = DEVICE_DT_GET(DT_NODELABEL(mou0));

    if (!dev || !device_is_ready(dev)) {
        return false;
    }

    struct sensor_value v = {.val1 = (int32_t)g_rt.dpi, .val2 = 0};
    return sensor_attr_set(dev, SENSOR_CHAN_ALL, (enum sensor_attribute)PAW3395_ATTR_CPI, &v) == 0;
}

static void ta_dpi_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    ta_apply_dpi();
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
/* ballistics                                                          */
/* ------------------------------------------------------------------ */

static int64_t ta_win_interp(int64_t x) {
    if (x <= 0) {
        return 0;
    }
    for (int i = 1; i < 5; i++) {
        if (x <= WIN_X[i]) {
            int64_t x0 = WIN_X[i - 1], x1 = WIN_X[i];
            int64_t y0 = WIN_Y[i - 1], y1 = WIN_Y[i];
            return y0 + (x - x0) * (y1 - y0) / (x1 - x0);
        }
    }
    {
        int64_t x0 = WIN_X[3], x1 = WIN_X[4];
        int64_t y0 = WIN_Y[3], y1 = WIN_Y[4];
        return y1 + (x - x1) * (y1 - y0) / (x1 - x0);
    }
}

static int32_t ta_ballistics_q8(int32_t v10) {
    if (v10 <= 0) {
        return TA_ONE_Q8;
    }

    int64_t x = (int64_t)v10 << 16;
    int64_t y = ta_win_interp(x);
    if (y <= 0) {
        return TA_ONE_Q8;
    }

    int64_t ratio = (y << 16) / x;
    int64_t g = ratio * TA_ONE_Q8 / WIN_BASE_SLOPE;

    if (g < TA_ONE_Q8) {
        g = TA_ONE_Q8;
    }
    if (g > 64 * TA_ONE_Q8) {
        g = 64 * TA_ONE_Q8;
    }
    return (int32_t)g;
}

static int32_t ta_total_gain_q8(int32_t v10) {
    int32_t g = TA_ONE_Q8;

    if (g_rt.wmouse != 0 && v10 >= g_rt.wth1) {
        if (g_rt.wth2 > 0 && v10 >= g_rt.wth2 && g_rt.g2 > 0) {
            g = g_rt.g2 * TA_ONE_Q8 / 100;
        } else if (g_rt.wth2 > 0 && v10 < g_rt.wth2 && g_rt.g1 > 0) {
            g = g_rt.g1 * TA_ONE_Q8 / 100;
        } else {
            g = ta_ballistics_q8(v10);
            if (g_rt.wmouse >= 2 && g_rt.wth2 > 0 && v10 >= g_rt.wth2) {
                g *= 2;
            }
        }
    }

    g = (int32_t)(((int64_t)g * g_rt.waccel) / 100);
    g = (int32_t)(((int64_t)g * g_rt.speed) / 100);

    if (g < 1) {
        g = 1;
    }
    return g;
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
    int32_t v_ema;
    int32_t v_prev;
    bool has_prev;
};

static int32_t ta_scale(int32_t val, int32_t g, int32_t *rem) {
    if (val > 1024) {
        val = 1024;
    } else if (val < -1024) {
        val = -1024;
    }

    int64_t num = (int64_t)val * g + *rem;
    int32_t out = (int32_t)(num / TA_ONE_Q8);
    *rem = (int32_t)(num - (int64_t)out * TA_ONE_Q8);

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

    /* hardware cycle counter -> dt */
    uint32_t now = k_cycle_get_32();
    uint32_t delta = now - d->last_cyc;
    d->last_cyc = now;

    uint32_t dt_us = k_cyc_to_us_floor32(delta);
    if (dt_us < 200) {
        dt_us = 200;
    } else if (dt_us > 100000) {
        dt_us = 1000;
    }

    int32_t a = d->last_x;
    int32_t b = d->last_y;
    uint32_t mag = ta_isqrt((uint32_t)(a * a) + (uint32_t)(b * b));

    int32_t v_inst = (int32_t)(((uint64_t)mag * 10000u) / dt_us);
    if (v_inst < 1) {
        v_inst = 1;
    }
    if (v_inst > 100000) {
        v_inst = 100000;
    }

    int32_t v_ema;
    if (g_rt.alpha <= 0 || !d->has_prev) {
        v_ema = v_inst;
    } else {
        v_ema = d->v_ema + ((v_inst - d->v_ema) >> g_rt.alpha);
        if (v_ema < 1) {
            v_ema = 1;
        }
    }

    int32_t v_used = v_ema;
    if (g_rt.look > 0 && d->has_prev) {
        int64_t trend = (int64_t)(v_ema - d->v_prev) * g_rt.look / 100;
        int64_t tmp = (int64_t)v_ema + trend;
        if (tmp < 1) {
            tmp = 1;
        }
        if (tmp > 200000) {
            tmp = 200000;
        }
        v_used = (int32_t)tmp;
    }

    d->v_prev = v_ema;
    d->v_ema = v_ema;
    d->has_prev = true;

    int32_t g = ta_total_gain_q8(v_used);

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

#if IS_ENABLED(CONFIG_ZMK_INPUT_PROCESSOR_DYNAMIC_CPI)
/* provided by dynamic_cpi.c */
extern bool dcp_set(const char *name, int32_t v);
extern void dcp_print(void);
#endif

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

static void ta_print_cfg(void) {
    ta_puts("wmouse=");
    ta_put_int(g_rt.wmouse);
    ta_puts(" wth1=");
    ta_put_int(g_rt.wth1);
    ta_puts(" wth2=");
    ta_put_int(g_rt.wth2);
    ta_puts(" waccel=");
    ta_put_int(g_rt.waccel);
    ta_puts(" alpha=");
    ta_put_int(g_rt.alpha);
    ta_puts(" look=");
    ta_put_int(g_rt.look);
    ta_puts(" g1=");
    ta_put_int(g_rt.g1);
    ta_puts(" g2=");
    ta_put_int(g_rt.g2);
    ta_puts(" speed=");
    ta_put_int(g_rt.speed);
    ta_puts(" scroll=");
    ta_put_int(g_rt.scroll);
    ta_puts(" dpi=");
    ta_put_int(g_rt.dpi);
#if IS_ENABLED(CONFIG_ZMK_INPUT_PROCESSOR_DYNAMIC_CPI)
    dcp_print();
#else
    ta_puts("\r\n");
#endif
}

static bool ta_set(const char *name, int32_t v) {
    if (!strcmp(name, "wmouse")) {
        g_rt.wmouse = v;
    } else if (!strcmp(name, "wth1")) {
        g_rt.wth1 = v;
    } else if (!strcmp(name, "wth2")) {
        g_rt.wth2 = v;
    } else if (!strcmp(name, "waccel")) {
        g_rt.waccel = v;
    } else if (!strcmp(name, "alpha")) {
        g_rt.alpha = v;
    } else if (!strcmp(name, "look")) {
        g_rt.look = v;
    } else if (!strcmp(name, "g1")) {
        g_rt.g1 = v;
    } else if (!strcmp(name, "g2")) {
        g_rt.g2 = v;
    } else if (!strcmp(name, "speed")) {
        g_rt.speed = v;
    } else if (!strcmp(name, "scroll")) {
        g_rt.scroll = v;
    } else if (!strcmp(name, "dpi")) {
        if (v != g_rt.dpi) {
            g_rt.dpi = v;
            ta_apply_dpi();
        }
    } else {
#if IS_ENABLED(CONFIG_ZMK_INPUT_PROCESSOR_DYNAMIC_CPI)
        return dcp_set(name, v);
#else
        return false;
#endif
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
                ta_apply_dpi();
                g_dirty = false;
                g_last_save_ms = k_uptime_get();
                ta_save_now();
                ta_puts("reset ok\r\n");
            } else if (!strcmp(line, "help")) {
                ta_puts("get | set <name> <val> | save | reset | help\r\n");
                ta_puts("names: wmouse wth1 wth2 waccel alpha look g1 g2 speed scroll dpi\r\n");
                ta_puts("v unit: counts/10ms  (1 counts/10ms = 100 counts/s)\r\n");
                ta_puts("wmouse: 0=off 1=on 2=on+double above wth2\r\n");
                ta_puts("alpha: 0=no smoothing, else EMA shift (lag ~ 2^alpha packets)\r\n");
                ta_puts("look: lookahead percent, v_used = v + look*(v-v_prev)/100\r\n");
                ta_puts("g1: fixed gain percent in [wth1,wth2), 0 = use curve\r\n");
                ta_puts("g2: fixed gain percent in [wth2,inf), 0 = use curve\r\n");
                ta_puts("dynamic cpi: gears cpi0..cpi3 dup1..dup3 chyst cvmin cdpi\r\n");
                ta_puts("  units: 0.01 counts/ms (dup1=200 -> 2.00 counts/ms)\r\n");
            } else if (!strncmp(line, "set ", 4)) {
                char *name = line + 4;
                char *sp = strchr(name, ' ');

                if (!sp) {
                    ta_puts("err: usage set <name> <val>\r\n");
                    continue;
                }
                *sp = 0;
                int32_t v = atoi(sp + 1);

                if (ta_set(name, v)) {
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
        g_defaults.speed = 100;                                                                    \
        g_defaults.scroll = 100;                                                                   \
        g_defaults.dpi = 1200;                                                                     \
        g_defaults.wmouse = 1;                                                                     \
        g_defaults.wth1 = 6;                                                                       \
        g_defaults.wth2 = 10;                                                                      \
        g_defaults.waccel = 100;                                                                   \
        g_defaults.alpha = 0;                                                                      \
        g_defaults.look = 0;                                                                       \
        g_defaults.g1 = 0;                                                                         \
        g_defaults.g2 = 0;                                                                         \
        g_rt = g_defaults;                                                                         \
        k_work_schedule(&ta_dpi_work, K_MSEC(3000));                                               \
        return 0;                                                                                  \
    }                                                                                              \
    DEVICE_DT_INST_DEFINE(n, ta_init_##n, NULL, &ta_data_##n, NULL, POST_KERNEL,                   \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &ta_driver_api);

DT_INST_FOREACH_STATUS_OKAY(TA_INST)
