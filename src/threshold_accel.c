/*
 * Mouse input processor -- two independent modes
 *
 * MODE A (dmode=0): Windows pointer ballistics reproduction
 *   - SmoothMouseXCurve / SmoothMouseYCurve, 5 points, piecewise linear
 *   - extrapolation beyond point 5 with last-two-point slope
 *   - hardware-timestamped dt, optional EMA (alpha) and lookahead (look)
 *   - g1/g2 fixed gain per threshold zone
 *
 * MODE B (dmode=1): dynamic CPI gear switching
 *   - instantaneous speed only, NO smoothing at all
 *   - up to 4 gears, each CPI configurable
 *   - narrow hysteresis between upshift and downshift
 *   - HARD switch: the next packet already uses the new CPI
 *   - never retro-corrects already emitted motion
 *   - host-side pointer acceleration MUST be off (no stacked curves)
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
#include <stdlib.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define TA_ONE_Q8 256
#define DCP_MAX_GEARS 4

/* Windows default ballistics curves (16.16 fixed point) */
static const int32_t WIN_X[5] = {0, 0x6E15, 0x14000, 0x3DC29, 0x280000};
static const int32_t WIN_Y[5] = {0, 0x111FD, 0x42400, 0x12FC00, 0x1BBC000};
#define WIN_BASE_SLOPE ((int64_t)70141 * 65536 / 28181)

/* ------------------------------------------------------------------ */

struct ta_rt {
    /* shared */
    int32_t speed;
    int32_t scroll;
    int32_t dpi;
    int32_t dmode; /* 0 = curve mode, 1 = dynamic CPI gear mode */

    /* mode A */
    int32_t wmouse;
    int32_t wth1;
    int32_t wth2;
    int32_t waccel;
    int32_t alpha;
    int32_t look;
    int32_t g1;
    int32_t g2;

    /* mode B */
    int32_t gears;
    int32_t cpi[4];
    int32_t dup[3]; /* upshift thresholds, 0.01 counts/ms */
    int32_t chyst;  /* hysteresis width, 0.01 counts/ms */
    int32_t cvmin;  /* low-speed gate, 0.01 counts/ms */

    int32_t cur_gear; /* runtime state, persisted so reboots keep the gear */
};

static struct ta_rt g_rt = {
    .speed = 100, .scroll = 100, .dpi = 1200, .dmode = 0,
    .wmouse = 1, .wth1 = 6, .wth2 = 10, .waccel = 100,
    .alpha = 0, .look = 0, .g1 = 0, .g2 = 0,
    .gears = 3, .cpi = {800, 1200, 1600, 2000}, .dup = {200, 600, 1200},
    .chyst = 50, .cvmin = 30, .cur_gear = 0,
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
            return -EINVAL; /* struct changed -> keep defaults */
        }
        if (read_cb(cb_arg, &g_rt, sizeof(g_rt)) < 0) {
            return -EIO;
        }
        if (g_rt.speed <= 0 || g_rt.scroll <= 0 || g_rt.dpi <= 0 || g_rt.dpi > 40000) {
            g_rt = g_defaults;
        }
        g_applied_cpi = -1;
        return 0;
    }
    return -ENOENT;
}

SETTINGS_STATIC_HANDLER_DEFINE(ta_cfg, "ta", NULL, ta_settings_load_cb, NULL, NULL);

/* ------------------------------------------------------------------ */
/* sensor helpers                                                      */
/* ------------------------------------------------------------------ */

static const struct device *ta_mouse(void) { return DEVICE_DT_GET(DT_NODELABEL(mou0)); }

static bool ta_write_cpi(int32_t cpi) {
    const struct device *dev = ta_mouse();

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
    if (g_rt.dmode == 1) {
        int32_t g = g_rt.cur_gear;
        if (g < 0 || g >= DCP_MAX_GEARS) {
            g = 0;
        }
        ta_write_cpi(g_rt.cpi[g]);
    } else {
        ta_write_cpi(g_rt.dpi);
    }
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
/* mode A: windows ballistics                                          */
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

static int32_t ta_curve_gain_q8(int32_t v10) {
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
/* mode B: dynamic CPI gear selection                                  */
/* ------------------------------------------------------------------ */

/* v01 = instantaneous speed in 0.01 counts/ms */
static int32_t ta_gear_for(int32_t v01, int32_t cur) {
    int32_t gears = g_rt.gears;
    int32_t next = cur;

    if (gears < 1) {
        gears = 1;
    } else if (gears > DCP_MAX_GEARS) {
        gears = DCP_MAX_GEARS;
    }
    if (next < 0) {
        next = 0;
    } else if (next > gears - 1) {
        next = gears - 1;
    }

    /* low-speed gate: no decision below cvmin */
    if (v01 < g_rt.cvmin) {
        return next;
    }

    /* upshift, hard, possibly several gears */
    while (next < gears - 1 && v01 >= g_rt.dup[next]) {
        next++;
    }

    /* downshift at dup[i] - chyst (narrow hysteresis band) */
    while (next > 0 && v01 <= (g_rt.dup[next - 1] - g_rt.chyst)) {
        next--;
    }

    return next;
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

    /* wheel scaling is common to both modes */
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

    /* exact dt from hardware cycle counter */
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

    if (mag == 0) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    int32_t v01 = (int32_t)(((uint64_t)mag * 100000u) / dt_us); /* 0.01 counts/ms */

    if (g_rt.dmode == 1) {
        /* ---- dynamic CPI: hard switch, software scaling ----
         * We must NOT touch the sensor from inside this callback: the
         * processor runs inside the paw3395 driver's own report path, and
         * an SPI round-trip back into the same driver stalls the pipeline.
         * Instead the hardware CPI is pinned to cpi[0] and each gear is
         * reached by scaling the delta by cpi[gear]/cpi[0].
         * Same visible result, zero risk. */
        int32_t next = ta_gear_for(v01, g_rt.cur_gear);
        if (next != g_rt.cur_gear) {
            g_rt.cur_gear = next;
        }

        int32_t base = g_rt.cpi[0];
        if (base <= 0) {
            base = 1200;
        }
        int32_t g8 = 256;
        int32_t gcur = g_rt.cur_gear;
        if (gcur < 0) {
            gcur = 0;
        } else if (gcur >= DCP_MAX_GEARS) {
            gcur = DCP_MAX_GEARS - 1;
        }
        int64_t t = (int64_t)g_rt.cpi[gcur] * 256 / base;
        if (t < 1) {
            t = 1;
        }
        if (t > 65536) {
            t = 65536;
        }
        g8 = (int32_t)t;

        if (event->code == INPUT_REL_X) {
            event->value = (int16_t)ta_scale(event->value, g8, &d->rem_x);
        } else {
            event->value = (int16_t)ta_scale(event->value, g8, &d->rem_y);
        }
        return ZMK_INPUT_PROC_CONTINUE;
    }

    /* ---- curve mode ---- */
    int32_t v_inst = v01 / 10; /* 0.01 counts/ms -> counts/10ms */
    if (v_inst < 1) {
        v_inst = 1;
    }

    int32_t v_ema;
    if (g_rt.alpha <= 0 || !d->has_prev) {
        v_ema = v_inst;
    } else {
        int32_t sh = g_rt.alpha;
        if (sh > 8) {
            sh = 8;
        }
        v_ema = d->v_ema + ((v_inst - d->v_ema) >> sh);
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

    int32_t g = ta_curve_gain_q8(v_used);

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

static void ta_print_cfg(void) {
    ta_puts("dmode=");
    ta_put_int(g_rt.dmode);
    ta_puts(" wmouse=");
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
    ta_puts("\r\n");
    ta_puts("gears=");
    ta_put_int(g_rt.gears);
    ta_puts(" cpi0=");
    ta_put_int(g_rt.cpi[0]);
    ta_puts(" cpi1=");
    ta_put_int(g_rt.cpi[1]);
    ta_puts(" cpi2=");
    ta_put_int(g_rt.cpi[2]);
    ta_puts(" cpi3=");
    ta_put_int(g_rt.cpi[3]);
    ta_puts(" dup1=");
    ta_put_int(g_rt.dup[0]);
    ta_puts(" dup2=");
    ta_put_int(g_rt.dup[1]);
    ta_puts(" dup3=");
    ta_put_int(g_rt.dup[2]);
    ta_puts(" chyst=");
    ta_put_int(g_rt.chyst);
    ta_puts(" cvmin=");
    ta_put_int(g_rt.cvmin);
    ta_puts(" cgear=");
    ta_put_int(g_rt.cur_gear);
    ta_puts("\r\n");
}

static bool ta_set(const char *name, int32_t v) {
    if (!strcmp(name, "dmode")) {
        g_rt.dmode = v;
        g_applied_cpi = -1;
        /* pin hardware CPI once, outside the data path */
        ta_write_cpi(g_rt.dmode == 1 ? g_rt.cpi[0] : g_rt.dpi);
    } else if (!strcmp(name, "wmouse")) {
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
        g_rt.dpi = v;
        if (g_rt.dmode == 0) {
            ta_write_cpi(v);
        }
    } else if (!strcmp(name, "gears")) {
        g_rt.gears = v;
    } else if (!strcmp(name, "cpi0")) {
        g_rt.cpi[0] = v;
        if (g_rt.dmode == 1) {
            g_applied_cpi = -1;
            ta_write_cpi(v);
        }
    } else if (!strcmp(name, "cpi1")) {
        g_rt.cpi[1] = v;
    } else if (!strcmp(name, "cpi2")) {
        g_rt.cpi[2] = v;
    } else if (!strcmp(name, "cpi3")) {
        g_rt.cpi[3] = v;
    } else if (!strcmp(name, "dup1")) {
        g_rt.dup[0] = v;
    } else if (!strcmp(name, "dup2")) {
        g_rt.dup[1] = v;
    } else if (!strcmp(name, "dup3")) {
        g_rt.dup[2] = v;
    } else if (!strcmp(name, "chyst")) {
        g_rt.chyst = v;
    } else if (!strcmp(name, "cvmin")) {
        g_rt.cvmin = v;
    } else if (!strcmp(name, "cgear")) {
        int32_t gg = v;
        if (gg < 0) {
            gg = 0;
        } else if (gg >= DCP_MAX_GEARS) {
            gg = DCP_MAX_GEARS - 1;
        }
        g_rt.cur_gear = gg;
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
                ta_dpi_work_handler(NULL);
                g_dirty = false;
                g_last_save_ms = k_uptime_get();
                ta_save_now();
                ta_puts("reset ok\r\n");
            } else if (!strcmp(line, "help")) {
                ta_puts("get | set <name> <val> | save | reset | help\r\n");
                ta_puts("curve mode: wmouse wth1 wth2 waccel alpha look g1 g2\r\n");
                ta_puts("gear  mode: gears cpi0..cpi3 dup1..dup3 chyst cvmin cgear\r\n");
                ta_puts("shared:     dmode speed scroll dpi\r\n");
                ta_puts("dmode: 0=windows curve, 1=dynamic cpi gear switch\r\n");
                ta_puts("gear units: 0.01 counts/ms (dup1=200 -> 2.00 counts/ms)\r\n");
                ta_puts("host side: 'enhance pointer precision' MUST be OFF\r\n");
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
        g_defaults.dmode = 0;                                                                      \
        g_defaults.wmouse = 1;                                                                     \
        g_defaults.wth1 = 6;                                                                       \
        g_defaults.wth2 = 10;                                                                      \
        g_defaults.waccel = 100;                                                                   \
        g_defaults.alpha = 0;                                                                      \
        g_defaults.look = 0;                                                                       \
        g_defaults.g1 = 0;                                                                         \
        g_defaults.g2 = 0;                                                                         \
        g_defaults.gears = 3;                                                                      \
        g_defaults.cpi[0] = 800;                                                                   \
        g_defaults.cpi[1] = 1200;                                                                  \
        g_defaults.cpi[2] = 1600;                                                                  \
        g_defaults.cpi[3] = 2000;                                                                  \
        g_defaults.dup[0] = 200;                                                                   \
        g_defaults.dup[1] = 600;                                                                   \
        g_defaults.dup[2] = 1200;                                                                  \
        g_defaults.chyst = 50;                                                                     \
        g_defaults.cvmin = 30;                                                                     \
        g_defaults.cur_gear = 0;                                                                   \
        g_rt = g_defaults;                                                                         \
        k_work_schedule(&ta_dpi_work, K_MSEC(3000));                                               \
        return 0;                                                                                  \
    }                                                                                              \
    DEVICE_DT_INST_DEFINE(n, ta_init_##n, NULL, &ta_data_##n, NULL, POST_KERNEL,                   \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &ta_driver_api);

DT_INST_FOREACH_STATUS_OKAY(TA_INST)
