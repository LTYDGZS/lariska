/*
 * Windows Pointer Ballistics 澶嶇幇 + 杩愯鏃堕厤缃? *
 * 涓ユ牸鎸?SmoothMouseXCurve / SmoothMouseYCurve 鐨?5 涓叧閿偣鍋氬垎娈电嚎鎬ф彃鍊硷紝
 * 涓嶅仛浠讳綍杩炵画鍑芥暟鎷熷悎銆傝秴杩囩 5 鐐圭敤鏈€鍚庝袱鐐圭殑鏂滅巼绾挎€у鎺ㄣ€? *
 * 閫熷害 = 鏈抚浣嶇Щ鍚戦噺鐨勬ā闀匡紙sqrt(dx虏+dy虏)锛夈€? * 鍚屼竴涓爣閲忕郴鏁颁綔鐢ㄥ埌 dx 鍜?dy锛屼笉鍒嗗埆鐙珛鍔犻€?X / Y 杞淬€? *
 * 鏇茬嚎褰掍竴鍖栵細浠ョ涓€娈垫枩鐜囦负 1.0脳锛屼娇浣庨€熸淇濇寔 1:1銆? */

#define DT_DRV_COMPAT zmk_input_processor_threshold_accel

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/settings/settings.h>
#include <zephyr/drivers/sensor.h>
#include <paw3395.h>
#include <drivers/input_processor.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/logging/log.h>
#include <string.h>
#include <stdlib.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define TA_ONE_Q8 256

/* ------------------------------------------------------------------ */
/* Windows 榛樿寮归亾鏇茬嚎锛?6.16 瀹氱偣锛屽彇姣忎釜 POINT 鐨?X 鍒嗛噺锛?          */
/* SmoothMouseXCurve: 0, 0x6E15, 0x14000, 0x3DC29, 0x280000            */
/* SmoothMouseYCurve: 0, 0x111FD, 0x42400, 0x12FC00, 0x1BBC000         */
/* ------------------------------------------------------------------ */
static const int32_t WIN_X[5] = {0, 0x6E15, 0x14000, 0x3DC29, 0x280000};
static const int32_t WIN_Y[5] = {0, 0x111FD, 0x42400, 0x12FC00, 0x1BBC000};

/* 绗竴娈垫枩鐜囷紙16.16锛夛紝鐢ㄤ簬鎶婃洸绾垮綊涓€鍖栧埌 1.0脳 */
#define WIN_BASE_SLOPE ((int64_t)70141 * 65536 / 28181) /* 鈮?63105 */

/* ------------------------------------------------------------------ */

struct ta_rt {
    int32_t speed;   /* 鍏ㄥ眬鍩虹鍊嶇巼锛岀櫨鍒嗘瘮 */
    int32_t scroll;  /* 婊氳疆鍊嶇巼锛岀櫨鍒嗘瘮 */
    int32_t dpi;     /* 浼犳劅鍣?CPI */
    int32_t wmouse;  /* 0=閫忎紶 1=鍔犻€?2=鍔犻€?浜岀骇闃堝€肩炕鍊?*/
    int32_t wth1;    /* MouseThreshold1锛岄粯璁?6 */
    int32_t wth2;    /* MouseThreshold2锛岄粯璁?10 */
    int32_t waccel;  /* mouseaccel 棰濆鍊嶇巼锛岀櫨鍒嗘瘮 */
};

static struct ta_rt g_rt = {
    .speed = 100,
    .scroll = 100,
    .dpi = 1200,
    .wmouse = 1,
    .wth1 = 6,
    .wth2 = 10,
    .waccel = 100,
};

static struct ta_rt g_defaults;

/* 供 btn_remap.c 使用。当前 keymap 直接用 &mkp，此表仅为满足链接 */
uint8_t ta_btn_map[5] = {1, 2, 3, 4, 5};

/* ------------------------------------------------------------------ */
/* 鍙傛暟鎸佷箙鍖?                                                         */
/* ------------------------------------------------------------------ */

static void ta_save_now(void);

static void ta_save_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    ta_save_now();
}

static K_WORK_DELAYABLE_DEFINE(ta_save_work, ta_save_work_handler);

static void ta_save_now(void) { settings_save_one("ta/rt", &g_rt, sizeof(g_rt)); }

static void ta_save_deferred(void) { k_work_reschedule(&ta_save_work, K_MSEC(2500)); }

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
        if (g_rt.wmouse < 0 || g_rt.wmouse > 2 || g_rt.wth1 < 0 || g_rt.wth2 < 0 ||
            g_rt.waccel < 1 || g_rt.speed < 1 || g_rt.dpi < 50 || g_rt.dpi > 26000) {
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

static const struct device *ta_mouse_dev(void) { return DEVICE_DT_GET(DT_NODELABEL(mou0)); }

static bool ta_apply_dpi(void) {
    const struct device *dev = ta_mouse_dev();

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
/* 鏁存暟骞虫柟鏍?                                                         */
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
/* Windows 寮归亾瀛︽牳蹇?                                                 */
/* ------------------------------------------------------------------ */

/* 鍦?5 涓叧閿偣涓婂仛鍒嗘绾挎€ф彃鍊硷紙杈撳叆杈撳嚭閮芥槸 16.16锛夛紝
 * 瓒呭嚭绗?5 鐐圭敤鏈€鍚庝袱鐐规枩鐜囩嚎鎬у鎺ㄣ€?*/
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

    /* 澶栨帹锛氭渶鍚庝袱鐐圭殑鐩寸嚎 */
    {
        int64_t x0 = WIN_X[3], x1 = WIN_X[4];
        int64_t y0 = WIN_Y[3], y1 = WIN_Y[4];
        return y1 + (x - x1) * (y1 - y0) / (x1 - x0);
    }
}

/* 杩斿洖 Q8 绯绘暟锛?56 = 1.0脳锛?*/
static int32_t ta_ballistics_gain_q8(int32_t s_counts) {
    int64_t x = (int64_t)s_counts << 16; /* counts 鈫?16.16 */

    if (x <= WIN_X[0]) {
        return TA_ONE_Q8;
    }

    int64_t y = ta_win_interp(x);
    if (y <= 0) {
        return TA_ONE_Q8;
    }

    /* 绯绘暟 = (y / x) / 绗竴娈垫枩鐜?*/
    int64_t ratio = (y << 16) / x;             /* 16.16 */
    int64_t g = ratio * TA_ONE_Q8 / WIN_BASE_SLOPE;

    if (g < TA_ONE_Q8) {
        g = TA_ONE_Q8; /* 涓嶅噺閫?*/
    }
    if (g > 64 * TA_ONE_Q8) {
        g = 64 * TA_ONE_Q8;
    }
    return (int32_t)g;
}

/* 缁煎悎绯绘暟锛歐indows 鏇茬嚎 脳 mouseaccel 脳 mousespeed */
static int32_t ta_total_gain_q8(int32_t mag) {
    int32_t g = TA_ONE_Q8;

    if (g_rt.wmouse != 0 && mag >= g_rt.wth1) {
        g = ta_ballistics_gain_q8(mag);

        if (g_rt.wmouse >= 2 && g_rt.wth2 > 0 && mag >= g_rt.wth2) {
            g *= 2;
        }
    }

    g = (int32_t)(((int64_t)g * g_rt.waccel) / 100);
    g = (int32_t)(((int64_t)g * g_rt.speed) / 100);

    return g;
}

/* ------------------------------------------------------------------ */
/* 杈撳叆澶勭悊鍣?                                                         */
/* ------------------------------------------------------------------ */

struct ta_data {
    int32_t rem_x;
    int32_t rem_y;
    int32_t rem_wheel;
    int32_t last_x;
    int32_t last_y;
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

    /* 婊氳疆鍙仛鍊嶇巼缂╂斁 */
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

    /* 璁板綍鏈€鏂扮殑涓€瀵逛綅绉伙紝鐢ㄤ簬浼扮畻鍚戦噺妯￠暱 */
    if (event->code == INPUT_REL_X) {
        d->last_x = event->value;
    } else {
        d->last_y = event->value;
    }

    uint32_t mag = ta_isqrt((uint32_t)(d->last_x * d->last_x) +
                            (uint32_t)(d->last_y * d->last_y));

    int32_t g = ta_total_gain_q8((int32_t)mag);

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
/* 涓插彛鍛戒护                                                            */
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
    ta_puts("wmouse=");
    ta_put_int(g_rt.wmouse);
    ta_puts(" wth1=");
    ta_put_int(g_rt.wth1);
    ta_puts(" wth2=");
    ta_put_int(g_rt.wth2);
    ta_puts(" waccel=");
    ta_put_int(g_rt.waccel);
    ta_puts(" speed=");
    ta_put_int(g_rt.speed);
    ta_puts(" scroll=");
    ta_put_int(g_rt.scroll);
    ta_puts(" dpi=");
    ta_put_int(g_rt.dpi);
    ta_puts("\r\n");
}

static bool ta_set(const char *name, int32_t v) {
    if (!strcmp(name, "wmouse")) {
        g_rt.wmouse = CLAMP(v, 0, 2);
    } else if (!strcmp(name, "wth1")) {
        g_rt.wth1 = CLAMP(v, 0, 1000);
    } else if (!strcmp(name, "wth2")) {
        g_rt.wth2 = CLAMP(v, 0, 1000);
    } else if (!strcmp(name, "waccel")) {
        g_rt.waccel = CLAMP(v, 1, 2000);
    } else if (!strcmp(name, "speed")) {
        g_rt.speed = CLAMP(v, 1, 2000);
    } else if (!strcmp(name, "scroll")) {
        g_rt.scroll = CLAMP(v, 1, 2000);
    } else if (!strcmp(name, "dpi")) {
        g_rt.dpi = CLAMP(v, 50, 26000);
        ta_apply_dpi();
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
                ta_save_now();
                ta_puts("saved\r\n");
            } else if (!strcmp(line, "reset")) {
                g_rt = g_defaults;
                ta_apply_dpi();
                ta_save_now();
                ta_puts("reset ok\r\n");
                ta_print_cfg();
            } else if (!strcmp(line, "help")) {
                ta_puts("get | set <name> <val> | save | reset | help\r\n");
                ta_puts("names: wmouse wth1 wth2 waccel speed scroll dpi\r\n");
                ta_puts("wmouse: 0=off 1=on 2=on+double above wth2\r\n");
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
                    ta_print_cfg();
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
                    ta_cmd_thread, NULL, NULL, NULL, K_PRIO_PREEMPT(10), 0, K_NO_WAIT);
    return 0;
}

SYS_INIT(ta_cmd_start, APPLICATION, 90);
#endif /* TA_HAS_CDC */

/* ------------------------------------------------------------------ */
/* 璁惧鍒濆鍖?                                                         */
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
        g_rt = g_defaults;                                                                         \
        k_work_schedule(&ta_dpi_work, K_MSEC(3000));                                               \
        return 0;                                                                                  \
    }                                                                                              \
    DEVICE_DT_INST_DEFINE(n, ta_init_##n, NULL, &ta_data_##n, NULL, POST_KERNEL,                   \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &ta_driver_api);

DT_INST_FOREACH_STATUS_OKAY(TA_INST)
