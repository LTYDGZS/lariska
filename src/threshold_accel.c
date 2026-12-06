/*
 * Threshold-based acceleration input processor for ZMK  (v4)
 *
 * 曲线：两段阈值 + 可切换的过渡曲线
 *
 *   1) v <= t1   : 严格 1.0x
 *   2) t1 .. 中点 : 形状函数从 1.0x 升到 k1
 *   3) 中点 .. t2 : 形状函数从 k1 升到 k1*k2
 *   4) v >= t2   : 封顶 k1*k2
 *
 * curve 参数（运行时可切）：
 *   0 = 平滑 S 曲线   s = t^2 (3 - 2t)      （默认，两端都缓）
 *   1 = 三次缓入      s = t^3               （前段更保守，后段更猛）
 *   2 = 三次缓出      s = 1 - (1-t)^3       （前段起得快，后段封住）
 *
 * 串口命令（USB CDC ACM）：
 *   get | set <name> <val> | reset | help
 *   names: t1 t2 k1 k2 gmin gmax vmin vmax smooth curve
 */

#define DT_DRV_COMPAT zmk_input_processor_threshold_accel

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/settings/settings.h>
#include <zephyr/drivers/sensor.h>
#include <paw3395.h>
#include <drivers/input_processor.h>

#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#include <zephyr/logging/log.h>
LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define TA_ONE_Q8 256

struct ta_rt {
    int32_t t1;
    int32_t t2;
    int32_t k1;      /* 百分比 */
    int32_t k2;      /* 百分比 */
    int32_t gmin;
    int32_t gmax;
    int32_t vmin;
    int32_t vmax;
    int32_t smooth;
    int32_t curve;   /* 0=S曲线 1=三次缓入 2=三次缓出 */
    int32_t scroll;  /* 滚轮倍率（百分比，100 = 原速） */
    int32_t speed;   /* 全局基础倍率（百分比，100 = 1:1） */
    int32_t decay;   /* 加速衰减：-1..-100，每帧掉落百分比，越负衰减越快 */
    int32_t dpi;     /* 传感器 CPI，50 ~ 26000 */
    int32_t btn[5];  /* 5 个物理按键的映射：0=禁用 1=左 2=右 3=中 4=侧4 5=侧5 */
    int32_t mode;    /* 0=速度加速 1=距离加速 */
};

static struct ta_rt g_rt = {
    .t1 = 12000, .t2 = 30000, .k1 = 150, .k2 = 200,
    .gmin = 100, .gmax = 100, .vmin = 0, .vmax = 6000, .smooth = 2, .curve = 1,
    .scroll = 100, .speed = 100, .decay = -6, .dpi = 1200,
    .btn = {1, 2, 3, 4, 5}, .mode = 1,
};

/* 供 btn_remap.c 使用 */
uint8_t ta_btn_map[5] = {1, 2, 3, 4, 5};

static void ta_sync_btn_map(void) {
    for (int i = 0; i < 5; i++) {
        int32_t v = g_rt.btn[i];
        if (v < 0) {
            v = 0;
        } else if (v > 5) {
            v = 5;
        }
        ta_btn_map[i] = (uint8_t)v;
    }
}
static struct ta_rt g_defaults;
static bool g_rt_ready;

/* ---------- 参数持久化（NVS / settings） ---------- */

static void ta_save_now(void);

static void ta_save_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    ta_save_now();
}

static K_WORK_DELAYABLE_DEFINE(ta_save_work, ta_save_work_handler);

static void ta_save_now(void) {
    settings_save_one("ta/rt", &g_rt, sizeof(g_rt));
}

/* 延迟自动保存：连续修改时只在最后一次之后写一次 flash */
static void ta_save_deferred(void) {
    k_work_reschedule(&ta_save_work, K_MSEC(2500));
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
        /* 简单合法性检查 */
        /* 合法性检查：只拦明显损坏的数据 */
        if (g_rt.t2 <= 0 || g_rt.k1 < 1 || g_rt.k2 < 1 || g_rt.speed < 1 ||
            g_rt.decay > -1 || g_rt.decay < -100 || g_rt.curve < 0 || g_rt.curve > 2 ||
            g_rt.smooth < 0 || g_rt.smooth > 8 || g_rt.dpi < 50 || g_rt.dpi > 26000 ||
            g_rt.mode < 0 || g_rt.mode > 1) {
            g_rt = g_defaults;
        }
        ta_sync_btn_map();
        return 0;
    }
    return -ENOENT;
}

SETTINGS_STATIC_HANDLER_DEFINE(ta_cfg, "ta", NULL, ta_settings_load_cb, NULL, NULL);

/* ---------- DPI 运行时设置 ---------- */

static const struct device *ta_mouse_dev(void) {
    return DEVICE_DT_GET(DT_NODELABEL(mou0));
}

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

struct ta_data {
    uint32_t last_cyc;
    int32_t speed;
    int32_t accum;
    int32_t rem_x;
    int32_t rem_y;
    int32_t rem_wheel;
    int32_t dist;    /* 距离模式：本次连续移动累计的 counts */
    int32_t idle;    /* 距离模式：连续空帧计数 */
    bool started;
};

static int32_t to_q8(int32_t pct) { return (pct * TA_ONE_Q8) / 100; }

/* 形状函数：输入 t (0..256)，输出 s (0..256) */
static int32_t ta_shape(int32_t t) {
    if (t < 0) {
        t = 0;
    } else if (t > TA_ONE_Q8) {
        t = TA_ONE_Q8;
    }

    int32_t t2 = (t * t) / TA_ONE_Q8;   /* t^2 */

    if (g_rt.curve == 1) {
        /* 三次缓入：t^3 */
        return (t2 * t) / TA_ONE_Q8;
    } else if (g_rt.curve == 2) {
        /* 三次缓出：1 - (1-t)^3 */
        int32_t u = TA_ONE_Q8 - t;
        int32_t u2 = (u * u) / TA_ONE_Q8;
        int32_t u3 = (u2 * u) / TA_ONE_Q8;
        return TA_ONE_Q8 - u3;
    }

    /* 默认：平滑 S 曲线 t^2 (3 - 2t) */
    return (t2 * (3 * TA_ONE_Q8 - 2 * t)) / TA_ONE_Q8;
}

/* 在 [a,b] 区间内插值，range_q8 为增益变化量 */
static int32_t ta_interp(int32_t v, int32_t a, int32_t b, int32_t range_q8) {
    if (b <= a) {
        return range_q8;
    }
    int32_t t = ((v - a) * TA_ONE_Q8) / (b - a);
    return (range_q8 * ta_shape(t)) / TA_ONE_Q8;
}

static int32_t ta_gain_for_speed(int32_t v) {
    int32_t k1_q8 = to_q8(g_rt.k1);
    int64_t max_q8_64 = ((int64_t)g_rt.k1 * g_rt.k2 * TA_ONE_Q8) / 10000;
    if (max_q8_64 > 65536) {
        max_q8_64 = 65536; /* 上限 256 倍，防止溢出 */
    }
    int32_t max_q8 = (int32_t)max_q8_64;
    int32_t t1 = g_rt.t1;
    int32_t t2 = g_rt.t2;
    int32_t mid = (t1 + t2) / 2;
    int32_t g;

    if (v <= t1) {
        g = TA_ONE_Q8;
    } else if (v >= t2) {
        g = max_q8;
    } else if (v <= mid) {
        g = TA_ONE_Q8 + ta_interp(v, t1, mid, k1_q8 - TA_ONE_Q8);
    } else {
        g = k1_q8 + ta_interp(v, mid, t2, max_q8 - k1_q8);
    }

    /* 全局加速度（可选，默认关闭） */
    if (g_rt.vmax > g_rt.vmin && (g_rt.gmin != 100 || g_rt.gmax != 100)) {
        int32_t t;
        if (v <= g_rt.vmin) {
            t = 0;
        } else if (v >= g_rt.vmax) {
            t = TA_ONE_Q8;
        } else {
            t = ((v - g_rt.vmin) * TA_ONE_Q8) / (g_rt.vmax - g_rt.vmin);
        }
        int32_t ag = to_q8(g_rt.gmin) +
                     (((to_q8(g_rt.gmax) - to_q8(g_rt.gmin)) * t) / TA_ONE_Q8);
        g = (g * ag) / TA_ONE_Q8;
    }

    return g;
}

static int ta_handle_event(const struct device *dev, struct input_event *event, uint32_t param1,
                           uint32_t param2, struct zmk_input_processor_state *state) {
    struct ta_data *d = dev->data;

    ARG_UNUSED(param1);
    ARG_UNUSED(param2);
    ARG_UNUSED(state);

    if (event->sync) {
        uint32_t now = k_cycle_get_32();
        if (!d->started) {
            d->last_cyc = now;
            d->started = true;
            d->accum = 0;
            return ZMK_INPUT_PROC_CONTINUE;
        }

        uint32_t dt_us = k_cyc_to_us_floor32(now - d->last_cyc);
        if (dt_us < 200) {
            dt_us = 200;
        } else if (dt_us > 10000) {
            dt_us = 10000;
        }

        int32_t inst = (d->accum * 1000000) / (int32_t)dt_us;

        /* 上升用 smooth 控制；下降用 decay 控制（百分比，越负掉得越快） */
        int32_t rise = g_rt.smooth;
        if (rise < 0) {
            rise = 0;
        } else if (rise > 8) {
            rise = 8;
        }

        int32_t drop = -g_rt.decay; /* 1..100，每帧掉落百分比 */
        if (drop < 1) {
            drop = 1;
        } else if (drop > 100) {
            drop = 100;
        }

        if (g_rt.mode == 1) {
            /* ---- 距离模式：累计本次连续移动的位移，停手就清零 ---- */
            if (d->accum == 0) {
                d->idle++;
                if (d->idle > 25 && drop > 0) {
                    /* 约 25ms 内没有移动 → 本次行程结束 */
                    d->dist = 0;
                    d->idle = 0;
                }
            } else {
                d->idle = 0;
                d->dist += d->accum;
                if (d->dist > 2000000) {
                    d->dist = 2000000;
                }
            }
            d->speed = d->dist;
        } else {
            /* ---- 速度模式：按 counts/秒 估算瞬时速度 ---- */
            if (d->speed == 0) {
                d->speed = inst;
            } else if (inst >= d->speed) {
                d->speed += (inst - d->speed) >> rise;
            } else {
                d->speed -= (d->speed * drop) / 100;
                if (d->speed < inst) {
                    d->speed = inst;
                }
            }
        }

        d->last_cyc = now;
        d->accum = 0;
        return ZMK_INPUT_PROC_CONTINUE;
    }

    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    /* 滚轮：只做倍率缩放，不参与加速 */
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

    int32_t *rem;
    switch (event->code) {
    case INPUT_REL_X:
        rem = &d->rem_x;
        break;
    case INPUT_REL_Y:
        rem = &d->rem_y;
        break;
    default:
        return ZMK_INPUT_PROC_CONTINUE;
    }

    int32_t val = event->value;
    if (val == 0) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    d->accum += (val < 0) ? -val : val;

    /* 限制单次位移，避免乘法溢出 */
    if (val > 1024) {
        val = 1024;
    } else if (val < -1024) {
        val = -1024;
    }

    int32_t g = ta_gain_for_speed(d->speed);

    /* 最终增益 = 曲线增益 × 全局基础倍率 */
    int64_t num = (int64_t)val * g * g_rt.speed + *rem;
    int32_t den = TA_ONE_Q8 * 100;
    int32_t out = (int32_t)(num / den);
    *rem = (int32_t)(num - (int64_t)out * den);

    if (out > 32767) {
        out = 32767;
    } else if (out < -32767) {
        out = -32767;
    }

    event->value = (int16_t)out;
    return ZMK_INPUT_PROC_CONTINUE;
}

static struct zmk_input_processor_driver_api ta_api = {
    .handle_event = ta_handle_event,
};

/* ---------- 串口命令接口 ---------- */

#if DT_NODE_EXISTS(DT_NODELABEL(cdc_acm_uart0))
#define TA_HAS_CDC 1
#else
#define TA_HAS_CDC 0
#endif

#if TA_HAS_CDC

static void ta_puts(const struct device *uart, const char *s) {
    while (*s) {
        uart_poll_out(uart, (unsigned char)*s++);
    }
}

static void ta_print_cfg(const struct device *uart) {
    char buf[240];
    snprintf(buf, sizeof(buf),
             "t1=%d t2=%d k1=%d k2=%d gmin=%d gmax=%d vmin=%d vmax=%d smooth=%d curve=%d "
             "scroll=%d speed=%d decay=%d dpi=%d mode=%d "
             "btn0=%d btn1=%d btn2=%d btn3=%d btn4=%d\r\n",
             g_rt.t1, g_rt.t2, g_rt.k1, g_rt.k2, g_rt.gmin, g_rt.gmax, g_rt.vmin, g_rt.vmax,
             g_rt.smooth, g_rt.curve, g_rt.scroll, g_rt.speed, g_rt.decay, g_rt.dpi, g_rt.mode,
             g_rt.btn[0], g_rt.btn[1], g_rt.btn[2], g_rt.btn[3], g_rt.btn[4]);
    ta_puts(uart, buf);
}

static bool ta_set(const char *name, int32_t v) {
    if (!strcmp(name, "t1")) {
        g_rt.t1 = CLAMP(v, 0, 5000000);
    } else if (!strcmp(name, "t2")) {
        g_rt.t2 = CLAMP(v, 0, 5000000);
    } else if (!strcmp(name, "k1")) {
        g_rt.k1 = CLAMP(v, 1, 2000);
    } else if (!strcmp(name, "k2")) {
        g_rt.k2 = CLAMP(v, 1, 2000);
    } else if (!strcmp(name, "gmin")) {
        g_rt.gmin = CLAMP(v, 1, 2000);
    } else if (!strcmp(name, "gmax")) {
        g_rt.gmax = CLAMP(v, 1, 2000);
    } else if (!strcmp(name, "vmin")) {
        g_rt.vmin = CLAMP(v, 0, 5000000);
    } else if (!strcmp(name, "vmax")) {
        g_rt.vmax = CLAMP(v, 0, 5000000);
    } else if (!strcmp(name, "smooth")) {
        g_rt.smooth = CLAMP(v, 0, 8);
    } else if (!strcmp(name, "curve")) {
        g_rt.curve = CLAMP(v, 0, 2);
    } else if (!strcmp(name, "scroll")) {
        g_rt.scroll = CLAMP(v, 1, 2000);
    } else if (!strcmp(name, "speed")) {
        g_rt.speed = CLAMP(v, 1, 2000);
    } else if (!strcmp(name, "decay")) {
        g_rt.decay = CLAMP(v, -100, -1);
    } else if (!strcmp(name, "dpi")) {
        g_rt.dpi = CLAMP(v, 50, 26000);
        ta_apply_dpi();
    } else if (!strcmp(name, "mode")) {
        g_rt.mode = CLAMP(v, 0, 1);
    } else if (!strncmp(name, "btn", 3) && name[3] >= '0' && name[3] <= '4' && name[4] == '\0') {
        int idx = name[3] - '0';
        g_rt.btn[idx] = CLAMP(v, 0, 5);
        ta_sync_btn_map();
    } else {
        return false;
    }
    return true;
}

static void ta_cmd(const struct device *uart, char *line) {
    char *cmd = strtok(line, " ");
    if (!cmd) {
        return;
    }

    if (!strcmp(cmd, "get")) {
        ta_print_cfg(uart);
    } else if (!strcmp(cmd, "help")) {
        ta_puts(uart, "commands: get | set <name> <val> | save | reset | help\r\n");
        ta_puts(uart, "names: t1 t2 k1 k2 gmin gmax vmin vmax smooth curve scroll speed decay dpi btn0..btn4\r\n");
        ta_puts(uart, "curve: 0=smoothstep 1=cubic-in 2=cubic-out\r\n");
    } else if (!strcmp(cmd, "reset")) {
        g_rt = g_defaults;
        ta_save_now();
        ta_puts(uart, "reset ok\r\n");
        ta_print_cfg(uart);
    } else if (!strcmp(cmd, "set")) {
        char *name = strtok(NULL, " ");
        char *val = strtok(NULL, " ");
        if (!name || !val) {
            ta_puts(uart, "err: set <name> <val>\r\n");
            return;
        }
        int32_t v = (int32_t)atoi(val);
        if (ta_set(name, v)) {
            ta_save_deferred();
            ta_puts(uart, "ok\r\n");
            ta_print_cfg(uart);
        } else {
            ta_puts(uart, "err: unknown name\r\n");
        }
    } else if (!strcmp(cmd, "save")) {
        ta_save_now();
        ta_puts(uart, "saved\r\n");
    } else {
        ta_puts(uart, "err: unknown command (try help)\r\n");
    }
}

K_THREAD_STACK_DEFINE(ta_cmd_stack, 1024);
static struct k_thread ta_cmd_thread_data;

static void ta_cmd_thread(void *p1, void *p2, void *p3) {
    const struct device *uart = DEVICE_DT_GET(DT_NODELABEL(cdc_acm_uart0));
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    if (!device_is_ready(uart)) {
        return;
    }

    k_msleep(3000);

    char line[64];
    int n = 0;

    for (;;) {
        unsigned char ch;
        if (uart_poll_in(uart, &ch) == 0) {
            if (ch == '\r' || ch == '\n') {
                if (n > 0) {
                    line[n] = '\0';
                    ta_cmd(uart, line);
                    n = 0;
                }
            } else if (n < (int)sizeof(line) - 1) {
                line[n++] = (char)ch;
            }
        } else {
            k_msleep(5);
        }
    }
}

static int ta_cmd_start(void) {
    k_thread_create(&ta_cmd_thread_data, ta_cmd_stack, K_THREAD_STACK_SIZEOF(ta_cmd_stack),
                    ta_cmd_thread, NULL, NULL, NULL, K_PRIO_PREEMPT(10), 0, K_NO_WAIT);
    return 0;
}

SYS_INIT(ta_cmd_start, APPLICATION, 90);

#endif /* TA_HAS_CDC */

/* ---------- 实例化 ---------- */

#define TA_INST(n)                                                                                 \
    static struct ta_data ta_data_##n;                                                             \
    static int ta_init_##n(const struct device *dev) {                                             \
        ARG_UNUSED(dev);                                                                           \
        if (!g_rt_ready) {                                                                         \
            g_defaults.t1 = DT_INST_PROP(n, t1);                                                   \
            g_defaults.t2 = DT_INST_PROP(n, t2);                                                   \
            g_defaults.k1 = DT_INST_PROP(n, k1);                                                   \
            g_defaults.k2 = DT_INST_PROP(n, k2);                                                   \
            g_defaults.gmin = DT_INST_PROP(n, accel_gmin);                                         \
            g_defaults.gmax = DT_INST_PROP(n, accel_gmax);                                         \
            g_defaults.vmin = DT_INST_PROP(n, accel_vmin);                                         \
            g_defaults.vmax = DT_INST_PROP(n, accel_vmax);                                         \
            g_defaults.smooth = DT_INST_PROP(n, smoothing);                                        \
            g_defaults.curve = 1;                                                                  \
            g_defaults.scroll = 100;                                                               \
            g_defaults.speed = 100;                                                                \
            g_defaults.decay = -6;                                                                 \
            g_defaults.dpi = 1200;                                                                 \
            g_defaults.btn[0] = 1;                                                                 \
            g_defaults.btn[1] = 2;                                                                 \
            g_defaults.btn[2] = 3;                                                                 \
            g_defaults.btn[3] = 4;                                                                 \
            g_defaults.btn[4] = 5;                                                                 \
            g_defaults.mode = 1;                                                                   \
            g_rt = g_defaults;                                                                     \
            ta_sync_btn_map();                                                                     \
            g_rt_ready = true;                                                                     \
            k_work_schedule(&ta_dpi_work, K_MSEC(3000));                                           \
        }                                                                                          \
        return 0;                                                                                  \
    }                                                                                              \
    DEVICE_DT_INST_DEFINE(n, ta_init_##n, NULL, &ta_data_##n, NULL, POST_KERNEL,                   \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &ta_api);

DT_INST_FOREACH_STATUS_OKAY(TA_INST)
