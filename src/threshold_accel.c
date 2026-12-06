/*
 * Threshold-based acceleration input processor for ZMK
 *
 * 规格：
 *   v <  T1        -> 1.0x
 *   T1 <= v < T2   -> K1
 *   v >= T2        -> K1 * K2
 *
 *   再叠加全局加速度曲线（可选）：速度从 vmin 到 vmax，增益从 gmin 线性到 gmax
 *
 * 速度单位：counts / 秒
 * 增益单位：百分比整数（100 = 1.0x），内部换算成 Q8（256 = 1.0x）
 */

#define DT_DRV_COMPAT zmk_input_processor_threshold_accel

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <drivers/input_processor.h>

#include <zephyr/logging/log.h>
LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define TA_ONE_Q8 256

struct ta_config {
    int32_t t1;          /* 阈值1, counts/s */
    int32_t t2;          /* 阈值2, counts/s */
    int32_t k1_q8;       /* 第一段增益 (Q8) */
    int32_t k12_q8;      /* 第二段增益 = k1*k2 (Q8) */
    int32_t accel_gmin_q8;
    int32_t accel_gmax_q8;
    int32_t accel_vmin;
    int32_t accel_vmax;
    uint8_t shift;       /* 速度低通滤波的移位 */
};

struct ta_data {
    uint32_t last_cyc;
    int32_t speed;       /* 平滑后的速度 counts/s */
    int32_t accum;       /* 单次报告内的位移绝对值累计 */
    int32_t rem_x;       /* X 轴余数 (Q8) */
    int32_t rem_y;       /* Y 轴余数 (Q8) */
    bool started;
};

static int32_t ta_gain_for_speed(const struct ta_config *cfg, int32_t v) {
    int32_t g;

    /* --- 阶段 A：阈值倍率 --- */
    if (v >= cfg->t2) {
        g = cfg->k12_q8;
    } else if (v >= cfg->t1) {
        g = cfg->k1_q8;
    } else {
        g = TA_ONE_Q8;
    }

    /* --- 阶段 B：全局加速度（乘性叠加） --- */
    if (cfg->accel_vmax > cfg->accel_vmin) {
        int32_t t;
        if (v <= cfg->accel_vmin) {
            t = 0;
        } else if (v >= cfg->accel_vmax) {
            t = TA_ONE_Q8;
        } else {
            t = ((v - cfg->accel_vmin) * TA_ONE_Q8) / (cfg->accel_vmax - cfg->accel_vmin);
        }
        int32_t ag = cfg->accel_gmin_q8 +
                     (((cfg->accel_gmax_q8 - cfg->accel_gmin_q8) * t) / TA_ONE_Q8);
        g = (g * ag) / TA_ONE_Q8;
    }

    return g;
}

static int ta_handle_event(const struct device *dev, struct input_event *event, uint32_t param1,
                           uint32_t param2, struct zmk_input_processor_state *state) {
    const struct ta_config *cfg = dev->config;
    struct ta_data *d = dev->data;

    ARG_UNUSED(param1);
    ARG_UNUSED(param2);
    ARG_UNUSED(state);

    /* --- 一次报告结束：更新速度估计 --- */
    if (event->sync) {
        uint32_t now = k_cycle_get_32();
        if (!d->started) {
            d->last_cyc = now;
            d->started = true;
            d->accum = 0;
            return ZMK_INPUT_PROC_CONTINUE;
        }

        uint32_t dt_cyc = now - d->last_cyc;
        uint32_t dt_us = k_cyc_to_us_floor32(dt_cyc);

        /* 1ms(1000Hz) ~ 10ms 之间夹紧，避免异常值 */
        if (dt_us < 200) {
            dt_us = 200;
        } else if (dt_us > 10000) {
            dt_us = 10000;
        }

        int32_t inst = (d->accum * 1000000) / (int32_t)dt_us;

        if (d->speed == 0) {
            d->speed = inst;
        } else {
            d->speed += (inst - d->speed) >> cfg->shift;
        }

        d->last_cyc = now;
        d->accum = 0;
        return ZMK_INPUT_PROC_CONTINUE;
    }

    if (event->type != INPUT_EV_REL) {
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

    int32_t g = ta_gain_for_speed(cfg, d->speed);

    int32_t scaled = val * g + *rem;
    int32_t out = scaled / TA_ONE_Q8;
    *rem = scaled - out * TA_ONE_Q8;

    /* HID 报告是 16 位有符号，夹紧防止溢出 */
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

#define TA_INST(n)                                                                                 \
    static const struct ta_config ta_config_##n = {                                                \
        .t1 = DT_INST_PROP(n, t1),                                                                 \
        .t2 = DT_INST_PROP(n, t2),                                                                 \
        .k1_q8 = (DT_INST_PROP(n, k1) * TA_ONE_Q8) / 100,                                          \
        .k12_q8 = ((DT_INST_PROP(n, k1) * DT_INST_PROP(n, k2)) * TA_ONE_Q8) / 10000,               \
        .accel_gmin_q8 = (DT_INST_PROP(n, accel_gmin) * TA_ONE_Q8) / 100,                          \
        .accel_gmax_q8 = (DT_INST_PROP(n, accel_gmax) * TA_ONE_Q8) / 100,                          \
        .accel_vmin = DT_INST_PROP(n, accel_vmin),                                                 \
        .accel_vmax = DT_INST_PROP(n, accel_vmax),                                                 \
        .shift = DT_INST_PROP(n, smoothing),                                                       \
    };                                                                                             \
    static struct ta_data ta_data_##n;                                                             \
    DEVICE_DT_INST_DEFINE(n, NULL, NULL, &ta_data_##n, &ta_config_##n, POST_KERNEL,                \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &ta_api);

DT_INST_FOREACH_STATUS_OKAY(TA_INST)
