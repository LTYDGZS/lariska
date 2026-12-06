/*
 * Threshold-based acceleration input processor for ZMK  (v2: smoothstep)
 *
 * 曲线：
 *   v <= t1         -> 1.0x        严格 1:1
 *   t1 < v < t2     -> smoothstep  从 1.0x 平滑升到 max
 *   v >= t2         -> max = k1*k2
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
    int32_t t1;
    int32_t t2;
    int32_t k1_q8;
    int32_t max_q8;
    int32_t accel_gmin_q8;
    int32_t accel_gmax_q8;
    int32_t accel_vmin;
    int32_t accel_vmax;
    uint8_t shift;
};

struct ta_data {
    uint32_t last_cyc;
    int32_t speed;
    int32_t accum;
    int32_t rem_x;
    int32_t rem_y;
    bool started;
};

static int32_t ta_gain_for_speed(const struct ta_config *cfg, int32_t v) {
    int32_t g;

    if (v <= cfg->t1) {
        g = TA_ONE_Q8;
    } else if (v >= cfg->t2 || cfg->t2 <= cfg->t1) {
        g = cfg->max_q8;
    } else {
        int32_t t = ((v - cfg->t1) * TA_ONE_Q8) / (cfg->t2 - cfg->t1);
        if (t < 0) {
            t = 0;
        } else if (t > TA_ONE_Q8) {
            t = TA_ONE_Q8;
        }
        int32_t t_sq = (t * t) / TA_ONE_Q8;
        int32_t s = (t_sq * (3 * TA_ONE_Q8 - 2 * t)) / TA_ONE_Q8;
        g = TA_ONE_Q8 + (((cfg->max_q8 - TA_ONE_Q8) * s) / TA_ONE_Q8);
    }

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

        if (d->accum == 0) {
            d->speed -= d->speed >> 3;
            if (d->speed < 0) {
                d->speed = 0;
            }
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
        .max_q8 = ((DT_INST_PROP(n, k1) * DT_INST_PROP(n, k2)) * TA_ONE_Q8) / 10000,               \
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
