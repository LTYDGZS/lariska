/*
 * 可运行时重映射的鼠标按键行为
 *
 * 用法：在 keymap 里用 &ta_btn <0..4> 绑定 5 个物理按键。
 * 实际发送哪个鼠标键，由 ta_btn_map[] 决定（可通过串口 set btnN 修改）。
 *   0 = 不发送
 *   1 = 左键  2 = 右键  3 = 中键  4 = 侧键4  5 = 侧键5
 */

#define DT_DRV_COMPAT zmk_behavior_ta_btn

#include <zephyr/device.h>
#include <zephyr/input/input.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <drivers/behavior.h>
#include <zephyr/logging/log.h>

#include <zmk/behavior.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

/* 定义在 threshold_accel.c，由串口命令修改 */
extern uint8_t ta_btn_map[5];

#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)

static void ta_btn_emit(struct zmk_behavior_binding *binding, bool pressed) {
    uint32_t idx = binding->param1;

    if (idx >= 5) {
        return;
    }

    uint8_t code = ta_btn_map[idx];
    if (code == 0 || code > 5) {
        return;
    }

    const struct device *dev = zmk_behavior_get_binding(binding->behavior_dev);
    if (!dev) {
        return;
    }

    input_report_key(dev, INPUT_BTN_0 + (code - 1), pressed ? 1 : 0, true, K_FOREVER);
}

static int on_ta_btn_pressed(struct zmk_behavior_binding *binding,
                             struct zmk_behavior_binding_event event) {
    ta_btn_emit(binding, true);
    return 0;
}

static int on_ta_btn_released(struct zmk_behavior_binding *binding,
                              struct zmk_behavior_binding_event event) {
    ta_btn_emit(binding, false);
    return 0;
}

static const struct behavior_driver_api ta_btn_driver_api = {
    .binding_pressed = on_ta_btn_pressed,
    .binding_released = on_ta_btn_released,
};

#define TA_BTN_INST(n)                                                                             \
    BEHAVIOR_DT_INST_DEFINE(n, NULL, NULL, NULL, NULL, POST_KERNEL,                                \
                            CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &ta_btn_driver_api);

DT_INST_FOREACH_STATUS_OKAY(TA_BTN_INST)

#endif /* DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT) */
