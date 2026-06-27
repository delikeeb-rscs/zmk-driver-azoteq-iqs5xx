/*
 * Copyright (c) 2025 Mariano Uvalle
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT azoteq_iqs5xx

#include <stdlib.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "iqs5xx.h"

LOG_MODULE_REGISTER(iqs5xx, CONFIG_INPUT_LOG_LEVEL);

static int iqs5xx_read_regs(const struct device *dev, uint16_t reg, uint8_t *buf, size_t len) {
    const struct iqs5xx_config *config = dev->config;
    uint8_t reg_buf[2] = {reg >> 8, reg & 0xFF};

    return i2c_write_read_dt(&config->i2c, reg_buf, sizeof(reg_buf), buf, len);
}

static int16_t iqs5xx_get_be16(const uint8_t *buf) {
    return (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
}

static int iqs5xx_write_reg16(const struct device *dev, uint16_t reg, uint16_t val) {
    const struct iqs5xx_config *config = dev->config;
    uint8_t buf[4] = {reg >> 8, reg & 0xFF, val >> 8, val & 0xFF};

    return i2c_write_dt(&config->i2c, buf, sizeof(buf));
}

static int iqs5xx_write_reg8(const struct device *dev, uint16_t reg, uint8_t val) {
    const struct iqs5xx_config *config = dev->config;
    uint8_t buf[3] = {reg >> 8, reg & 0xFF, val};

    return i2c_write_dt(&config->i2c, buf, sizeof(buf));
}

static int iqs5xx_end_comm_window(const struct device *dev) {
    const struct iqs5xx_config *config = dev->config;
    uint8_t buf[3] = {IQS5XX_END_COMM_WINDOW >> 8, IQS5XX_END_COMM_WINDOW & 0xFF, 0x00};

    return i2c_write_dt(&config->i2c, buf, sizeof(buf));
}

static int32_t iqs5xx_abs32(int32_t value) { return value < 0 ? -value : value; }

static uint16_t iqs5xx_clamp_alpha(uint16_t alpha) {
    if (alpha == 0) {
        return 1;
    }

    return alpha > 256 ? 256 : alpha;
}

static void iqs5xx_reset_motion_filter(struct iqs5xx_data *data) {
    data->motion_x_q8 = 0;
    data->motion_y_q8 = 0;
    data->motion_x_remainder_q8 = 0;
    data->motion_y_remainder_q8 = 0;
}

static int32_t iqs5xx_smooth_axis(const struct iqs5xx_config *config, int16_t raw,
                                  uint16_t scale_percent, int32_t *filtered_q8,
                                  int32_t *remainder_q8) {
    uint16_t alpha = iqs5xx_clamp_alpha(config->motion_filter_alpha);
    uint16_t fast_alpha = iqs5xx_clamp_alpha(config->motion_filter_alpha_fast);

    if (iqs5xx_abs32(raw) >= config->motion_filter_threshold && fast_alpha > alpha) {
        alpha = fast_alpha;
    }

    int32_t target_q8 = (int32_t)raw * 256;

    if (alpha >= 256) {
        *filtered_q8 = target_q8;
    } else {
        *filtered_q8 += ((target_q8 - *filtered_q8) * alpha) / 256;
    }

    if (raw == 0 && iqs5xx_abs32(*filtered_q8) < 64) {
        *filtered_q8 = 0;
    }

    int64_t scaled_q8 = ((int64_t)*filtered_q8 * scale_percent) / 100;
    int64_t report_q8 = scaled_q8 + *remainder_q8;
    int32_t report = (int32_t)(report_q8 / 256);

    *remainder_q8 = report_q8 - (report * 256);

    if (raw == 0 && report == 0 && *filtered_q8 == 0) {
        *remainder_q8 = 0;
    }

    return report;
}

static uint16_t iqs5xx_pointer_scale_percent(const struct iqs5xx_config *config, int16_t rel_x,
                                             int16_t rel_y) {
    int32_t magnitude = MAX(iqs5xx_abs32(rel_x), iqs5xx_abs32(rel_y));
    uint16_t threshold = config->pointer_scale_threshold;

    if (threshold == 0 || magnitude >= threshold) {
        return config->pointer_scale_percent_fast;
    }

    int64_t scale_range =
        (int32_t)config->pointer_scale_percent_fast - (int32_t)config->pointer_scale_percent_slow;

    return config->pointer_scale_percent_slow + (scale_range * magnitude) / threshold;
}

static void iqs5xx_release_synthetic_buttons(struct iqs5xx_data *data) {
    for (int i = 0; i < 3; i++) {
        if (!(data->buttons_pressed & BIT(i))) {
            continue;
        }

        data->buttons_pressed &= ~BIT(i);
        int ret = input_report_key(data->dev, INPUT_BTN_0 + i, 0, true, K_FOREVER);
        if (ret < 0) {
            LOG_ERR("Failed to release synthetic button %d: %d", i, ret);
        }
    }
}

static void iqs5xx_button_release_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct iqs5xx_data *data = CONTAINER_OF(dwork, struct iqs5xx_data, button_release_work);

    iqs5xx_release_synthetic_buttons(data);
}

static void iqs5xx_finish_drag(struct iqs5xx_data *data) {
    if (data->drag_state == IQS5XX_DRAG_IDLE) {
        return;
    }

    data->drag_state = IQS5XX_DRAG_IDLE;
    int ret = input_report_key(data->dev, LEFT_BUTTON_CODE, 0, true, K_FOREVER);
    if (ret < 0) {
        LOG_ERR("Failed to release drag button: %d", ret);
    }
}

static void iqs5xx_drag_release_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct iqs5xx_data *data = CONTAINER_OF(dwork, struct iqs5xx_data, drag_release_work);

    if (data->drag_state == IQS5XX_DRAG_GRACE) {
        iqs5xx_finish_drag(data);
    }
}

static void iqs5xx_force_release_inputs(struct iqs5xx_data *data) {
    k_work_cancel_delayable(&data->button_release_work);
    iqs5xx_release_synthetic_buttons(data);

    k_work_cancel_delayable(&data->drag_release_work);
    iqs5xx_finish_drag(data);
}

static void iqs5xx_start_drag(struct iqs5xx_data *data) {
    k_work_cancel_delayable(&data->button_release_work);
    iqs5xx_release_synthetic_buttons(data);

    int ret = input_report_key(data->dev, LEFT_BUTTON_CODE, 1, true, K_FOREVER);
    if (ret < 0) {
        LOG_ERR("Failed to press drag button: %d", ret);
        return;
    }

    data->drag_state = IQS5XX_DRAG_ACTIVE;
    LOG_DBG("Drag active");
}

static void iqs5xx_begin_drag_grace(const struct iqs5xx_config *config, struct iqs5xx_data *data) {
    if (config->drag_release_delay_ms == 0) {
        iqs5xx_finish_drag(data);
        return;
    }

    data->drag_state = IQS5XX_DRAG_GRACE;
    k_work_reschedule(&data->drag_release_work, K_MSEC(config->drag_release_delay_ms));
    LOG_DBG("Drag release delayed by %u ms", config->drag_release_delay_ms);
}

static void iqs5xx_update_drag(const struct iqs5xx_config *config, struct iqs5xx_data *data,
                               bool hold_active, uint8_t num_fingers) {
    switch (data->drag_state) {
    case IQS5XX_DRAG_IDLE:
        if (hold_active && num_fingers > 0) {
            iqs5xx_start_drag(data);
        }
        break;
    case IQS5XX_DRAG_ACTIVE:
        if (num_fingers == 0) {
            iqs5xx_begin_drag_grace(config, data);
        }
        break;
    case IQS5XX_DRAG_GRACE:
        if (num_fingers > 0) {
            k_work_cancel_delayable(&data->drag_release_work);
            data->drag_state = IQS5XX_DRAG_ACTIVE;
            LOG_DBG("Drag resumed");
        }
        break;
    }
}

static void iqs5xx_reset_scroll(struct iqs5xx_data *data) {
    data->scroll_axis = IQS5XX_SCROLL_AXIS_NONE;
    data->scroll_x_acc = 0;
    data->scroll_y_acc = 0;
}

static int32_t iqs5xx_accelerate_scroll(const struct iqs5xx_config *config, int32_t delta) {
    int32_t magnitude = iqs5xx_abs32(delta);
    uint16_t threshold = config->scroll_accel_threshold;
    uint16_t percent = MAX(config->scroll_accel_percent, 100);

    if (magnitude <= threshold || percent == 100) {
        return delta;
    }

    int32_t accelerated = threshold + ((magnitude - threshold) * (int32_t)percent) / 100;
    return delta < 0 ? -accelerated : accelerated;
}

static void iqs5xx_process_scroll(const struct device *dev, int16_t rel_x, int16_t rel_y) {
    const struct iqs5xx_config *config = dev->config;
    struct iqs5xx_data *data = dev->data;
    int32_t delta_x = rel_x;
    int32_t delta_y = rel_y;

    if (!config->natural_scroll_x) {
        delta_x = -delta_x;
    }
    if (config->natural_scroll_y) {
        delta_y = -delta_y;
    }

    delta_x = iqs5xx_accelerate_scroll(config, delta_x);
    delta_y = iqs5xx_accelerate_scroll(config, delta_y);

    if (data->scroll_axis == IQS5XX_SCROLL_AXIS_NONE) {
        data->scroll_x_acc += delta_x;
        data->scroll_y_acc += delta_y;

        int32_t abs_x = iqs5xx_abs32(data->scroll_x_acc);
        int32_t abs_y = iqs5xx_abs32(data->scroll_y_acc);
        if (MAX(abs_x, abs_y) < config->scroll_axis_lock_threshold) {
            return;
        }

        data->scroll_axis = abs_x > abs_y ? IQS5XX_SCROLL_AXIS_X : IQS5XX_SCROLL_AXIS_Y;
        if (data->scroll_axis == IQS5XX_SCROLL_AXIS_X) {
            data->scroll_y_acc = 0;
        } else {
            data->scroll_x_acc = 0;
        }
    } else if (data->scroll_axis == IQS5XX_SCROLL_AXIS_X) {
        data->scroll_x_acc += delta_x;
    } else {
        data->scroll_y_acc += delta_y;
    }

    int32_t *accumulator =
        data->scroll_axis == IQS5XX_SCROLL_AXIS_X ? &data->scroll_x_acc : &data->scroll_y_acc;
    uint16_t code = data->scroll_axis == IQS5XX_SCROLL_AXIS_X ? INPUT_REL_HWHEEL : INPUT_REL_WHEEL;
    int32_t divisor = MAX(config->scroll_divisor, 1);
    int32_t report = *accumulator / divisor;

    if (report == 0) {
        return;
    }

    *accumulator %= divisor;
    int ret = input_report_rel(dev, code, report, true, K_FOREVER);
    if (ret < 0) {
        LOG_ERR("Failed to report scroll movement: %d", ret);
    }
}

static void iqs5xx_report_pointer(const struct device *dev, int16_t rel_x, int16_t rel_y) {
    const struct iqs5xx_config *config = dev->config;
    struct iqs5xx_data *data = dev->data;
    uint16_t scale_percent = iqs5xx_pointer_scale_percent(config, rel_x, rel_y);
    int32_t smooth_x = iqs5xx_smooth_axis(config, rel_x, scale_percent, &data->motion_x_q8,
                                          &data->motion_x_remainder_q8);
    int32_t smooth_y = iqs5xx_smooth_axis(config, rel_y, scale_percent, &data->motion_y_q8,
                                          &data->motion_y_remainder_q8);
    int ret;

    if (smooth_x != 0) {
        ret = input_report_rel(dev, INPUT_REL_X, smooth_x, smooth_y == 0, K_FOREVER);
        if (ret < 0) {
            LOG_ERR("Failed to report X movement: %d", ret);
        }
    }
    if (smooth_y != 0) {
        ret = input_report_rel(dev, INPUT_REL_Y, smooth_y, true, K_FOREVER);
        if (ret < 0) {
            LOG_ERR("Failed to report Y movement: %d", ret);
        }
    }
}

static void iqs5xx_report_tap(const struct device *dev, uint16_t button_code) {
    struct iqs5xx_data *data = dev->data;

    k_work_cancel_delayable(&data->button_release_work);
    iqs5xx_release_synthetic_buttons(data);

    int ret = input_report_key(dev, button_code, 1, true, K_FOREVER);
    if (ret < 0) {
        LOG_ERR("Failed to report tap button: %d", ret);
        return;
    }

    data->buttons_pressed = BIT(button_code - INPUT_BTN_0);
    k_work_reschedule(&data->button_release_work, K_MSEC(100));
}

static void iqs5xx_work_handler(struct k_work *work) {
    struct iqs5xx_data *data = CONTAINER_OF(work, struct iqs5xx_data, work);
    const struct device *dev = data->dev;
    const struct iqs5xx_config *config = dev->config;
    uint8_t event_buf[5];
    int ret;

    /* Gesture, system information, and finger count registers are contiguous. */
    ret = iqs5xx_read_regs(dev, IQS5XX_GESTURE_EVENTS_0, event_buf, sizeof(event_buf));
    if (ret < 0) {
        LOG_ERR("Failed to read event state: %d", ret);
        iqs5xx_force_release_inputs(data);
        goto end_comm;
    }

    uint8_t gesture_events_0 = event_buf[0];
    uint8_t gesture_events_1 = event_buf[1];
    uint8_t sys_info_0 = event_buf[2];
    uint8_t sys_info_1 = event_buf[3];
    uint8_t num_fingers = event_buf[4];

    if (sys_info_0 & IQS5XX_SHOW_RESET) {
        LOG_INF("Device reset detected");
        iqs5xx_force_release_inputs(data);
        iqs5xx_reset_motion_filter(data);
        iqs5xx_reset_scroll(data);

        ret = iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONTROL_0, IQS5XX_ACK_RESET);
        if (ret < 0) {
            LOG_ERR("Failed to acknowledge device reset: %d", ret);
        }
        goto end_comm;
    }

    bool tp_movement = (sys_info_1 & IQS5XX_TP_MOVEMENT) != 0;
    bool scroll = (gesture_events_1 & IQS5XX_SCROLL) != 0;
    bool hold_active = (gesture_events_0 & IQS5XX_PRESS_AND_HOLD) != 0;

    if (!tp_movement) {
        iqs5xx_reset_motion_filter(data);
    }
    if (!scroll) {
        iqs5xx_reset_scroll(data);
    }

    iqs5xx_update_drag(config, data, hold_active, num_fingers);

    if (data->drag_state == IQS5XX_DRAG_IDLE) {
        if (gesture_events_0 & IQS5XX_SINGLE_TAP) {
            iqs5xx_report_tap(dev, LEFT_BUTTON_CODE);
        } else if (gesture_events_1 & IQS5XX_TWO_FINGER_TAP) {
            iqs5xx_report_tap(dev, RIGHT_BUTTON_CODE);
        }
    }

    int16_t rel_x = 0;
    int16_t rel_y = 0;
    if (scroll || tp_movement) {
        uint8_t rel_buf[4];

        ret = iqs5xx_read_regs(dev, IQS5XX_REL_X, rel_buf, sizeof(rel_buf));
        if (ret < 0) {
            LOG_ERR("Failed to read relative movement: %d", ret);
            iqs5xx_force_release_inputs(data);
            goto end_comm;
        }

        rel_x = iqs5xx_get_be16(&rel_buf[0]);
        rel_y = iqs5xx_get_be16(&rel_buf[2]);
    }

    if (scroll) {
        iqs5xx_process_scroll(dev, rel_x, rel_y);
    } else if (tp_movement) {
        iqs5xx_report_pointer(dev, rel_x, rel_y);
    }

end_comm:
    ret = iqs5xx_end_comm_window(dev);
    if (ret < 0) {
        LOG_ERR("Failed to end communication window: %d", ret);
    }
}

static void iqs5xx_rdy_handler(const struct device *port, struct gpio_callback *cb,
                               gpio_port_pins_t pins) {
    struct iqs5xx_data *data = CONTAINER_OF(cb, struct iqs5xx_data, rdy_cb);

    k_work_submit(&data->work);
}

static int iqs5xx_setup_device(const struct device *dev) {
    const struct iqs5xx_config *config = dev->config;
    int ret;

    // Gesture interrupts are unnecessary when no gestures are configured.
    uint8_t event_config = IQS5XX_EVENT_MODE | IQS5XX_TP_EVENT;
    if (config->one_finger_tap || config->press_and_hold || config->two_finger_tap ||
        config->scroll) {
        event_config |= IQS5XX_GESTURE_EVENT;
    }

    ret = iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONFIG_1, event_config);
    if (ret < 0) {
        LOG_ERR("Failed to configure event mode: %d", ret);
        return ret;
    }

    ret = iqs5xx_write_reg8(dev, IQS5XX_BOTTOM_BETA, config->bottom_beta);
    if (ret < 0) {
        LOG_ERR("Failed to set bottom beta: %d", ret);
        return ret;
    }

    ret = iqs5xx_write_reg8(dev, IQS5XX_STATIONARY_THRESH, config->stationary_threshold);
    if (ret < 0) {
        LOG_ERR("Failed to set bottom stationary threshold: %d", ret);
        return ret;
    }

    // TODO: Expose these through dts bindings.
    // Set filter settings with:
    // - IIR filter enabled
    // - MAV filter enabled
    // - IIR select disabled (dynamic IIR)
    // - ALP count filter enabled
    ret = iqs5xx_write_reg8(dev, IQS5XX_FILTER_SETTINGS,
                            IQS5XX_IIR_FILTER | IQS5XX_MAV_FILTER | IQS5XX_ALP_COUNT_FILTER);
    if (ret < 0) {
        LOG_ERR("Failed to configure filter settings: %d", ret);
        return ret;
    }

    uint8_t single_finger_gestures = 0;
    single_finger_gestures |= config->one_finger_tap ? IQS5XX_SINGLE_TAP : 0;
    single_finger_gestures |= config->press_and_hold ? IQS5XX_PRESS_AND_HOLD : 0;
    // Configure single finger gestures.
    ret = iqs5xx_write_reg8(dev, IQS5XX_SINGLE_FINGER_GESTURES_CONF, single_finger_gestures);
    if (ret < 0) {
        LOG_ERR("Failed to configure single finger gestures: %d", ret);
        return ret;
    }

    if (config->press_and_hold) {
        if (config->tap_time_ms > 0) {
            ret = iqs5xx_write_reg16(dev, IQS5XX_TAP_TIME, config->tap_time_ms);
            if (ret < 0) {
                LOG_ERR("Failed to configure the tap time: %d", ret);
                return ret;
            }
        }

        ret = iqs5xx_write_reg16(dev, IQS5XX_HOLD_TIME, config->press_and_hold_time);
        if (ret < 0) {
            LOG_ERR("Failed to configure the hold time: %d", ret);
            return ret;
        }

        /*
         * Tap time, tap distance, and hold time are contiguous. Read them in
         * one transaction to verify the writes and report the real threshold.
         */
        uint8_t gesture_timing[6];
        ret = iqs5xx_read_regs(dev, IQS5XX_TAP_TIME, gesture_timing, sizeof(gesture_timing));
        if (ret < 0) {
            LOG_ERR("Failed to verify tap/hold timing: %d", ret);
            return ret;
        }

        uint16_t tap_time_ms = (uint16_t)iqs5xx_get_be16(&gesture_timing[0]);
        uint16_t hold_time_ms = (uint16_t)iqs5xx_get_be16(&gesture_timing[4]);
        if ((config->tap_time_ms > 0 && tap_time_ms != config->tap_time_ms) ||
            hold_time_ms != config->press_and_hold_time) {
            LOG_ERR("Tap/hold timing verification failed: tap=%u hold=%u", tap_time_ms,
                    hold_time_ms);
            return -EIO;
        }

        LOG_INF("Press-and-hold threshold: %u ms (%u tap + %u hold)", tap_time_ms + hold_time_ms,
                tap_time_ms, hold_time_ms);
    }

    uint8_t two_finger_gestures = 0;
    two_finger_gestures |= config->two_finger_tap ? IQS5XX_TWO_FINGER_TAP : 0;
    two_finger_gestures |= config->scroll ? IQS5XX_SCROLL : 0;
    // Configure multi finger gestures.
    ret = iqs5xx_write_reg8(dev, IQS5XX_MULTI_FINGER_GESTURES_CONF, two_finger_gestures);
    if (ret < 0) {
        LOG_ERR("Failed to configure multi finger gestures: %d", ret);
        return ret;
    }

    // Configure axes.
    uint8_t xy_config = 0;
    xy_config |= config->flip_x ? IQS5XX_FLIP_X : 0;
    xy_config |= config->flip_y ? IQS5XX_FLIP_Y : 0;
    xy_config |= config->switch_xy ? IQS5XX_SWITCH_XY_AXIS : 0;
    ret = iqs5xx_write_reg8(dev, IQS5XX_XY_CONFIG_0, xy_config);
    if (ret < 0) {
        LOG_ERR("Failed to configure axes: %d", ret);
        return ret;
    }

    // Configure system settings.
    ret = iqs5xx_write_reg8(dev, IQS5XX_SYSTEM_CONFIG_0, IQS5XX_SETUP_COMPLETE | IQS5XX_WDT);
    if (ret < 0) {
        LOG_ERR("Failed to configure system: %d", ret);
        return ret;
    }

    // End communication window.
    ret = iqs5xx_end_comm_window(dev);
    if (ret < 0) {
        LOG_ERR("Failed to end comm window during initialization: %d", ret);
        return ret;
    }

    return 0;
}

static int iqs5xx_init(const struct device *dev) {
    const struct iqs5xx_config *config = dev->config;
    struct iqs5xx_data *data = dev->data;
    int ret;

    if (!i2c_is_ready_dt(&config->i2c)) {
        LOG_ERR("I2C device not ready");
        return -ENODEV;
    }

    data->dev = dev;
    k_work_init(&data->work, iqs5xx_work_handler);
    k_work_init_delayable(&data->button_release_work, iqs5xx_button_release_work_handler);
    k_work_init_delayable(&data->drag_release_work, iqs5xx_drag_release_work_handler);

    // Configure reset GPIO if available.
    if (config->reset_gpio.port) {
        if (!gpio_is_ready_dt(&config->reset_gpio)) {
            LOG_ERR("Reset GPIO not ready");
            return -ENODEV;
        }

        ret = gpio_pin_configure_dt(&config->reset_gpio, GPIO_OUTPUT_ACTIVE);
        if (ret < 0) {
            LOG_ERR("Failed to configure reset GPIO: %d", ret);
            return ret;
        }

        // Reset the device.
        gpio_pin_set_dt(&config->reset_gpio, 1);
        k_msleep(1);
        gpio_pin_set_dt(&config->reset_gpio, 0);
        k_msleep(10);
    }

    // Configure RDY GPIO.
    if (!gpio_is_ready_dt(&config->rdy_gpio)) {
        LOG_ERR("RDY GPIO not ready");
        return -ENODEV;
    }

    ret = gpio_pin_configure_dt(&config->rdy_gpio, GPIO_INPUT);
    if (ret < 0) {
        LOG_ERR("Failed to configure RDY GPIO: %d", ret);
        return ret;
    }

    gpio_init_callback(&data->rdy_cb, iqs5xx_rdy_handler, BIT(config->rdy_gpio.pin));
    ret = gpio_add_callback(config->rdy_gpio.port, &data->rdy_cb);
    if (ret < 0) {
        LOG_ERR("Failed to add RDY callback: %d", ret);
        return ret;
    }

    ret = gpio_pin_interrupt_configure_dt(&config->rdy_gpio, GPIO_INT_EDGE_RISING);
    if (ret < 0) {
        LOG_ERR("Failed to configure RDY interrupt: %d", ret);
        return ret;
    }

    // Wait for device to be ready.
    k_msleep(100);

    // Setup device configuration.
    ret = iqs5xx_setup_device(dev);
    if (ret < 0) {
        LOG_ERR("Failed to setup device: %d", ret);
        return ret;
    }

    data->initialized = true;
    LOG_INF("IQS5xx trackpad initialized");

    return 0;
}

// Replace CONFIG_INPUT_INIT_PRIORITY with the azoteq specific value.
#define IQS5XX_INIT(n)                                                                             \
    static struct iqs5xx_data iqs5xx_data_##n;                                                     \
    static const struct iqs5xx_config iqs5xx_config_##n = {                                        \
        .i2c = I2C_DT_SPEC_INST_GET(n),                                                            \
        .rdy_gpio = GPIO_DT_SPEC_INST_GET(n, rdy_gpios),                                           \
        .reset_gpio = GPIO_DT_SPEC_INST_GET_OR(n, reset_gpios, {0}),                               \
        .one_finger_tap = DT_INST_PROP(n, one_finger_tap),                                         \
        .press_and_hold = DT_INST_PROP(n, press_and_hold),                                         \
        .two_finger_tap = DT_INST_PROP(n, two_finger_tap),                                         \
        .tap_time_ms = DT_INST_PROP_OR(n, tap_time_ms, 0),                                         \
        .scroll = DT_INST_PROP(n, scroll),                                                         \
        .natural_scroll_x = DT_INST_PROP(n, natural_scroll_x),                                     \
        .natural_scroll_y = DT_INST_PROP(n, natural_scroll_y),                                     \
        .scroll_divisor = DT_INST_PROP_OR(n, scroll_divisor, 32),                                  \
        .scroll_axis_lock_threshold = DT_INST_PROP_OR(n, scroll_axis_lock_threshold, 6),           \
        .scroll_accel_threshold = DT_INST_PROP_OR(n, scroll_accel_threshold, 18),                  \
        .scroll_accel_percent = DT_INST_PROP_OR(n, scroll_accel_percent, 140),                     \
        .press_and_hold_time = DT_INST_PROP_OR(n, press_and_hold_time, 250),                       \
        .drag_release_delay_ms = DT_INST_PROP_OR(n, drag_release_delay_ms, 0),                     \
        .switch_xy = DT_INST_PROP(n, switch_xy),                                                   \
        .flip_x = DT_INST_PROP(n, flip_x),                                                         \
        .flip_y = DT_INST_PROP(n, flip_y),                                                         \
        .bottom_beta = DT_INST_PROP_OR(n, bottom_beta, 5),                                         \
        .stationary_threshold = DT_INST_PROP_OR(n, stationary_threshold, 5),                       \
        .motion_filter_alpha = DT_INST_PROP_OR(n, motion_filter_alpha, 96),                        \
        .motion_filter_alpha_fast = DT_INST_PROP_OR(n, motion_filter_alpha_fast, 224),             \
        .motion_filter_threshold = DT_INST_PROP_OR(n, motion_filter_threshold, 10),                \
        .pointer_scale_percent_slow = DT_INST_PROP_OR(                                             \
            n, pointer_scale_percent_slow, DT_INST_PROP_OR(n, pointer_scale_percent, 100)),        \
        .pointer_scale_percent_fast = DT_INST_PROP_OR(                                             \
            n, pointer_scale_percent_fast, DT_INST_PROP_OR(n, pointer_scale_percent, 100)),        \
        .pointer_scale_threshold = DT_INST_PROP_OR(n, pointer_scale_threshold, 10),                \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(n, iqs5xx_init, NULL, &iqs5xx_data_##n, &iqs5xx_config_##n, POST_KERNEL, \
                          CONFIG_INPUT_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(IQS5XX_INIT)
