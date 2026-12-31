/*
 * Copyright (c) 2026 ld50themetaler
 *
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT zmk_input_processor_trackball_accel

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/input/input.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>
#include <drivers/input_processor.h>
#include <zmk/keymap.h>

#if IS_ENABLED(CONFIG_PAW3222)
#include "paw3222.h"
#endif

#if IS_ENABLED(CONFIG_ZMK_CUSTOM_SETTINGS)
#include <cormoran/zmk/custom_settings.h>
#include <zmk/event_manager.h>
#if IS_ENABLED(CONFIG_ZMK_STUDIO_RPC)
#include <zmk/studio/custom.h>
#endif
#endif

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)

#define TB_ACCEL_MOTION_SCALE 1000
#define TB_ACCEL_IDLE_RESET_MS 100
#define TB_ACCEL_PAIR_WINDOW_MS 30
#define TB_ACCEL_MIN_LEVEL 0
#define TB_ACCEL_MAX_LEVEL 7
#define TB_ACCEL_DEFAULT_LEVEL DT_INST_PROP_OR(0, default_level, 3)

#define TB_ACCEL_REF_POLL_MS 15
#define TB_ACCEL_REF_CPI 608
#define TB_ACCEL_KNEE_V 8
#define TB_ACCEL_SAT_V 18
#define TB_ACCEL_KNEE_V10 (TB_ACCEL_KNEE_V * 10)
#define TB_ACCEL_SAT_V10 (TB_ACCEL_SAT_V * 10)

#define TB_ACCEL_LOW_MIN 0
#define TB_ACCEL_LOW_MAX 5
#define TB_ACCEL_DEFAULT_LOW_SPEED 1

struct tb_accel_preset {
    int32_t k_coeff;
    int32_t max_factor;
};

/* Quadratic high-speed curve presets for 608 CPI / 15ms polling (v >= 9, saturating at v = 18). */
static const struct tb_accel_preset accel_presets[TB_ACCEL_MAX_LEVEL] = {
    {10, 2000},  /* Lv1 Gentle  (2.00x) */
    {18, 2750},  /* Lv2 Mild    (2.75x) */
    {25, 3500},  /* Lv3 Normal  (3.50x) [Default] */
    {35, 4500},  /* Lv4 Swift   (4.50x) */
    {50, 6000},  /* Lv5 Ultra   (6.00x) */
    {70, 8000},  /* Lv6 Hyper   (8.00x) */
    {90, 10000}, /* Lv7 Extreme (10.00x) */
};

/* Low-speed deceleration multipliers in 1/1000th for v = 1..7 (v == 8 is 1000 = 1.00x). */
static const int32_t low_speed_curves[TB_ACCEL_LOW_MAX + 1][TB_ACCEL_KNEE_V - 1] = {
    /* 0: Off (1.0x)        */ {1000, 1000, 1000, 1000, 1000, 1000, 1000},
    /* 1: Fine (0.25x)      */ { 250,  250,  350,  450,  600,  750,  900},
    /* 2: Gentle (0.45x)    */ { 450,  500,  600,  700,  800,  880,  950},
    /* 3: Ultra Fine (0.18x)*/ { 180,  200,  280,  380,  500,  650,  820},
    /* 4: Deep Fine (0.12x) */ { 120,  140,  180,  250,  350,  500,  720},
    /* 5: Precision (0.08x) */ {  80,  100,  140,  200,  280,  420,  650},
};

struct tb_accel_config {
    int32_t default_level;
    uint32_t bypass_layers;
};

struct tb_accel_data {
    int32_t accum_x;
    int32_t accum_y;
    int32_t cur_ax;
    int32_t last_ay;
    bool has_cur_ax;
    int64_t last_move_ms;
};

static atomic_t tb_accel_level = ATOMIC_INIT(CLAMP(TB_ACCEL_DEFAULT_LEVEL, TB_ACCEL_MIN_LEVEL,
                                                   TB_ACCEL_MAX_LEVEL));
static atomic_t tb_accel_low_speed = ATOMIC_INIT(TB_ACCEL_DEFAULT_LOW_SPEED);

#if IS_ENABLED(CONFIG_ZMK_CUSTOM_SETTINGS)
static const struct zmk_custom_setting_value tb_accel_level_option_values[] = {
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 0},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 1},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 2},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 3},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 4},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 5},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 6},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 7},
};

static const char *const tb_accel_level_option_labels[] = {
    "OFF (1.0x)",
    "Gentle (2.0x)",
    "Mild (2.75x)",
    "Normal (3.5x)",
    "Swift (4.5x)",
    "Ultra (6.0x)",
    "Hyper (8.0x)",
    "Extreme (10.0x)",
};

#define TB_ACCEL_LEVEL_OPTIONS_CONSTRAINT                                                          \
    {                                                                                              \
        .type = ZMK_CUSTOM_SETTING_CONSTRAINT_OPTIONS,                                             \
        .options = {                                                                               \
            .values = tb_accel_level_option_values,                                                \
            .labels = tb_accel_level_option_labels,                                                \
            .count = ARRAY_SIZE(tb_accel_level_option_values),                                     \
        },                                                                                         \
    }

#if IS_ENABLED(CONFIG_ZMK_STUDIO_RPC)
static struct zmk_rpc_custom_subsystem_meta tb_accel_custom_settings_meta = {
    ZMK_RPC_CUSTOM_SUBSYSTEM_UI_URLS(),
    .security = ZMK_STUDIO_RPC_HANDLER_UNSECURED,
};

static bool tb_accel_handle_request(const zmk_custom_CallRequest *req, pb_callback_t *res) {
    ARG_UNUSED(req);
    ARG_UNUSED(res);

    return false;
}

ZMK_RPC_CUSTOM_SUBSYSTEM(tb_accel, &tb_accel_custom_settings_meta, tb_accel_handle_request);
#endif /* IS_ENABLED(CONFIG_ZMK_STUDIO_RPC) */

ZMK_CUSTOM_SETTING_DEFINE(tb_accel_level_setting, "tb_accel", "level",
                          ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32,
                          ZMK_CUSTOM_SETTING_VALUE_INT32(CLAMP(TB_ACCEL_DEFAULT_LEVEL,
                                                               TB_ACCEL_MIN_LEVEL,
                                                               TB_ACCEL_MAX_LEVEL)),
                          ZMK_CUSTOM_SETTING_CONFIDENTIALITY_RPC_PUBLIC,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          TB_ACCEL_LEVEL_OPTIONS_CONSTRAINT);

static const struct zmk_custom_setting_value tb_accel_low_speed_option_values[] = {
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 0},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 1},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 2},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 3},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 4},
    {.type = ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32, .int32_value = 5},
};

static const char *const tb_accel_low_speed_option_labels[] = {
    "Off (1.0x)",
    "Fine (0.25x)",
    "Gentle (0.45x)",
    "Ultra Fine (0.18x)",
    "Deep Fine (0.12x)",
    "Precision (0.08x)",
};

#define TB_ACCEL_LOW_SPEED_OPTIONS_CONSTRAINT                                                      \
    {                                                                                              \
        .type = ZMK_CUSTOM_SETTING_CONSTRAINT_OPTIONS,                                             \
        .options = {                                                                               \
            .values = tb_accel_low_speed_option_values,                                            \
            .labels = tb_accel_low_speed_option_labels,                                            \
            .count = ARRAY_SIZE(tb_accel_low_speed_option_values),                                 \
        },                                                                                         \
    }

ZMK_CUSTOM_SETTING_DEFINE(tb_accel_low_speed_setting, "tb_accel", "low_speed",
                          ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32,
                          ZMK_CUSTOM_SETTING_VALUE_INT32(TB_ACCEL_DEFAULT_LOW_SPEED),
                          ZMK_CUSTOM_SETTING_CONFIDENTIALITY_RPC_PUBLIC,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          TB_ACCEL_LOW_SPEED_OPTIONS_CONSTRAINT);

static void tb_accel_sync_level(void) {
    int32_t val = TB_ACCEL_DEFAULT_LEVEL;
    int ret = zmk_custom_setting_get_int32(&tb_accel_level_setting, &val);
    if (ret == 0) {
        val = CLAMP(val, TB_ACCEL_MIN_LEVEL, TB_ACCEL_MAX_LEVEL);
        atomic_set(&tb_accel_level, val);
        LOG_INF("Trackball accel level updated to %d", val);
    }
}

static void tb_accel_sync_low_speed(void) {
    int32_t val = TB_ACCEL_DEFAULT_LOW_SPEED;
    int ret = zmk_custom_setting_get_int32(&tb_accel_low_speed_setting, &val);
    if (ret == 0) {
        val = CLAMP(val, TB_ACCEL_LOW_MIN, TB_ACCEL_LOW_MAX);
        atomic_set(&tb_accel_low_speed, val);
        LOG_INF("Trackball low-speed mode updated to %d", val);
    }
}

static int tb_accel_settings_listener(const zmk_event_t *eh) {
    if (as_zmk_custom_settings_initialized(eh) != NULL) {
        tb_accel_sync_level();
        tb_accel_sync_low_speed();
        return ZMK_EV_EVENT_BUBBLE;
    }

    const struct zmk_custom_setting_changed *ev = as_zmk_custom_setting_changed(eh);
    if (ev != NULL) {
        if (ev->setting == &tb_accel_level_setting) {
            tb_accel_sync_level();
        } else if (ev->setting == &tb_accel_low_speed_setting) {
            tb_accel_sync_low_speed();
        }
    }

    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(tb_accel_settings, tb_accel_settings_listener);
ZMK_SUBSCRIPTION(tb_accel_settings, zmk_custom_settings_initialized);
ZMK_SUBSCRIPTION(tb_accel_settings, zmk_custom_setting_changed);
#endif /* IS_ENABLED(CONFIG_ZMK_CUSTOM_SETTINGS) */

static int32_t tb_accel_get_poll_ms(void) {
#if IS_ENABLED(CONFIG_PAW3222)
    return CLAMP((int32_t)paw32xx_get_active_poll_interval_ms(), 4, 30);
#else
    return TB_ACCEL_REF_POLL_MS;
#endif
}

static int32_t tb_accel_get_cpi(void) {
#if IS_ENABLED(CONFIG_PAW3222)
    return CLAMP((int32_t)paw32xx_get_active_cpi(), 608, 4826);
#else
    return TB_ACCEL_REF_CPI;
#endif
}

static int32_t tb_accel_calc_factor(int32_t v10, int32_t level, int32_t low_mode) {
    if (v10 <= 0) {
        return TB_ACCEL_MOTION_SCALE;
    }
    if (v10 < TB_ACCEL_KNEE_V10) {
        if (v10 <= 10) {
            return low_speed_curves[low_mode][0];
        }
        int32_t idx = v10 / 10;
        int32_t rem = v10 % 10;
        int32_t c0 = low_speed_curves[low_mode][idx - 1];
        int32_t c1 = (idx < TB_ACCEL_KNEE_V - 1) ? low_speed_curves[low_mode][idx]
                                                 : TB_ACCEL_MOTION_SCALE;
        return c0 + ((c1 - c0) * rem) / 10;
    }
    if (level <= TB_ACCEL_MIN_LEVEL || v10 == TB_ACCEL_KNEE_V10) {
        return TB_ACCEL_MOTION_SCALE;
    }

    const struct tb_accel_preset *preset = &accel_presets[level - 1];
    if (v10 >= TB_ACCEL_SAT_V10) {
        return preset->max_factor;
    }

    int32_t diff10 = v10 - TB_ACCEL_KNEE_V10;
    int32_t factor = TB_ACCEL_MOTION_SCALE + (preset->k_coeff * diff10 * diff10) / 100;
    return MIN(factor, preset->max_factor);
}

static void tb_accel_reset_state(struct tb_accel_data *data) {
    data->accum_x = 0;
    data->accum_y = 0;
    data->cur_ax = 0;
    data->last_ay = 0;
    data->has_cur_ax = false;
}

static bool tb_accel_is_bypass_layer_active(uint32_t mask) {
    if (mask == 0) {
        return false;
    }

    uint32_t remaining = mask;
    int layer_idx = 0;

    while (remaining != 0 && layer_idx < ZMK_KEYMAP_LAYERS_LEN) {
        if (remaining & 1U) {
            zmk_keymap_layer_id_t layer_id = zmk_keymap_layer_index_to_id(layer_idx);
            if (layer_id != ZMK_KEYMAP_LAYER_ID_INVAL && zmk_keymap_layer_active(layer_id)) {
                return true;
            }
        }
        remaining >>= 1;
        layer_idx++;
    }

    return false;
}

static int tb_accel_handle_event(const struct device *dev, struct input_event *event,
                                 uint32_t param1, uint32_t param2,
                                 struct zmk_input_processor_state *state) {
    ARG_UNUSED(param1);
    ARG_UNUSED(param2);
    ARG_UNUSED(state);

    if (event->type != INPUT_EV_REL ||
        (event->code != INPUT_REL_X && event->code != INPUT_REL_Y)) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    const struct tb_accel_config *cfg = dev->config;
    struct tb_accel_data *data = dev->data;
    if (tb_accel_is_bypass_layer_active(cfg->bypass_layers)) {
        tb_accel_reset_state(data);
        return ZMK_INPUT_PROC_CONTINUE;
    }

    int32_t level = CLAMP((int32_t)atomic_get(&tb_accel_level), TB_ACCEL_MIN_LEVEL,
                          TB_ACCEL_MAX_LEVEL);
    int32_t low_mode = CLAMP((int32_t)atomic_get(&tb_accel_low_speed), TB_ACCEL_LOW_MIN,
                             TB_ACCEL_LOW_MAX);
    if (level == TB_ACCEL_MIN_LEVEL && low_mode == TB_ACCEL_LOW_MIN) {
        tb_accel_reset_state(data);
        return ZMK_INPUT_PROC_CONTINUE;
    }

    int64_t now = k_uptime_get();
    int64_t dt = now - data->last_move_ms;
    if (dt > TB_ACCEL_IDLE_RESET_MS) {
        tb_accel_reset_state(data);
    }

    int32_t val = event->value;
    int32_t poll_ms = tb_accel_get_poll_ms();
    int32_t cpi = tb_accel_get_cpi();
    int64_t denom = (int64_t)poll_ms * (int64_t)cpi;
    if (event->code == INPUT_REL_X) {
        int32_t ax = (val < 0) ? -val : val;
        data->cur_ax = ax;
        data->has_cur_ax = true;

        if (val == 0) {
            return ZMK_INPUT_PROC_CONTINUE;
        }

        int32_t ay = (dt <= TB_ACCEL_PAIR_WINDOW_MS) ? data->last_ay : 0;
        int32_t v = MAX(ax, ay);
        int32_t v10 = (int32_t)(((int64_t)v * TB_ACCEL_REF_POLL_MS * TB_ACCEL_REF_CPI * 10 +
                                 denom / 2) /
                                denom);

        if ((val > 0 && data->accum_x < 0) || (val < 0 && data->accum_x > 0)) {
            data->accum_x = 0;
        }

        data->accum_x += val * tb_accel_calc_factor(v10, level, low_mode);
        int32_t out = data->accum_x / TB_ACCEL_MOTION_SCALE;
        data->accum_x -= out * TB_ACCEL_MOTION_SCALE;
        event->value = (int16_t)CLAMP(out, -32767, 32767);
        data->last_move_ms = now;
    } else {
        int32_t ay = (val < 0) ? -val : val;
        int32_t ax = data->has_cur_ax ? data->cur_ax : 0;
        data->has_cur_ax = false;
        data->last_ay = ay;

        if (val == 0) {
            /* Keep sync=true intact so any preceding X event is flushed. */
            return ZMK_INPUT_PROC_CONTINUE;
        }

        int32_t v = MAX(ax, ay);
        int32_t v10 = (int32_t)(((int64_t)v * TB_ACCEL_REF_POLL_MS * TB_ACCEL_REF_CPI * 10 +
                                 denom / 2) /
                                denom);

        if ((val > 0 && data->accum_y < 0) || (val < 0 && data->accum_y > 0)) {
            data->accum_y = 0;
        }

        data->accum_y += val * tb_accel_calc_factor(v10, level, low_mode);
        int32_t out = data->accum_y / TB_ACCEL_MOTION_SCALE;
        data->accum_y -= out * TB_ACCEL_MOTION_SCALE;
        event->value = (int16_t)CLAMP(out, -32767, 32767);
        data->last_move_ms = now;
    }

    return ZMK_INPUT_PROC_CONTINUE;
}

static int tb_accel_init(const struct device *dev) {
    const struct tb_accel_config *cfg = dev->config;
    struct tb_accel_data *data = dev->data;

    tb_accel_reset_state(data);
    data->last_move_ms = 0;

#if !IS_ENABLED(CONFIG_ZMK_CUSTOM_SETTINGS)
    atomic_set(&tb_accel_level, CLAMP(cfg->default_level, TB_ACCEL_MIN_LEVEL, TB_ACCEL_MAX_LEVEL));
#else
    ARG_UNUSED(cfg);
#endif

    return 0;
}

static const struct zmk_input_processor_driver_api tb_accel_driver_api = {
    .handle_event = tb_accel_handle_event,
};

#define TB_ACCEL_INST(n)                                                                           \
    static const struct tb_accel_config tb_accel_config_##n = {                                    \
        .default_level = DT_INST_PROP_OR(n, default_level, 3),                                     \
        .bypass_layers = DT_INST_PROP_OR(n, bypass_layers, 0),                                     \
    };                                                                                             \
    static struct tb_accel_data tb_accel_data_##n;                                                 \
    DEVICE_DT_INST_DEFINE(n, tb_accel_init, NULL, &tb_accel_data_##n, &tb_accel_config_##n,        \
                          POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &tb_accel_driver_api);

DT_INST_FOREACH_STATUS_OKAY(TB_ACCEL_INST)

#endif /* DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT) */
