/*
 * Copyright (c) 2026 ld50themetaler
 *
 * SPDX-License-Identifier: MIT
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#if IS_ENABLED(CONFIG_ZMK_STUDIO_LOCKING) &&                                                       \
    IS_ENABLED(CONFIG_ZMK_STUDIO_LOCK_BLE_DIRECT_ADVERTISING_ON_UNLOCK) &&                         \
    IS_ENABLED(CONFIG_ZMK_STATUS_ADVERTISEMENT) &&                                                 \
    IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)

#include <zmk/ble.h>
#include <zmk/event_manager.h>
#include <zmk/events/ble_active_profile_changed.h>
#include <zmk/events/layer_state_changed.h>
#include <zmk/events/modifiers_state_changed.h>
#include <zmk/events/position_state_changed.h>
#include <zmk/status_advertisement.h>
#include <zmk/studio/core.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

static void studio_ble_bridge_work_handler(struct k_work *work) {
    ARG_UNUSED(work);

    if (zmk_studio_core_get_lock_state() != ZMK_STUDIO_CORE_LOCK_STATE_UNLOCKED) {
        return;
    }

    zmk_status_advertisement_stop();
    zmk_ble_set_directed_advertising(false);
    int err = zmk_ble_set_directed_advertising(true);
    if (err < 0) {
        LOG_WRN("Studio BLE bridge: failed to restart connectable ADV (%d)", err);
    } else {
        LOG_INF("Studio BLE bridge: yielded Prospector ADV for Web Bluetooth");
    }
}

static K_WORK_DELAYABLE_DEFINE(studio_ble_bridge_work, studio_ble_bridge_work_handler);

static int studio_ble_bridge_listener(const zmk_event_t *eh) {
    const struct zmk_studio_core_lock_state_changed *lock_ev =
        as_zmk_studio_core_lock_state_changed(eh);
    if (lock_ev != NULL) {
        if (lock_ev->state == ZMK_STUDIO_CORE_LOCK_STATE_UNLOCKED) {
            k_work_reschedule(&studio_ble_bridge_work, K_MSEC(30));
        } else {
            k_work_cancel_delayable(&studio_ble_bridge_work);
            zmk_status_advertisement_start();
            LOG_INF("Studio BLE bridge: resumed Prospector ADV on lock");
        }
        return ZMK_EV_EVENT_BUBBLE;
    }

    if (zmk_studio_core_get_lock_state() == ZMK_STUDIO_CORE_LOCK_STATE_UNLOCKED) {
        k_work_reschedule(&studio_ble_bridge_work, K_MSEC(30));
    }

    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(studio_ble_prospector_bridge, studio_ble_bridge_listener);
ZMK_SUBSCRIPTION(studio_ble_prospector_bridge, zmk_studio_core_lock_state_changed);
ZMK_SUBSCRIPTION(studio_ble_prospector_bridge, zmk_layer_state_changed);
ZMK_SUBSCRIPTION(studio_ble_prospector_bridge, zmk_position_state_changed);
ZMK_SUBSCRIPTION(studio_ble_prospector_bridge, zmk_modifiers_state_changed);
ZMK_SUBSCRIPTION(studio_ble_prospector_bridge, zmk_ble_active_profile_changed);

#endif
