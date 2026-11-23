/*
 * Copyright (c) 2020 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#include <zephyr/device.h>
#include <zephyr/init.h>

#include <zephyr/usb/usb_device.h>
#include <zephyr/usb/class/usb_hid.h>

#if defined(CONFIG_SOC_FAMILY_NORDIC_NRF) && defined(CONFIG_USB_NRFX)
#include <hal/nrf_power.h>
#endif

#include <zmk/hid.h>
#include <zmk/keymap.h>
#include <zmk/event_manager.h>
#include <zmk/events/usb_conn_state_changed.h>

#include <zmk/usb_hid.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

static enum usb_dc_status_code usb_status = USB_DC_UNKNOWN;
static bool is_configured;

static void raise_usb_status_changed_event(struct k_work *_work) {
    raise_zmk_usb_conn_state_changed(
        (struct zmk_usb_conn_state_changed){.conn_state = zmk_usb_get_conn_state()});
}

K_WORK_DEFINE(usb_status_notifier_work, raise_usb_status_changed_event);

enum usb_dc_status_code zmk_usb_get_status(void) { return usb_status; }

bool zmk_usb_vbus_present(void) {
#if defined(CONFIG_SOC_FAMILY_NORDIC_NRF) && defined(CONFIG_USB_NRFX)
    /* Hardware VBUS detect, independent of USB enumeration state.
     * Stays true through KVM switches that drop host enumeration but
     * keep VBUS asserted on the device-side cable. Used by activity.c
     * to keep the keyboard awake whenever VBUS is hot, preventing
     * sys_poweroff() while a host might re-enumerate. */
    return nrf_power_usbregstatus_vbusdet_get(NRF_POWER);
#else
    return false;
#endif
}

enum zmk_usb_conn_state zmk_usb_get_conn_state(void) {
    LOG_DBG("state: %d", usb_status);
    switch (usb_status) {
    case USB_DC_SUSPEND:
    case USB_DC_CONFIGURED:
    case USB_DC_RESUME:
    case USB_DC_CLEAR_HALT:
    case USB_DC_SOF:
        return ZMK_USB_CONN_HID;

    case USB_DC_DISCONNECTED:
    case USB_DC_UNKNOWN:
        return ZMK_USB_CONN_NONE;

    default:
        return ZMK_USB_CONN_POWERED;
    }
}

bool zmk_usb_is_hid_ready(void) {
    return zmk_usb_get_conn_state() == ZMK_USB_CONN_HID && is_configured;
}

void usb_status_cb(enum usb_dc_status_code status, const uint8_t *params) {
    // Start-of-frame events are too frequent and noisy to notify, and they're
    // not used within ZMK
    if (status == USB_DC_SOF) {
        return;
    }

    /* SET_INTERFACE and SET/CLEAR_FEATURE(ENDPOINT_HALT) are requests to a device that stays
     * configured, and the HID class keeps working through them. Taken as the device state, one
     * would mark HID not ready and move every report off USB until the next SET_CONFIGURATION. */
    if (status == USB_DC_INTERFACE || status == USB_DC_SET_HALT || status == USB_DC_CLEAR_HALT) {
        return;
    }

#if IS_ENABLED(CONFIG_ZMK_USB_BOOT)
    if (status == USB_DC_RESET) {
        zmk_usb_hid_set_protocol(HID_PROTOCOL_REPORT);
    }
#endif
#if IS_ENABLED(CONFIG_ZMK_USB)
    if (status == USB_DC_RESET || status == USB_DC_DISCONNECTED || status == USB_DC_CONFIGURED) {
        zmk_usb_hid_endpoint_reset();
    }
#endif
    usb_status = status;
    if (zmk_usb_get_conn_state() == ZMK_USB_CONN_HID) {
        if (status == USB_DC_CONFIGURED) {
            /* SET_CONFIGURATION(0) unconfigures the device yet is reported as CONFIGURED,
             * with the configuration value, 0, in params. */
            is_configured = params == NULL || *params != 0;
        }
    } else {
        is_configured = false;
    }
    k_work_submit(&usb_status_notifier_work);
};

static int zmk_usb_init(void) {
    int usb_enable_ret;

    usb_enable_ret = usb_enable(usb_status_cb);

    if (usb_enable_ret != 0) {
        LOG_ERR("Unable to enable USB");
        return -EINVAL;
    }

    return 0;
}

SYS_INIT(zmk_usb_init, APPLICATION, CONFIG_ZMK_USB_INIT_PRIORITY);
