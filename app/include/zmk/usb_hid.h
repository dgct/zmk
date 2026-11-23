/*
 * Copyright (c) 2020 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include <stdint.h>

int zmk_usb_hid_send_keyboard_report(void);
int zmk_usb_hid_send_consumer_report(void);
#if IS_ENABLED(CONFIG_ZMK_POINTING)
int zmk_usb_hid_send_mouse_report(void);
#endif // IS_ENABLED(CONFIG_ZMK_POINTING)
void zmk_usb_hid_set_protocol(uint8_t protocol);

/* The IN endpoint may be free again: a bus reset or detach aborted any transfer in flight
 * (the controller driver reports no completion for an aborted one), or the host set a new
 * configuration. A token given while a transfer is in fact still pending is harmless: the
 * sender then finds the endpoint busy and keeps waiting. Called by usb.c. */
void zmk_usb_hid_endpoint_reset(void);
