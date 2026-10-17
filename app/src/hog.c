/*
 * Copyright (c) 2020 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#include <zephyr/settings/settings.h>
#include <zephyr/init.h>
#include <zephyr/sys/atomic.h>

#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(zmk_hog, CONFIG_ZMK_HOG_LOG_LEVEL);

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gatt.h>

#include <zmk/ble.h>
#include <zmk/endpoints.h>
#include <zmk/endpoints_types.h>
#include <zmk/hog.h>
#include <zmk/hid.h>
#if IS_ENABLED(CONFIG_ZMK_POINTING_SMOOTH_SCROLLING)
#include <zmk/pointing/resolution_multipliers.h>
#endif // IS_ENABLED(CONFIG_ZMK_POINTING_SMOOTH_SCROLLING)
#if IS_ENABLED(CONFIG_ZMK_HID_INDICATORS)
#include <zmk/hid_indicators.h>
#endif // IS_ENABLED(CONFIG_ZMK_HID_INDICATORS)

enum {
    HIDS_REMOTE_WAKE = BIT(0),
    HIDS_NORMALLY_CONNECTABLE = BIT(1),
};

struct hids_info {
    uint16_t version; /* version number of base USB HID Specification */
    uint8_t code;     /* country HID Device hardware is localized for. */
    uint8_t flags;
} __packed;

struct hids_report {
    uint8_t id;   /* report id */
    uint8_t type; /* report type */
} __packed;

static struct hids_info info = {
    .version = 0x0000,
    .code = 0x00,
    .flags = HIDS_NORMALLY_CONNECTABLE | HIDS_REMOTE_WAKE,
};

enum {
    HIDS_INPUT = 0x01,
    HIDS_OUTPUT = 0x02,
    HIDS_FEATURE = 0x03,
};

static struct hids_report input = {
    .id = ZMK_HID_REPORT_ID_KEYBOARD,
    .type = HIDS_INPUT,
};

#if IS_ENABLED(CONFIG_ZMK_HID_INDICATORS)

static struct hids_report led_indicators = {
    .id = ZMK_HID_REPORT_ID_LEDS,
    .type = HIDS_OUTPUT,
};

#endif // IS_ENABLED(CONFIG_ZMK_HID_INDICATORS)

static struct hids_report consumer_input = {
    .id = ZMK_HID_REPORT_ID_CONSUMER,
    .type = HIDS_INPUT,
};

#if IS_ENABLED(CONFIG_ZMK_POINTING)

static struct hids_report mouse_input = {
    .id = ZMK_HID_REPORT_ID_MOUSE,
    .type = HIDS_INPUT,
};

#if IS_ENABLED(CONFIG_ZMK_POINTING_SMOOTH_SCROLLING)

static struct hids_report mouse_feature = {
    .id = ZMK_HID_REPORT_ID_MOUSE,
    .type = HIDS_FEATURE,
};

#endif // IS_ENABLED(CONFIG_ZMK_POINTING_SMOOTH_SCROLLING)

#endif // IS_ENABLED(CONFIG_ZMK_POINTING)

static bool host_requests_notification = false;
static uint8_t ctrl_point;
// static uint8_t proto_mode;

static ssize_t read_hids_info(struct bt_conn *conn, const struct bt_gatt_attr *attr, void *buf,
                              uint16_t len, uint16_t offset) {
    return bt_gatt_attr_read(conn, attr, buf, len, offset, attr->user_data,
                             sizeof(struct hids_info));
}

static ssize_t read_hids_report_ref(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                    void *buf, uint16_t len, uint16_t offset) {
    return bt_gatt_attr_read(conn, attr, buf, len, offset, attr->user_data,
                             sizeof(struct hids_report));
}

static ssize_t read_hids_report_map(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                    void *buf, uint16_t len, uint16_t offset) {
    return bt_gatt_attr_read(conn, attr, buf, len, offset, zmk_hid_report_desc,
                             sizeof(zmk_hid_report_desc));
}

static ssize_t read_hids_input_report(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                      void *buf, uint16_t len, uint16_t offset) {
    struct zmk_hid_keyboard_report_body *report_body = &zmk_hid_get_keyboard_report()->body;
    return bt_gatt_attr_read(conn, attr, buf, len, offset, report_body,
                             sizeof(struct zmk_hid_keyboard_report_body));
}

#if IS_ENABLED(CONFIG_ZMK_HID_INDICATORS)
static ssize_t write_hids_leds_report(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                      const void *buf, uint16_t len, uint16_t offset,
                                      uint8_t flags) {
    if (offset != 0) {
        return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
    }
    if (len != sizeof(struct zmk_hid_led_report_body)) {
        return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
    }

    struct zmk_hid_led_report_body *report = (struct zmk_hid_led_report_body *)buf;
    int profile = zmk_ble_profile_index(bt_conn_get_dst(conn));
    if (profile < 0) {
        return BT_GATT_ERR(BT_ATT_ERR_UNLIKELY);
    }

    struct zmk_endpoint_instance endpoint = {.transport = ZMK_TRANSPORT_BLE,
                                             .ble = {
                                                 .profile_index = profile,
                                             }};
    zmk_hid_indicators_process_report(report, endpoint);

    return len;
}

#endif // IS_ENABLED(CONFIG_ZMK_HID_INDICATORS)

static ssize_t read_hids_consumer_input_report(struct bt_conn *conn,
                                               const struct bt_gatt_attr *attr, void *buf,
                                               uint16_t len, uint16_t offset) {
    struct zmk_hid_consumer_report_body *report_body = &zmk_hid_get_consumer_report()->body;
    return bt_gatt_attr_read(conn, attr, buf, len, offset, report_body,
                             sizeof(struct zmk_hid_consumer_report_body));
}

#if IS_ENABLED(CONFIG_ZMK_POINTING)

static ssize_t read_hids_mouse_input_report(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                            void *buf, uint16_t len, uint16_t offset) {
    struct zmk_hid_mouse_report_body *report_body = &zmk_hid_get_mouse_report()->body;
    return bt_gatt_attr_read(conn, attr, buf, len, offset, report_body,
                             sizeof(struct zmk_hid_mouse_report_body));
}

#if IS_ENABLED(CONFIG_ZMK_POINTING_SMOOTH_SCROLLING)

static ssize_t read_hids_mouse_feature_report(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                              void *buf, uint16_t len, uint16_t offset) {

    int profile = zmk_ble_profile_index(bt_conn_get_dst(conn));
    if (profile < 0) {
        LOG_DBG("   BT_ATT_ERR_UNLIKELY");
        return BT_GATT_ERR(BT_ATT_ERR_UNLIKELY);
    }

    struct zmk_endpoint_instance endpoint = {
        .transport = ZMK_TRANSPORT_BLE,
        .ble = {.profile_index = profile},
    };

    struct zmk_pointing_resolution_multipliers mult =
        zmk_pointing_resolution_multipliers_get_profile(endpoint);

    struct zmk_hid_mouse_resolution_feature_report_body report = {
        .wheel_res = mult.wheel,
        .hwheel_res = mult.hor_wheel,
    };

    return bt_gatt_attr_read(conn, attr, buf, len, offset, &report,
                             sizeof(struct zmk_hid_mouse_resolution_feature_report_body));
}

static ssize_t write_hids_mouse_feature_report(struct bt_conn *conn,
                                               const struct bt_gatt_attr *attr, const void *buf,
                                               uint16_t len, uint16_t offset, uint8_t flags) {
    if (offset != 0) {
        return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
    }
    if (len != sizeof(struct zmk_hid_mouse_resolution_feature_report_body)) {
        return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
    }

    struct zmk_hid_mouse_resolution_feature_report_body *report =
        (struct zmk_hid_mouse_resolution_feature_report_body *)buf;
    int profile = zmk_ble_profile_index(bt_conn_get_dst(conn));
    if (profile < 0) {
        return BT_GATT_ERR(BT_ATT_ERR_UNLIKELY);
    }

    struct zmk_endpoint_instance endpoint = {.transport = ZMK_TRANSPORT_BLE,
                                             .ble = {
                                                 .profile_index = profile,
                                             }};
    zmk_pointing_resolution_multipliers_process_report(report, endpoint);

    return len;
}

#endif // IS_ENABLED(CONFIG_ZMK_POINTING_SMOOTH_SCROLLING)

#endif // IS_ENABLED(CONFIG_ZMK_POINTING)

// static ssize_t write_proto_mode(struct bt_conn *conn,
//                                 const struct bt_gatt_attr *attr,
//                                 const void *buf, uint16_t len, uint16_t offset,
//                                 uint8_t flags)
// {
//     printk("PROTO CHANGED\n");
//     return 0;
// }

/* Forward declarations for event-driven HOG drain triggers */
extern struct k_work_delayable hog_keyboard_work;
extern struct k_work_delayable hog_consumer_work;
#if IS_ENABLED(CONFIG_ZMK_POINTING)
extern struct k_work_delayable hog_mouse_work;
#endif

static void input_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value) {
    host_requests_notification = (value == BT_GATT_CCC_NOTIFY) ? 1 : 0;

    /* Event-driven: host just subscribed to notifications.
     * Re-trigger all HOG workers so queued reports drain immediately
     * instead of waiting for the -EINVAL retry timer. */
    if (host_requests_notification) {
        k_work_schedule(&hog_keyboard_work, K_NO_WAIT);
        k_work_schedule(&hog_consumer_work, K_NO_WAIT);
#if IS_ENABLED(CONFIG_ZMK_POINTING)
        k_work_schedule(&hog_mouse_work, K_NO_WAIT);
#endif
    }
}

static ssize_t write_ctrl_point(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                const void *buf, uint16_t len, uint16_t offset, uint8_t flags) {
    uint8_t *value = attr->user_data;

    if (offset + len > sizeof(ctrl_point)) {
        return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
    }

    memcpy(value + offset, buf, len);

    return len;
}

/* HID Service Declaration */
BT_GATT_SERVICE_DEFINE(
    hog_svc, BT_GATT_PRIMARY_SERVICE(BT_UUID_HIDS),
    //    BT_GATT_CHARACTERISTIC(BT_UUID_HIDS_PROTOCOL_MODE, BT_GATT_CHRC_WRITE_WITHOUT_RESP,
    //                           BT_GATT_PERM_WRITE, NULL, write_proto_mode, &proto_mode),
    BT_GATT_CHARACTERISTIC(BT_UUID_HIDS_INFO, BT_GATT_CHRC_READ, BT_GATT_PERM_READ, read_hids_info,
                           NULL, &info),
    BT_GATT_CHARACTERISTIC(BT_UUID_HIDS_REPORT_MAP, BT_GATT_CHRC_READ, BT_GATT_PERM_READ_ENCRYPT,
                           read_hids_report_map, NULL, NULL),

    BT_GATT_CHARACTERISTIC(BT_UUID_HIDS_REPORT, BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
                           BT_GATT_PERM_READ_ENCRYPT, read_hids_input_report, NULL, NULL),
    BT_GATT_CCC(input_ccc_changed, BT_GATT_PERM_READ_ENCRYPT | BT_GATT_PERM_WRITE_ENCRYPT),
    BT_GATT_DESCRIPTOR(BT_UUID_HIDS_REPORT_REF, BT_GATT_PERM_READ_ENCRYPT, read_hids_report_ref,
                       NULL, &input),

    BT_GATT_CHARACTERISTIC(BT_UUID_HIDS_REPORT, BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
                           BT_GATT_PERM_READ_ENCRYPT, read_hids_consumer_input_report, NULL, NULL),
    BT_GATT_CCC(input_ccc_changed, BT_GATT_PERM_READ_ENCRYPT | BT_GATT_PERM_WRITE_ENCRYPT),
    BT_GATT_DESCRIPTOR(BT_UUID_HIDS_REPORT_REF, BT_GATT_PERM_READ_ENCRYPT, read_hids_report_ref,
                       NULL, &consumer_input),

#if IS_ENABLED(CONFIG_ZMK_POINTING)
    BT_GATT_CHARACTERISTIC(BT_UUID_HIDS_REPORT, BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
                           BT_GATT_PERM_READ_ENCRYPT, read_hids_mouse_input_report, NULL, NULL),
    BT_GATT_CCC(input_ccc_changed, BT_GATT_PERM_READ_ENCRYPT | BT_GATT_PERM_WRITE_ENCRYPT),
    BT_GATT_DESCRIPTOR(BT_UUID_HIDS_REPORT_REF, BT_GATT_PERM_READ_ENCRYPT, read_hids_report_ref,
                       NULL, &mouse_input),

#if IS_ENABLED(CONFIG_ZMK_POINTING_SMOOTH_SCROLLING)
    BT_GATT_CHARACTERISTIC(BT_UUID_HIDS_REPORT,
                           BT_GATT_CHRC_READ | BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
                           BT_GATT_PERM_READ_ENCRYPT | BT_GATT_PERM_WRITE_ENCRYPT,
                           read_hids_mouse_feature_report, write_hids_mouse_feature_report, NULL),
    BT_GATT_DESCRIPTOR(BT_UUID_HIDS_REPORT_REF, BT_GATT_PERM_READ_ENCRYPT, read_hids_report_ref,
                       NULL, &mouse_feature),
#endif // IS_ENABLED(CONFIG_ZMK_POINTING_SMOOTH_SCROLLING)

#endif // IS_ENABLED(CONFIG_ZMK_POINTING)

#if IS_ENABLED(CONFIG_ZMK_HID_INDICATORS)
    BT_GATT_CHARACTERISTIC(BT_UUID_HIDS_REPORT,
                           BT_GATT_CHRC_READ | BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
                           BT_GATT_PERM_READ_ENCRYPT | BT_GATT_PERM_WRITE_ENCRYPT, NULL,
                           write_hids_leds_report, NULL),
    BT_GATT_DESCRIPTOR(BT_UUID_HIDS_REPORT_REF, BT_GATT_PERM_READ_ENCRYPT, read_hids_report_ref,
                       NULL, &led_indicators),
#endif // IS_ENABLED(CONFIG_ZMK_HID_INDICATORS)

    BT_GATT_CHARACTERISTIC(BT_UUID_HIDS_CTRL_POINT, BT_GATT_CHRC_WRITE_WITHOUT_RESP,
                           BT_GATT_PERM_WRITE, NULL, write_ctrl_point, &ctrl_point));

#define HOG_NOTIFY_MAX_RETRIES 100
#define HOG_NOTIFY_RETRY_MS 5

#if IS_ENABLED(CONFIG_ZMK_POINTING) && IS_ENABLED(CONFIG_ZMK_HOG_MOUSE_PIPELINE)
/* Mirrors nRF Desktop hids.c HIDS_SUBSCRIBER_PIPELINE_SIZE + RMK
 * hid_provider/mouse.rs motion-event synchronization. Mouse-only.
 *
 * mouse_in_flight: counter (0..PIPELINE_SIZE) of notifications currently
 * in the BLE controller. Each bt_gatt_notify_cb() increments; each
 * hog_notify_complete() decrements. When the counter reaches PIPELINE_SIZE,
 * new reports coalesce in mouse_coalesce until a completion fires.
 *
 * A slot is returned only by a completion callback, and ATT does not deliver
 * those for notifies still outstanding when a link goes down: bt_att_released()
 * nulls the channel and att_on_sent_cb() then drops the callback.  Every path
 * that can lose a completion therefore has to return the slots itself --
 * hog_host_disconnected() does, for any link -- and the releases below
 * saturate at zero, so returning a slot twice cannot push the count negative
 * and silently unbound the pipeline.
 */
#define HOG_MOUSE_PIPELINE_SIZE CONFIG_ZMK_HOG_MOUSE_PIPELINE_SIZE
static atomic_t mouse_in_flight;

/* Return one pipeline slot, never going below zero. */
static void mouse_in_flight_release(void) {
    atomic_val_t v = atomic_get(&mouse_in_flight);
    while (v > 0 && !atomic_cas(&mouse_in_flight, v, v - 1)) {
        v = atomic_get(&mouse_in_flight);
    }
}
static struct zmk_hid_mouse_report_body mouse_coalesce;
static bool mouse_coalesce_pending;
static struct k_spinlock mouse_coalesce_lock;

/* Reports whose buttons differ must not merge: a press and a release that
 * both arrive while one notify is in flight would otherwise collapse into
 * the release alone, and the host would never see the click.  A button
 * transition therefore closes the coalesce buffer into this sequence
 * (oldest first) and starts a new one; the sender drains the sequence
 * before the buffer.  Only when four transitions are already waiting does a
 * new one merge, as everything did before. */
#define HOG_MOUSE_SEQ_LEN 4
static struct zmk_hid_mouse_report_body mouse_seq[HOG_MOUSE_SEQ_LEN];
static uint8_t mouse_seq_head;
static uint8_t mouse_seq_count;

/* Under mouse_coalesce_lock: close the pending coalesce buffer into the
 * sequence.  Returns false, leaving the buffer pending, when it is full. */
static bool mouse_seq_push_locked(void) {
    if (!mouse_coalesce_pending || mouse_seq_count >= HOG_MOUSE_SEQ_LEN) {
        return false;
    }
    mouse_seq[(mouse_seq_head + mouse_seq_count) % HOG_MOUSE_SEQ_LEN] = mouse_coalesce;
    mouse_seq_count++;
    mouse_coalesce_pending = false;
    return true;
}

/* Under mouse_coalesce_lock: forget every pending report. */
static void mouse_pending_clear_locked(void) {
    mouse_coalesce = (struct zmk_hid_mouse_report_body){0};
    mouse_coalesce_pending = false;
    mouse_seq_head = 0;
    mouse_seq_count = 0;
}

/**
 * Merge a failed report's deltas back into the coalesce buffer.
 * If a new report arrived between our snapshot-clear and this restore,
 * we accumulate (sum + clamp) rather than replace — preventing the
 * silent delta loss that would otherwise occur.
 */
static void mouse_coalesce_restore(const struct zmk_hid_mouse_report_body *report) {
    k_spinlock_key_t key = k_spin_lock(&mouse_coalesce_lock);
    if (mouse_seq_count < HOG_MOUSE_SEQ_LEN) {
        /* Back to the front of the line, ahead of everything that arrived
         * since the snapshot, so the order of button transitions holds. */
        mouse_seq_head = (uint8_t)((mouse_seq_head + HOG_MOUSE_SEQ_LEN - 1) % HOG_MOUSE_SEQ_LEN);
        mouse_seq[mouse_seq_head] = *report;
        mouse_seq_count++;
    } else if (mouse_coalesce_pending) {
        int32_t x = (int32_t)mouse_coalesce.d_x + report->d_x;
        int32_t y = (int32_t)mouse_coalesce.d_y + report->d_y;
        int32_t sx = (int32_t)mouse_coalesce.d_scroll_x + report->d_scroll_x;
        int32_t sy = (int32_t)mouse_coalesce.d_scroll_y + report->d_scroll_y;
        mouse_coalesce.d_x = CLAMP(x, INT16_MIN, INT16_MAX);
        mouse_coalesce.d_y = CLAMP(y, INT16_MIN, INT16_MAX);
        mouse_coalesce.d_scroll_x = CLAMP(sx, INT16_MIN, INT16_MAX);
        mouse_coalesce.d_scroll_y = CLAMP(sy, INT16_MIN, INT16_MAX);
        /* Keep the newer buttons already in mouse_coalesce. */
    } else {
        mouse_coalesce = *report;
        mouse_coalesce_pending = true;
    }
    k_spin_unlock(&mouse_coalesce_lock, key);
}
extern struct k_work_delayable hog_mouse_work;
#endif

static void hog_notify_complete(struct bt_conn *conn, void *user_data) {
    struct k_work_delayable *work = (struct k_work_delayable *)user_data;
#if IS_ENABLED(CONFIG_ZMK_POINTING) && IS_ENABLED(CONFIG_ZMK_HOG_MOUSE_PIPELINE)
    if (work == &hog_mouse_work) {
        mouse_in_flight_release();
    }
#endif
    k_work_reschedule(work, K_NO_WAIT);
}

/* ──── Consolidated notify-or-defer helper ────
 *
 * Implements the hardened event-driven notify pattern used by all HOG
 * report types. Handles:
 *   - Connection acquisition + security gate (event-driven wake via
 *     hog_security_changed / input_ccc_changed callbacks)
 *   - Transient errors: bounded retry timer as fallback for -ENOMEM
 *     (no event exists for "ATT buffer freed by other module")
 *   - -EPERM: re-kicks security, defers to security_changed callback
 *   - -EINVAL: defers to input_ccc_changed callback (host subscribes)
 *
 * Returns:
 *   HOG_NOTIFY_OK       — notify succeeded, report consumed
 *   HOG_NOTIFY_DEFERRED — transient failure, worker should return
 *                          (will be re-triggered by event or timer)
 *   HOG_NOTIFY_DROP     — retry budget exhausted, caller should purge
 */
enum hog_notify_result { HOG_NOTIFY_OK = 0, HOG_NOTIFY_DEFERRED, HOG_NOTIFY_DROP };

static enum hog_notify_result hog_notify_try(
    const struct bt_gatt_attr *attr,
    const void *data, uint16_t len,
    struct k_work_delayable *work,
    int *retries, const char *name)
{
    struct bt_conn *conn = zmk_ble_active_profile_conn();
    if (!conn) {
        return HOG_NOTIFY_DEFERRED;
    }

    /* Security gate: encrypted link required.
     * Event-driven: hog_security_changed re-triggers on L2. */
    if (bt_conn_get_security(conn) < BT_SECURITY_L2) {
        bt_conn_set_security(conn, BT_SECURITY_L2);
        bt_conn_unref(conn);
        return HOG_NOTIFY_DEFERRED;
    }

    struct bt_gatt_notify_params params = {
        .attr = attr,
        .data = data,
        .len = len,
        .func = hog_notify_complete,
        .user_data = work,
    };

    int err = bt_gatt_notify_cb(conn, &params);
    bt_conn_unref(conn);

    if (!err) {
        *retries = 0;
        return HOG_NOTIFY_OK;
    }

    if (err == -ENOMEM || err == -EINVAL || err == -EPERM) {
        if (err == -EPERM) {
            /* Re-kick encryption — security_changed will wake us */
            struct bt_conn *c = zmk_ble_active_profile_conn();
            if (c) { bt_conn_set_security(c, BT_SECURITY_L2); bt_conn_unref(c); }
        }
        if (++(*retries) > HOG_NOTIFY_MAX_RETRIES) {
            LOG_WRN("%s: notify retry budget exhausted (err %d)", name, err);
            *retries = 0;
            return HOG_NOTIFY_DROP;
        }
        /* Fallback timer — events (CCC write, security_changed,
         * hog_notify_complete) will typically fire first. */
        k_work_schedule(work, K_MSEC(HOG_NOTIFY_RETRY_MS));
        return HOG_NOTIFY_DEFERRED;
    }

    /* Non-retryable error (e.g. -ENOTCONN) — silently consume */
    LOG_DBG("%s: notify error %d (non-retryable)", name, err);
    *retries = 0;
    return HOG_NOTIFY_OK;
}

K_MSGQ_DEFINE(zmk_hog_keyboard_msgq, sizeof(struct zmk_hid_keyboard_report_body),
              CONFIG_ZMK_BLE_KEYBOARD_REPORT_QUEUE_SIZE, 4);

static int hog_keyboard_retries;

void send_keyboard_report_callback(struct k_work *work);
K_WORK_DELAYABLE_DEFINE(hog_keyboard_work, send_keyboard_report_callback);

void send_keyboard_report_callback(struct k_work *work) {
    struct zmk_hid_keyboard_report_body report;

    while (k_msgq_peek(&zmk_hog_keyboard_msgq, &report) == 0) {
        enum hog_notify_result r = hog_notify_try(
            &hog_svc.attrs[5], &report, sizeof(report),
            &hog_keyboard_work, &hog_keyboard_retries, "kbd");
        switch (r) {
        case HOG_NOTIFY_OK:
            k_msgq_get(&zmk_hog_keyboard_msgq, &report, K_NO_WAIT);
            continue;
        case HOG_NOTIFY_DEFERRED:
            return;
        case HOG_NOTIFY_DROP:
            k_msgq_purge(&zmk_hog_keyboard_msgq);
            return;
        }
    }
}

int zmk_hog_send_keyboard_report(struct zmk_hid_keyboard_report_body *report) {
    int err = k_msgq_put(&zmk_hog_keyboard_msgq, report, K_NO_WAIT);
    if (err) {
        switch (err) {
        /* k_msgq_put() with K_NO_WAIT returns -ENOMSG when the queue is full;
         * older code checked for -EAGAIN which never matched, causing reports
         * to be silently dropped without rescheduling the drain work. */
        case -ENOMSG:
        case -EAGAIN: {
            LOG_WRN("Keyboard message queue full, popping first message and queueing again");
            struct zmk_hid_keyboard_report_body discarded_report;
            k_msgq_get(&zmk_hog_keyboard_msgq, &discarded_report, K_NO_WAIT);
            return zmk_hog_send_keyboard_report(report);
        }
        default:
            LOG_WRN("Failed to queue keyboard report to send (%d)", err);
            return err;
        }
    }

    k_work_schedule(&hog_keyboard_work, K_NO_WAIT);

    return 0;
};

K_MSGQ_DEFINE(zmk_hog_consumer_msgq, sizeof(struct zmk_hid_consumer_report_body),
              CONFIG_ZMK_BLE_CONSUMER_REPORT_QUEUE_SIZE, 4);

static int hog_consumer_retries;

void send_consumer_report_callback(struct k_work *work);
K_WORK_DELAYABLE_DEFINE(hog_consumer_work, send_consumer_report_callback);

void send_consumer_report_callback(struct k_work *work) {
    struct zmk_hid_consumer_report_body report;

    while (k_msgq_peek(&zmk_hog_consumer_msgq, &report) == 0) {
        enum hog_notify_result r = hog_notify_try(
            &hog_svc.attrs[9], &report, sizeof(report),
            &hog_consumer_work, &hog_consumer_retries, "consumer");
        switch (r) {
        case HOG_NOTIFY_OK:
            k_msgq_get(&zmk_hog_consumer_msgq, &report, K_NO_WAIT);
            continue;
        case HOG_NOTIFY_DEFERRED:
            return;
        case HOG_NOTIFY_DROP:
            k_msgq_purge(&zmk_hog_consumer_msgq);
            return;
        }
    }
};

int zmk_hog_send_consumer_report(struct zmk_hid_consumer_report_body *report) {
    int err = k_msgq_put(&zmk_hog_consumer_msgq, report, K_NO_WAIT);
    if (err) {
        switch (err) {
        /* k_msgq_put() with K_NO_WAIT returns -ENOMSG when the queue is full. */
        case -ENOMSG:
        case -EAGAIN: {
            LOG_WRN("Consumer message queue full, popping first message and queueing again");
            struct zmk_hid_consumer_report_body discarded_report;
            k_msgq_get(&zmk_hog_consumer_msgq, &discarded_report, K_NO_WAIT);
            return zmk_hog_send_consumer_report(report);
        }
        default:
            LOG_WRN("Failed to queue consumer report to send (%d)", err);
            return err;
        }
    }

    k_work_schedule(&hog_consumer_work, K_NO_WAIT);

    return 0;
};

#if IS_ENABLED(CONFIG_ZMK_POINTING)

#if !IS_ENABLED(CONFIG_ZMK_HOG_MOUSE_PIPELINE)
K_MSGQ_DEFINE(zmk_hog_mouse_msgq, sizeof(struct zmk_hid_mouse_report_body),
              CONFIG_ZMK_BLE_MOUSE_REPORT_QUEUE_SIZE, 4);
#endif

static int hog_mouse_retries;

void send_mouse_report_callback(struct k_work *work);
K_WORK_DELAYABLE_DEFINE(hog_mouse_work, send_mouse_report_callback);

void send_mouse_report_callback(struct k_work *work) {
    struct zmk_hid_mouse_report_body report;
    while (true) {
#if IS_ENABLED(CONFIG_ZMK_HOG_MOUSE_PIPELINE)
        /* Event-driven gate: up to PIPELINE_SIZE notifies in flight.
         * Completion callbacks decrement and re-trigger this worker. */
        if (atomic_get(&mouse_in_flight) >= HOG_MOUSE_PIPELINE_SIZE) {
            return;
        }
#endif

        /* Security pre-check: don't attempt notify until encrypted.
         * hog_security_changed callback re-triggers when L2 is reached. */
        {
            struct bt_conn *conn = zmk_ble_active_profile_conn();
            if (conn == NULL) {
                return;
            }
            if (bt_conn_get_security(conn) < BT_SECURITY_L2) {
                bt_conn_set_security(conn, BT_SECURITY_L2);
                bt_conn_unref(conn);
                return;
            }
            bt_conn_unref(conn);
        }

#if IS_ENABLED(CONFIG_ZMK_HOG_MOUSE_PIPELINE)
        /* Oldest closed report first, then a snapshot of the coalesce buffer. */
        {
            k_spinlock_key_t key = k_spin_lock(&mouse_coalesce_lock);
            if (mouse_seq_count > 0) {
                report = mouse_seq[mouse_seq_head];
                mouse_seq_head = (uint8_t)((mouse_seq_head + 1) % HOG_MOUSE_SEQ_LEN);
                mouse_seq_count--;
            } else if (!mouse_coalesce_pending) {
                k_spin_unlock(&mouse_coalesce_lock, key);
                return;
            } else {
                report = mouse_coalesce;
                mouse_coalesce_pending = false;
            }
            k_spin_unlock(&mouse_coalesce_lock, key);
        }
#else
        if (k_msgq_peek(&zmk_hog_mouse_msgq, &report) != 0) {
            return;
        }
#endif

        struct bt_conn *conn = zmk_ble_active_profile_conn();
        if (conn == NULL) {
#if IS_ENABLED(CONFIG_ZMK_HOG_MOUSE_PIPELINE)
            mouse_coalesce_restore(&report);
#endif
            return;
        }

        struct bt_gatt_notify_params notify_params = {
            .attr = &hog_svc.attrs[13],
            .data = &report,
            .len = sizeof(report),
            .func = hog_notify_complete,
            .user_data = &hog_mouse_work,
        };

#if IS_ENABLED(CONFIG_ZMK_HOG_MOUSE_PIPELINE)
        /* Optimistic increment BEFORE send: completion CB decrements.
         * On any error we roll back below. */
        atomic_inc(&mouse_in_flight);
#endif

        int err = bt_gatt_notify_cb(conn, &notify_params);
        if (err == -ENOMEM || err == -EINVAL || err == -EPERM) {
            if (err == -EPERM) {
                bt_conn_set_security(conn, BT_SECURITY_L2);
            }
            bt_conn_unref(conn);
#if IS_ENABLED(CONFIG_ZMK_HOG_MOUSE_PIPELINE)
            /* Roll back optimistic increment — completion CB won't fire. */
            mouse_in_flight_release();
            mouse_coalesce_restore(&report);
#endif
            if (++hog_mouse_retries > HOG_NOTIFY_MAX_RETRIES) {
#if IS_ENABLED(CONFIG_ZMK_HOG_MOUSE_PIPELINE)
                LOG_WRN("Mouse pipeline: notify exhaustion after %d retries (err %d), "
                        "coalesced data retained", HOG_NOTIFY_MAX_RETRIES, err);
#else
                LOG_WRN("Notify exhaustion: dropping mouse reports (err %d, %d retries)",
                        err, HOG_NOTIFY_MAX_RETRIES);
#endif
#if !IS_ENABLED(CONFIG_ZMK_HOG_MOUSE_PIPELINE)
                k_msgq_purge(&zmk_hog_mouse_msgq);
#endif
                hog_mouse_retries = 0;
                return;
            }
            k_work_schedule(&hog_mouse_work, K_MSEC(HOG_NOTIFY_RETRY_MS));
            return;
        }

#if !IS_ENABLED(CONFIG_ZMK_HOG_MOUSE_PIPELINE)
        k_msgq_get(&zmk_hog_mouse_msgq, &report, K_NO_WAIT);
#endif
        hog_mouse_retries = 0;

        if (err) {
#if IS_ENABLED(CONFIG_ZMK_HOG_MOUSE_PIPELINE)
            mouse_in_flight_release();
#endif
            LOG_DBG("Error notifying %d", err);
        }

        bt_conn_unref(conn);
    }
};

int zmk_hog_send_mouse_report(struct zmk_hid_mouse_report_body *report) {
#if IS_ENABLED(CONFIG_ZMK_HOG_MOUSE_PIPELINE)
    /* Always accumulate into the coalesce buffer. The send worker snapshots
     * and clears it when a pipeline slot is available. Under backpressure,
     * deltas sum into one report instead of queueing individually. */
    k_spinlock_key_t key = k_spin_lock(&mouse_coalesce_lock);
    if (mouse_coalesce_pending && report->buttons != mouse_coalesce.buttons) {
        (void)mouse_seq_push_locked(); /* a button transition is a boundary */
    }
    if (mouse_coalesce_pending) {
        int32_t x = (int32_t)mouse_coalesce.d_x + report->d_x;
        int32_t y = (int32_t)mouse_coalesce.d_y + report->d_y;
        int32_t sx = (int32_t)mouse_coalesce.d_scroll_x + report->d_scroll_x;
        int32_t sy = (int32_t)mouse_coalesce.d_scroll_y + report->d_scroll_y;
        mouse_coalesce.d_x = CLAMP(x, INT16_MIN, INT16_MAX);
        mouse_coalesce.d_y = CLAMP(y, INT16_MIN, INT16_MAX);
        mouse_coalesce.d_scroll_x = CLAMP(sx, INT16_MIN, INT16_MAX);
        mouse_coalesce.d_scroll_y = CLAMP(sy, INT16_MIN, INT16_MAX);
        mouse_coalesce.buttons = report->buttons;
    } else {
        mouse_coalesce = *report;
        mouse_coalesce_pending = true;
    }
    k_spin_unlock(&mouse_coalesce_lock, key);
    k_work_schedule(&hog_mouse_work, K_NO_WAIT);
    return 0;
#else
    int err = k_msgq_put(&zmk_hog_mouse_msgq, report, K_NO_WAIT);
    if (err) {
        switch (err) {
        case -ENOMSG:
        case -EAGAIN: {
            LOG_WRN("Mouse message queue full, popping first message and queueing again");
            struct zmk_hid_mouse_report_body discarded_report;
            k_msgq_get(&zmk_hog_mouse_msgq, &discarded_report, K_NO_WAIT);
            return zmk_hog_send_mouse_report(report);
        }
        default:
            LOG_WRN("Failed to queue mouse report to send (%d)", err);
            return err;
        }
    }

    k_work_schedule(&hog_mouse_work, K_NO_WAIT);
    return 0;
#endif
};

void zmk_hog_mouse_clear_queue(void) {
#if !IS_ENABLED(CONFIG_ZMK_HOG_MOUSE_PIPELINE)
    k_msgq_purge(&zmk_hog_mouse_msgq);
#endif
    hog_mouse_retries = 0;
#if IS_ENABLED(CONFIG_ZMK_HOG_MOUSE_PIPELINE)
    k_spinlock_key_t key = k_spin_lock(&mouse_coalesce_lock);
    mouse_pending_clear_locked();
    k_spin_unlock(&mouse_coalesce_lock, key);
    /* mouse_in_flight is left to its completions: the notifies already
     * handed to the host stack still complete and decrement it. */
#endif
}
#endif // IS_ENABLED(CONFIG_ZMK_POINTING)

/* ──── Event-driven security gate ────
 * Instead of polling every 5ms waiting for the host to reach L2,
 * we simply return when unencrypted. This callback re-triggers all
 * HOG work items the instant encryption completes — zero polling. */
static void hog_security_changed(struct bt_conn *conn, bt_security_t level,
                                 enum bt_security_err err) {
    if (err || level < BT_SECURITY_L2) {
        return;
    }

    /* Only act on the peripheral (host-facing) role */
    struct bt_conn_info info;
    if (bt_conn_get_info(conn, &info) || info.role != BT_CONN_ROLE_PERIPHERAL) {
        return;
    }

    /* Re-trigger all HOG workers — they check queue/coalesce and exit if empty */
    k_work_schedule(&hog_keyboard_work, K_NO_WAIT);
    k_work_schedule(&hog_consumer_work, K_NO_WAIT);
#if IS_ENABLED(CONFIG_ZMK_POINTING)
    k_work_schedule(&hog_mouse_work, K_NO_WAIT);
#endif
}

BT_CONN_CB_DEFINE(hog_security_cb) = {
    .security_changed = hog_security_changed,
};

#if IS_ENABLED(CONFIG_ZMK_HOG_RELEASE_ON_DISCONNECT)

/* Release HID state when a HOG host disconnects so reconnect doesn't carry
 * over stuck modifiers/keys/buttons. Pairs with the split-side
 * zmk_input_split_peripheral_disconnected() that releases pointing input
 * forwarded from peripherals (cherry-pick of zmk#2721). This handles the
 * complementary case: the host-facing HOG link dropping while keys are held.
 *
 * If a mouse pipeline is configured, also drains the coalesce buffer and
 * resets in-flight counters so a stale pending report can't ride a fresh
 * connection.
 */
static void hog_host_disconnected(struct bt_conn *conn, uint8_t reason) {
    struct bt_conn_info info;
    if (bt_conn_get_info(conn, &info) != 0) {
        return;
    }
    /* HOG runs in the peripheral role (the keyboard advertises to a host).
     * Ignore central-role disconnects (split peripheral link) — those have
     * their own cleanup path in app/src/split/bluetooth/central.c. */
    if (info.role != BT_HCI_ROLE_PERIPHERAL) {
        return;
    }

    LOG_INF("HOG host disconnect (reason 0x%02x), clearing HID state", reason);

#if IS_ENABLED(CONFIG_ZMK_POINTING) && IS_ENABLED(CONFIG_ZMK_HOG_MOUSE_PIPELINE)
    /* The in-flight slots belong to the link going down, whichever profile it
     * was: ATT has already dropped their completion callbacks, so nobody else
     * will ever return them.  Tying this to the *current* profile's address
     * stranded them whenever the profile changed between the notify and the
     * disconnect -- a BT_SEL while the trackpad was moving was enough -- and at
     * PIPELINE_SIZE 2 two stranded slots shut the pointer down until a reboot,
     * with nothing logged on any build.  Releasing slots that a still-live link
     * owns is the cheaper mistake: it admits at most PIPELINE_SIZE extra
     * notifies, which the host's flow control and the -ENOMEM path above
     * already absorb. */
    atomic_clear(&mouse_in_flight);
#endif

    /* The coalesce buffer and the global HID state, by contrast, belong to the
     * active profile alone: a background profile dropping must not wipe
     * either. */
    bt_addr_le_t *active_addr = zmk_ble_active_profile_addr();
    if (active_addr == NULL || !bt_addr_le_eq(info.le.dst, active_addr)) {
        return;
    }
#if IS_ENABLED(CONFIG_ZMK_POINTING) && IS_ENABLED(CONFIG_ZMK_HOG_MOUSE_PIPELINE)
    {
        k_spinlock_key_t key = k_spin_lock(&mouse_coalesce_lock);
        mouse_pending_clear_locked();
        k_spin_unlock(&mouse_coalesce_lock, key);
    }
#endif
    /* ...and the global HID state only while BLE is the selected endpoint.
     * With USB selected the BLE host holds nothing (leaving BLE sent it empty
     * reports), and clearing here would release a drag, click or modifier
     * held over USB instead. */
    if (zmk_endpoint_get_selected().transport == ZMK_TRANSPORT_BLE) {
        zmk_endpoint_clear_reports();
    }
}

BT_CONN_CB_DEFINE(hog_conn_callbacks) = {
    .disconnected = hog_host_disconnected,
};

#endif // IS_ENABLED(CONFIG_ZMK_HOG_RELEASE_ON_DISCONNECT)


