/*
 * Dongle: USB settings interface for tools/ivymouse-settings.html (WebHID).
 *
 * A second USB HID interface, vendor usage page 0xFF1C, with two 32-byte
 * feature reports. The mouse interface is not touched: this one has no
 * input reports and only works while the page reads or writes it (USB
 * control transfers), so mouse reports and their timing stay the same.
 *
 * Report 1 (read, status):
 *   [0] 1 (report id)   [1] protocol version (1)
 *   [2] flags: 1 = mouse heard recently, 2 = battery known, 4 = charging,
 *              8 = CPI known
 *   [3] battery %       [4..5] mouse CPI   [6..7] CPI being set (0 = none)
 *   [8] seconds since the mouse was last heard (255 = 255 or more / never)
 *   [9..10] CPI step (50)   [11..12] CPI min   [13..14] CPI max
 * Report 2 (write, command):
 *   [0] 2 (report id)   [1] 1 = set CPI   [2..3] CPI
 *
 * Set CPI goes to the mouse as the behavior "ivy_dpi" over the split link
 * and is repeated once a second until the mouse reports that CPI (at most
 * 10 times).
 *
 * The mouse is only asked for its status (ivy_dpi with param1 = 0) while
 * the page is open, i.e. while it keeps reading report 1: once when it
 * starts and then every CONFIG_IVYMOUSE_CONFIG_ASK_S. With the page closed
 * the dongle sends nothing to the mouse.
 *
 * SPDX-License-Identifier: MIT
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/init.h>
#include <zephyr/usb/usb_device.h>
#include <zephyr/usb/class/usb_hid.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/logging/log.h>

#include <zmk/behavior.h>
#include <zmk/event_manager.h>
#include <zmk/events/battery_state_changed.h>
#include <zmk/split/central.h>

#include "click_guard.h"

LOG_MODULE_REGISTER(ivymouse_config, CONFIG_ZMK_LOG_LEVEL);

#define REPORT_LEN 32 /* including the report id */
#define ID_STATUS 1
#define ID_COMMAND 2
#define CMD_SET_CPI 1
#define PROTO_VERSION 1
#define CPI_MIN 50
#define CPI_MAX 26000
#define CPI_STEP 50
#define CHARGING_LEVEL 101
#define RETRIES 10
#define REPORT_TYPE_FEATURE 3 /* HID spec: GET/SET_REPORT wValue high byte */

static const uint8_t report_desc[] = {
    0x06, 0x1C, 0xFF,       /* Usage Page (Vendor 0xFF1C) */
    0x09, 0x01,             /* Usage (1) */
    0xA1, 0x01,             /* Collection (Application) */
    0x85, ID_STATUS,        /*   Report ID (1) */
    0x09, 0x02,             /*   Usage (2) */
    0x15, 0x00,             /*   Logical Minimum (0) */
    0x26, 0xFF, 0x00,       /*   Logical Maximum (255) */
    0x75, 0x08,             /*   Report Size (8) */
    0x95, REPORT_LEN - 1,   /*   Report Count (31) */
    0xB1, 0x02,             /*   Feature (Data,Var,Abs) */
    0x85, ID_COMMAND,       /*   Report ID (2) */
    0x09, 0x03,             /*   Usage (3) */
    0x15, 0x00,             /*   Logical Minimum (0) */
    0x26, 0xFF, 0x00,       /*   Logical Maximum (255) */
    0x75, 0x08,             /*   Report Size (8) */
    0x95, REPORT_LEN - 1,   /*   Report Count (31) */
    0xB1, 0x02,             /*   Feature (Data,Var,Abs) */
    0xC0,                   /* End Collection */
};

static const struct device *cfg_dev;

static atomic_t batt_level = ATOMIC_INIT(-1);
static atomic_t mouse_cpi;      /* 0 = not known */
static atomic_t wanted_cpi;     /* 0 = nothing being set */
static atomic_t heard_ms;
static atomic_t heard_any;
static int tries;
/* Split source id of the mouse: its CONFIG_ZMK_SPLIT_ESB_PERIPHERAL_ID (1).
 * The ESB peripheral ignores commands for any other id. Learnt from the
 * mouse's battery events, in case it is ever changed. */
static atomic_t mouse_source = ATOMIC_INIT(CONFIG_IVYMOUSE_CONFIG_MOUSE_SOURCE);

static uint8_t status_buf[REPORT_LEN];

/* page reads report 1 about once a second; 3 s without a read = closed */
#define PAGE_OPEN_MS 3000
static atomic_t page_read_ms;
static atomic_t page_open;

static void heard(void) {
    atomic_set(&heard_ms, (atomic_val_t)k_uptime_get_32());
    atomic_set(&heard_any, 1);
}

/* ---- sending the CPI to the mouse ---- */

static int invoke_dpi(uint32_t param);

static void send_work_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(send_work, send_work_cb);

static void send_work_cb(struct k_work *work) {
    uint32_t want = (uint32_t)atomic_get(&wanted_cpi);
    if (want == 0) {
        return;
    }
    if ((uint32_t)atomic_get(&mouse_cpi) == want || tries >= RETRIES) {
        if (tries >= RETRIES) {
            LOG_WRN("mouse did not confirm CPI %u", want);
        }
        atomic_cas(&wanted_cpi, (atomic_val_t)want, 0);
        return;
    }
    tries++;
    int err = invoke_dpi(want);
    LOG_INF("CPI %u -> mouse (try %d, err %d)", want, tries, err);
    k_work_reschedule(&send_work, K_SECONDS(1));
}

static int invoke_dpi(uint32_t param) {
    struct zmk_behavior_binding binding = {
        .behavior_dev = "ivy_dpi",
        .param1 = param,
    };
    struct zmk_behavior_binding_event event = {
        .position = 0,
        .timestamp = k_uptime_get(),
    };
    return zmk_split_central_invoke_behavior((uint8_t)atomic_get(&mouse_source), &binding, event,
                                             true);
}

/* While the page is open: ask the mouse for CPI and battery */
static void ask_work_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(ask_work, ask_work_cb);

static void ask_work_cb(struct k_work *work) {
    if (k_uptime_get_32() - (uint32_t)atomic_get(&page_read_ms) > PAGE_OPEN_MS) {
        atomic_set(&page_open, 0); /* page closed: stop asking */
        return;
    }
    if (atomic_get(&wanted_cpi) == 0) { /* a set-CPI in flight confirms anyway */
        invoke_dpi(0);
    }
    k_work_reschedule(&ask_work, K_SECONDS(CONFIG_IVYMOUSE_CONFIG_ASK_S));
}

void ivymouse_config_mouse_dpi(uint32_t cpi) {
    atomic_set(&mouse_cpi, (atomic_val_t)cpi);
    heard();
    if ((uint32_t)atomic_get(&wanted_cpi) == cpi) {
        atomic_set(&wanted_cpi, 0);
        k_work_cancel_delayable(&send_work);
    }
}

static int on_battery(const zmk_event_t *eh) {
    const struct zmk_peripheral_battery_state_changed *ev =
        as_zmk_peripheral_battery_state_changed(eh);
    if (ev) {
        atomic_set(&batt_level, ev->state_of_charge);
        atomic_set(&mouse_source, ev->source);
        heard();
    }
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(ivymouse_config, on_battery);
ZMK_SUBSCRIPTION(ivymouse_config, zmk_peripheral_battery_state_changed);

/* ---- USB feature reports ---- */

static void fill_status(void) {
    int lv = (int)atomic_get(&batt_level);
    uint32_t cpi = (uint32_t)atomic_get(&mouse_cpi);
    uint32_t want = (uint32_t)atomic_get(&wanted_cpi);
    uint32_t age_s = 255;
    if (atomic_get(&heard_any)) {
        age_s = (k_uptime_get_32() - (uint32_t)atomic_get(&heard_ms)) / 1000U;
    }
    uint8_t flags = 0;
    if (age_s < CONFIG_IVYMOUSE_CONFIG_STALE_S) {
        flags |= 1;
    }
    if (lv >= 0) {
        flags |= 2;
    }
    if (lv >= CHARGING_LEVEL) {
        flags |= 4;
    }
    if (cpi) {
        flags |= 8;
    }

    memset(status_buf, 0, sizeof(status_buf));
    status_buf[0] = ID_STATUS;
    status_buf[1] = PROTO_VERSION;
    status_buf[2] = flags;
    status_buf[3] = lv < 0 ? 0 : (lv > 100 ? 100 : (uint8_t)lv);
    sys_put_le16((uint16_t)cpi, &status_buf[4]);
    sys_put_le16((uint16_t)want, &status_buf[6]);
    status_buf[8] = age_s > 255 ? 255 : (uint8_t)age_s;
    sys_put_le16(CPI_STEP, &status_buf[9]);
    sys_put_le16(CPI_MIN, &status_buf[11]);
    sys_put_le16(CPI_MAX, &status_buf[13]);
}

static int get_report_cb(const struct device *dev, struct usb_setup_packet *setup, int32_t *len,
                         uint8_t **data) {
    uint8_t type = setup->wValue >> 8, id = setup->wValue & 0xFF;
    if (type != REPORT_TYPE_FEATURE || id != ID_STATUS) {
        return -ENOTSUP;
    }
    atomic_set(&page_read_ms, (atomic_val_t)k_uptime_get_32());
    if (atomic_cas(&page_open, 0, 1)) {
        k_work_reschedule(&ask_work, K_NO_WAIT); /* page just opened */
    }
    fill_status();
    *data = status_buf;
    *len = MIN((int32_t)sizeof(status_buf), (int32_t)setup->wLength);
    return 0;
}

static int set_report_cb(const struct device *dev, struct usb_setup_packet *setup, int32_t *len,
                         uint8_t **data) {
    uint8_t type = setup->wValue >> 8, id = setup->wValue & 0xFF;
    if (type != REPORT_TYPE_FEATURE || id != ID_COMMAND || *len < 4) {
        return -ENOTSUP;
    }
    const uint8_t *d = *data;
    if (d[0] != ID_COMMAND) {
        return -EINVAL;
    }
    if (d[1] == CMD_SET_CPI) {
        uint32_t cpi = sys_get_le16(&d[2]);
        if (cpi < CPI_MIN || cpi > CPI_MAX) {
            return -EINVAL;
        }
        cpi = (cpi + CPI_STEP / 2) / CPI_STEP * CPI_STEP;
        atomic_set(&wanted_cpi, (atomic_val_t)cpi);
        tries = 0;
        k_work_reschedule(&send_work, K_NO_WAIT);
        return 0;
    }
    return -ENOTSUP;
}

static const struct hid_ops cfg_ops = {
    .get_report = get_report_cb,
    .set_report = set_report_cb,
};

static int ivymouse_config_init(void) {
    cfg_dev = device_get_binding("HID_1");
    if (cfg_dev == NULL) {
        LOG_ERR("HID_1 not found (CONFIG_USB_HID_DEVICE_COUNT=2?)");
        return -ENODEV;
    }
    usb_hid_register_device(cfg_dev, report_desc, sizeof(report_desc), &cfg_ops);
    return usb_hid_init(cfg_dev);
}

/* After ZMK's own HID_0 (95), before usb_enable() (96) */
SYS_INIT(ivymouse_config_init, APPLICATION, 95);
