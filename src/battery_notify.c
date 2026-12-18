/*
 * Mouse side: measure the battery and report it to the dongle, which keeps
 * it on its RGB LED all the time.
 *   - after every measurement (every CONFIG_IVYMOUSE_BATT_SAMPLE_INTERVAL_S)
 *   - the last known level again every CONFIG_IVYMOUSE_BATT_REPORT_S, so a
 *     dongle that was just plugged in / restarted shows it quickly and can
 *     tell when the mouse is gone (no reports -> LED off)
 *   - IVYMOUSE_BATT_CHARGING (101) while USB power is present
 * One small packet every 30 s: no effect on motion or clicks.
 *
 * Replaces ZMK's own battery reporting (which sends on every 1 % change),
 * so CONFIG_ZMK_BATTERY_REPORTING must be off on the mouse.
 *
 * Accuracy:
 *  - Measured only while the mouse lies still (no motion for
 *    CONFIG_IVYMOUSE_BATT_IDLE_MS). Radio + sensor current makes the battery
 *    voltage sag while moving, which reads low. A due measurement waits for
 *    a still moment (at most CONFIG_IVYMOUSE_BATT_MAX_WAIT_S).
 *  - CONFIG_IVYMOUSE_BATT_SAMPLES readings in a row; the highest and lowest
 *    quarter are dropped and the rest averaged. Thrown away and retried if
 *    the mouse moved during them.
 *  - Voltage -> % with a LiPo discharge curve instead of ZMK's straight line
 *    (3.45 V..4.20 V), which is far off in the flat middle of the curve.
 *  - Not measured while USB power is present (charging voltage reads high).
 *    For CONFIG_IVYMOUSE_BATT_SETTLE_S after unplugging the reading is only
 *    provisional (still a little high); the first one after that replaces it.
 *  - The % only goes down while on battery, so small ups and downs between
 *    measurements don't make the level jump around.
 *
 * Performance: runs in its own lowest-priority thread, never in the system
 * work queue (ZMK's divider driver sleeps 10 ms per reading to let the
 * divider settle). Motion, clicks and the radio always preempt it.
 *
 * SPDX-License-Identifier: MIT
 */

#include <stdlib.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/init.h>
#include <zephyr/logging/log.h>
#include <hal/nrf_power.h>

#include <zmk/split/transport/types.h>
#include <zmk/split/peripheral.h>

#include "click_guard.h"

LOG_MODULE_REGISTER(ivymouse_batt, CONFIG_ZMK_LOG_LEVEL);

#define BATTERY_NODE DT_CHOSEN(zmk_battery)
#if !DT_NODE_EXISTS(BATTERY_NODE)
#error "No zmk,battery chosen node: battery level cannot be measured on this board"
#endif

#define NSAMPLES CONFIG_IVYMOUSE_BATT_SAMPLES
#define CHARGING_LEVEL 101 /* "on USB power", understood by the dongle LED */
/* How often to look again while waiting for USB power to go / the mouse to
 * lie still. */
#define RECHECK_STILL K_MSEC(100)
#define RECHECK_USB K_SECONDS(5)

int zmk_split_esb_peripheral_send_input(uint16_t code, int32_t value);
uint32_t zmk_split_esb_peripheral_last_motion_ms(void);

static const struct device *const battery = DEVICE_DT_GET(BATTERY_NODE);

static K_THREAD_STACK_DEFINE(batt_stack, 1536);
static struct k_work_q batt_q;
static struct k_work_delayable sample_work;
static struct k_work_delayable keep_work;

static bool provisional;      /* last_pct measured soon after unplugging */
static int last_pct = -1;     /* filtered level, -1 = not measured yet */
static int64_t due_ms;        /* when the current measurement became due */
static int64_t usb_gone_ms = -1; /* when USB power went away, -1 = never present */
static bool usb_seen;

/* Used by src/alive_led.c for the blink colour */
int ivymouse_battery_pct(void) { return last_pct; }

/*
 * Typical 1-cell LiPo, open-circuit / light load (a mouse draws ~0.05 C).
 * Must stay sorted by voltage, highest first.
 */
static const struct {
    uint16_t mv;
    uint8_t pct;
} curve[] = {
    {4200, 100}, {4150, 95}, {4110, 90}, {4080, 85}, {4020, 80}, {3980, 75},
    {3950, 70},  {3910, 65}, {3870, 60}, {3850, 55}, {3840, 50}, {3820, 45},
    {3800, 40},  {3790, 35}, {3770, 30}, {3750, 25}, {3730, 20}, {3710, 15},
    {3690, 10},  {3610, 5},  {3300, 0},
};

static uint8_t mv_to_pct(int mv) {
    if (mv >= curve[0].mv) {
        return 100;
    }
    for (size_t i = 1; i < ARRAY_SIZE(curve); i++) {
        if (mv >= curve[i].mv) {
            int span_mv = curve[i - 1].mv - curve[i].mv;
            int span_pct = curve[i - 1].pct - curve[i].pct;
            return curve[i].pct + (mv - curve[i].mv) * span_pct / span_mv;
        }
    }
    return 0;
}

static int cmp_int(const void *a, const void *b) { return *(const int *)a - *(const int *)b; }

/* Several readings, middle half averaged. Returns mV or a negative error. */
static int read_mv(int *spread) {
    int mv[NSAMPLES];

    for (int i = 0; i < NSAMPLES; i++) {
        struct sensor_value v;
        int rc = sensor_sample_fetch_chan(battery, SENSOR_CHAN_GAUGE_VOLTAGE);
        if (rc == 0) {
            rc = sensor_channel_get(battery, SENSOR_CHAN_GAUGE_VOLTAGE, &v);
        }
        if (rc) {
            return rc;
        }
        mv[i] = v.val1 * 1000 + v.val2 / 1000;
    }
    qsort(mv, NSAMPLES, sizeof(mv[0]), cmp_int);

    int lo = NSAMPLES / 4, hi = NSAMPLES - NSAMPLES / 4, sum = 0;
    for (int i = lo; i < hi; i++) {
        sum += mv[i];
    }
    *spread = mv[NSAMPLES - 1] - mv[0];
    return sum / (hi - lo);
}

static bool usb_power(void) { return nrf_power_usbregstatus_vbusdet_get(NRF_POWER); }

static void send_level(uint8_t level) {
    struct zmk_split_transport_peripheral_event ev = {
        .type = ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_BATTERY_EVENT,
        .data = {.battery_event = {.level = level}},
    };
    int rc = zmk_split_peripheral_report_event(&ev);
    LOG_INF("battery %u%% sent to dongle (rc %d)", level, rc);
}

/* Current state for the dongle: charging, level, or nothing known yet. */
#if IS_ENABLED(CONFIG_IVYMOUSE_BATT_ON_REQUEST)
/* Gaming: report only while the settings page asks (the dongle sends a
 * request every few seconds while the page is open). After a request,
 * changes (charging, a new measurement) are sent for a while too. */
static atomic_t asked_ms;
static atomic_t asked_any;
#define ASKED_WINDOW_MS 15000

static bool page_open(void) {
    return atomic_get(&asked_any) &&
           k_uptime_get_32() - (uint32_t)atomic_get(&asked_ms) < ASKED_WINDOW_MS;
}
#endif

static void report_now(void) {
#if IS_ENABLED(CONFIG_IVYMOUSE_BATT_ON_REQUEST)
    if (!page_open()) {
        return;
    }
#endif
    if (usb_power()) {
        send_level(CHARGING_LEVEL);
    } else if (last_pct >= 0) {
        send_level((uint8_t)last_pct);
    }
#if !IS_ENABLED(CONFIG_IVYMOUSE_BATT_ON_REQUEST)
    k_work_reschedule_for_queue(&batt_q, &keep_work, K_SECONDS(CONFIG_IVYMOUSE_BATT_REPORT_S));
#endif
}

static void keep_work_cb(struct k_work *work) { report_now(); }

/* The settings page asked (via the dongle and src/mouse_dpi.c) */
static void request_work_cb(struct k_work *work) {
#if IS_ENABLED(CONFIG_IVYMOUSE_BATT_ON_REQUEST)
    atomic_set(&asked_ms, (atomic_val_t)k_uptime_get_32());
    atomic_set(&asked_any, 1);
#endif
    report_now();
}
static K_WORK_DEFINE(request_work, request_work_cb);

void ivymouse_batt_report_request(void) {
    k_work_submit_to_queue(&batt_q, &request_work);
}

/* USB power plugged in / pulled out: look once a second (one register read
 * in a timer interrupt, ~1 us) and on a change run the measurement step at
 * once, so the dongle turns blue within ~1 s instead of at the next 30 s
 * report or 3 min measurement. */
static bool vbus_last;

static void vbus_timer_cb(struct k_timer *t) {
    bool now = usb_power();
    if (now != vbus_last) {
        vbus_last = now;
        k_work_reschedule_for_queue(&batt_q, &sample_work, K_NO_WAIT);
    }
}
static K_TIMER_DEFINE(vbus_timer, vbus_timer_cb, NULL);

static void schedule_next(void) {
    due_ms = k_uptime_get() + CONFIG_IVYMOUSE_BATT_SAMPLE_INTERVAL_S * 1000LL;
    k_work_reschedule_for_queue(&batt_q, &sample_work,
                                K_SECONDS(CONFIG_IVYMOUSE_BATT_SAMPLE_INTERVAL_S));
}

static void debug_send(int mv, uint8_t pct, int spread, bool charging) {
#if IS_ENABLED(CONFIG_IVYMOUSE_MOUSE_LINK_STATS)
    /* value = charging << 31 | spread mV (7 bit) << 24 | % << 16 | mV */
    uint32_t v = ((uint32_t)charging << 31) | ((uint32_t)MIN(spread, 127) << 24) |
                 ((uint32_t)pct << 16) | (uint16_t)CLAMP(mv, 0, 65535);
    zmk_split_esb_peripheral_send_input(IVYMOUSE_LINK_CODE_BATT, (int32_t)v);
#else
    ARG_UNUSED(mv);
    ARG_UNUSED(pct);
    ARG_UNUSED(spread);
    ARG_UNUSED(charging);
#endif
}

static void sample_work_cb(struct k_work *work) {
    int64_t now = k_uptime_get();

    /* 1) USB power present: charging, the voltage reads high. Don't
     *    measure; tell the dongle it is charging. */
    if (usb_power()) {
        if (!usb_seen) {
            LOG_INF("battery: USB power present, not measuring while charging");
            debug_send(0, 0, 0, true);
            usb_seen = true;
            report_now();
        }
        usb_gone_ms = -1;
        k_work_reschedule_for_queue(&batt_q, &sample_work, RECHECK_USB);
        return;
    }
    if (usb_seen) {
        /* Just unplugged: the old level is stale (the battery was charged).
         * Measure right away, but only provisionally until it settles. */
        usb_seen = false;
        usb_gone_ms = now;
        last_pct = -1;
        due_ms = now;
    }
    bool settling =
        usb_gone_ms >= 0 && now - usb_gone_ms < CONFIG_IVYMOUSE_BATT_SETTLE_S * 1000LL;

    /* 2) Wait for the mouse to lie still (but not forever). */
    uint32_t still_ms = k_uptime_get_32() - zmk_split_esb_peripheral_last_motion_ms();
    bool waited_too_long = now - due_ms > CONFIG_IVYMOUSE_BATT_MAX_WAIT_S * 1000LL;
    if (still_ms < CONFIG_IVYMOUSE_BATT_IDLE_MS && !waited_too_long) {
        k_work_reschedule_for_queue(&batt_q, &sample_work, RECHECK_STILL);
        return;
    }

    /* 3) Measure; start over if the mouse moved meanwhile. */
    uint32_t motion_before = zmk_split_esb_peripheral_last_motion_ms();
    int spread = 0;
    int mv = read_mv(&spread);
    if (mv < 0) {
        LOG_WRN("battery read failed: %d", mv);
        schedule_next();
        return;
    }
    if (zmk_split_esb_peripheral_last_motion_ms() != motion_before && !waited_too_long) {
        k_work_reschedule_for_queue(&batt_q, &sample_work, RECHECK_STILL);
        return;
    }

    uint8_t pct = mv_to_pct(mv);
    if (last_pct < 0 || provisional || settling) {
        /* first reading, or the voltage is still settling after charging */
        last_pct = pct;
    } else if (pct < last_pct) {
        /* On battery the level only goes down: ignore small rises. */
        last_pct = pct;
    }
    provisional = settling;
    LOG_INF("battery %d mV (spread %d mV) -> %u%%, level %d%%%s", mv, spread, pct, last_pct,
            settling ? " (settling after charge)" : "");
    debug_send(mv, pct, spread, false);
    report_now();

    if (settling) {
        /* measure again once the voltage has settled */
        int64_t left_ms = CONFIG_IVYMOUSE_BATT_SETTLE_S * 1000LL - (now - usb_gone_ms);
        due_ms = now + left_ms;
        k_work_reschedule_for_queue(&batt_q, &sample_work, K_MSEC(left_ms + 1));
        return;
    }
    schedule_next();
}

static int ivymouse_batt_init(void) {
    if (!device_is_ready(battery)) {
        LOG_ERR("battery sensor not ready");
        return -ENODEV;
    }
    k_work_queue_init(&batt_q);
    k_work_queue_start(&batt_q, batt_stack, K_THREAD_STACK_SIZEOF(batt_stack),
                       K_LOWEST_APPLICATION_THREAD_PRIO, NULL);
    k_thread_name_set(&batt_q.thread, "batt");
    k_work_init_delayable(&sample_work, sample_work_cb);
    k_work_init_delayable(&keep_work, keep_work_cb);
    vbus_last = usb_power();
    k_timer_start(&vbus_timer, K_SECONDS(1), K_SECONDS(1));
    /* Let the radio link come up before the first report */
    due_ms = k_uptime_get() + CONFIG_IVYMOUSE_BATT_BOOT_DELAY_MS;
    k_work_reschedule_for_queue(&batt_q, &sample_work, K_MSEC(CONFIG_IVYMOUSE_BATT_BOOT_DELAY_MS));
    return 0;
}

SYS_INIT(ivymouse_batt_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
