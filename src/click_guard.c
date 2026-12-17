/*
 * Click guard: no stuck or lost clicks when the radio drops packets.
 *
 * Mouse:  sends its own list of pressed keys (a "state" message, see
 *         click_guard.h) at once on every press/release, then every
 *         CONFIG_IVYMOUSE_CLICK_GUARD_KEEPALIVE_MS while a button is held and
 *         every 250 ms otherwise. Once a second it also sends its radio
 *         numbers (packets ok / given up / resends / slowest packet).
 *
 * Dongle: - state messages are applied in order with the key events, so a
 *           lost press or release is repaired by the next state message;
 *         - if buttons are down and nothing at all has been heard from the
 *           mouse for CONFIG_IVYMOUSE_CLICK_GUARD_TIMEOUT_MS, release them in
 *           the HID report; if the mouse then says the button is still
 *           held, press it again (link came back during a long hold).
 *         A dongle paired with an older mouse never sees a state message
 *         and never interferes.
 *
 * With CONFIG_IVYMOUSE_LINK_STATS the dongle prints link numbers once a
 * second on the USB serial port.
 *
 * SPDX-License-Identifier: MIT
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/input/input.h>
#include <zephyr/logging/log.h>
#include <zephyr/linker/section_tags.h>

#include <zmk/event_manager.h>
#include <zmk/events/position_state_changed.h>

#include "click_guard.h"

LOG_MODULE_REGISTER(ivymouse_click_guard, CONFIG_ZMK_LOG_LEVEL);

#if !IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
/* =============================== mouse ================================ */

/* modules/split_esb/esb/peripheral.c and app_esb.c */
int zmk_split_esb_peripheral_send_input(uint16_t code, int32_t value);
int zmk_split_esb_peripheral_send_input_retry(uint16_t code, int32_t value, int max_retry);
bool zmk_split_esb_tx_failing(void);
uint32_t zmk_split_esb_tx_failing_ms(void);
uint32_t zmk_split_esb_peripheral_last_motion_ms(void);
#if IS_ENABLED(CONFIG_PAW3395_LL_SENSOR_STATS)
#include "paw3395_ll_stats.h"
#endif
#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC)
#include "usb_sync.h"
#endif
void zmk_split_esb_take_stats(uint32_t *ok, uint32_t *failed, uint32_t *resends,
                              uint32_t *max_us);

/* With frequency hopping the dongle uses this heartbeat to notice that the
 * mouse has moved to another channel, so keep it frequent. */
#if IS_ENABLED(CONFIG_IVYMOUSE_ESB_FH)
#define IDLE_STATE_PERIOD_MS 20
#else
#define IDLE_STATE_PERIOD_MS 250
#endif

static uint32_t pressed_mask;
static uint8_t state_seq;

/* Changes on every start of the mouse (RAM not cleared on reset; random
 * after power-up), never 0. Lets the dongle notice a restart even when it
 * took less than its 250 ms resync time. */
static __noinit uint8_t boot_id;
static uint8_t session;

static uint32_t state_value(void) {
    return (IVYMOUSE_LINK_STATE_MARK << 24) | ((uint32_t)state_seq << 16) |
           ((uint32_t)session << 8) | (pressed_mask & 0xFF);
}

/* Runs in a cooperative thread (key work queue or system work queue), so
 * the mask read and the queueing cannot be split by another key event. */
static void send_state(void) {
    zmk_split_esb_peripheral_send_input(IVYMOUSE_LINK_CODE_STATE, (int32_t)state_value());
}

/* First state after start: with retries, so it reaches the dongle before
 * the first motion (motion waits behind a message that has retries). */
static void hello_cb(struct k_work *work) {
    zmk_split_esb_peripheral_send_input_retry(IVYMOUSE_LINK_CODE_STATE, (int32_t)state_value(), 3);
}
static K_WORK_DELAYABLE_DEFINE(hello_work, hello_cb);

static void state_cb(struct k_work *work) {
    /* New seq on every heartbeat: otherwise all heartbeats are byte-for-byte
     * the same, and USB frame sync (which tells packets apart by their CRC)
     * could not use them to stay locked while the mouse lies still. */
    state_seq++;
    send_state();
    uint32_t next_ms = pressed_mask ? CONFIG_IVYMOUSE_CLICK_GUARD_KEEPALIVE_MS
                                    : IDLE_STATE_PERIOD_MS;
#if IS_ENABLED(CONFIG_IVYMOUSE_ESB_FH)
    /* Packets are failing (e.g. the mouse just changed channel): send the
     * heartbeat every few ms so the channels are swept quickly even when
     * the hand is still. Motion is never held back by this. */
    if (zmk_split_esb_tx_failing()) {
        next_ms = CONFIG_IVYMOUSE_ESB_FH_PROBE_MS;
    }
#endif
    /* Dongle gone for a while (unplugged, PC off) and the mouse lies still:
     * probe less often to save the battery. Moving the mouse sends motion,
     * which probes on its own, so reconnecting while in use stays fast. */
    uint32_t failing_ms = zmk_split_esb_tx_failing_ms();
    bool still = k_uptime_get_32() - zmk_split_esb_peripheral_last_motion_ms() >
                 CONFIG_IVYMOUSE_ESB_BACKOFF_AFTER_MS;
    if (still && failing_ms > CONFIG_IVYMOUSE_ESB_SLOW_PROBE_AFTER_MS) {
        next_ms = CONFIG_IVYMOUSE_ESB_SLOW_PROBE_MS;
    } else if (still && failing_ms > CONFIG_IVYMOUSE_ESB_BACKOFF_AFTER_MS) {
        next_ms = MAX(next_ms, IDLE_STATE_PERIOD_MS);
    }
    k_work_reschedule(k_work_delayable_from_work(work), K_MSEC(next_ms));
}
static K_WORK_DELAYABLE_DEFINE(state_work, state_cb);

#if IS_ENABLED(CONFIG_IVYMOUSE_MOUSE_LINK_STATS)
static uint8_t sat8(uint32_t v) { return v > 255 ? 255 : (uint8_t)v; }

static void stats_cb(struct k_work *work) {
    uint32_t ok, failed, resends, max_us;

    zmk_split_esb_take_stats(&ok, &failed, &resends, &max_us);
    if (ok || failed) {
        uint32_t v = ((uint32_t)sat8(ok / 8) << 24) | ((uint32_t)sat8(failed) << 16) |
                     ((uint32_t)sat8(resends / 4) << 8) | sat8((max_us + 999) / 1000);
        zmk_split_esb_peripheral_send_input(IVYMOUSE_LINK_CODE_STATS, (int32_t)v);
    }
#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC)
    struct ivymouse_usb_sync_stats sy;
    ivymouse_usb_sync_take_stats(&sy);
    {
        int32_t ppm10 = CLAMP(sy.ppm / 10, -128, 127);
        uint32_t avg = sy.accepted ? sy.abs_err_sum / sy.accepted : 0;
        uint32_t v = ((uint32_t)sy.locked << 31) | ((uint32_t)MIN(sy.accepted / 8, 127) << 24) |
                     ((uint32_t)sat8(sy.rejected) << 16) | ((uint32_t)sat8(avg) << 8) |
                     (uint8_t)(int8_t)ppm10;
        zmk_split_esb_peripheral_send_input(IVYMOUSE_LINK_CODE_SYNC, (int32_t)v);
    }
#endif
#if IS_ENABLED(CONFIG_PAW3395_LL_SENSOR_STATS)
    struct paw3395_ll_stats ss;
    paw3395_ll_take_stats(&ss);
    if (ss.reads) {
        uint32_t s1 = ((uint32_t)sat8(ss.reads / 8) << 24) |
                      ((uint32_t)sat8(ss.motion_reads / 8) << 16) |
                      ((uint32_t)sat8((ss.max_interval_us + 49) / 50) << 8) |
                      sat8((ss.max_read_us + 1) / 2);
        uint32_t s2 = ((uint32_t)sat8(ss.squal_n ? ss.squal_sum / ss.squal_n : 0) << 24) |
                      ((uint32_t)sat8(ss.squal_n ? ss.squal_min : 0) << 16) |
                      ((uint32_t)sat8(ss.lift_reads) << 8) | sat8(ss.errors);
        zmk_split_esb_peripheral_send_input(IVYMOUSE_LINK_CODE_SENS1, (int32_t)s1);
        zmk_split_esb_peripheral_send_input(IVYMOUSE_LINK_CODE_SENS2, (int32_t)s2);
    }
#endif
    k_work_reschedule(k_work_delayable_from_work(work), K_SECONDS(1));
}
static K_WORK_DELAYABLE_DEFINE(stats_work, stats_cb);
#endif

static int guard_listener(const zmk_event_t *eh) {
    const struct zmk_position_state_changed *ev = as_zmk_position_state_changed(eh);

    if (ev == NULL || ev->position >= 8) {
        return ZMK_EV_EVENT_BUBBLE;
    }
    if (ev->state) {
        pressed_mask |= BIT(ev->position);
    } else {
        pressed_mask &= ~BIT(ev->position);
    }
    state_seq++;
    send_state();
    k_work_reschedule(&state_work, K_MSEC(CONFIG_IVYMOUSE_CLICK_GUARD_KEEPALIVE_MS));
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(ivymouse_click_guard, guard_listener);
ZMK_SUBSCRIPTION(ivymouse_click_guard, zmk_position_state_changed);

static int guard_init(void) {
    boot_id++;
    if (boot_id == 0) {
        boot_id = 1;
    }
    session = boot_id;
    k_work_reschedule(&hello_work, K_MSEC(10));
    k_work_reschedule(&state_work, K_MSEC(2000));
#if IS_ENABLED(CONFIG_IVYMOUSE_MOUSE_LINK_STATS)
    k_work_reschedule(&stats_work, K_MSEC(2500));
#endif
    return 0;
}
SYS_INIT(guard_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

#else
/* =============================== dongle =============================== */

#include <zmk/hid.h>
#include <zmk/endpoints.h>
#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC)
#include "usb_sync.h"
#endif
#if IS_ENABLED(CONFIG_IVYMOUSE_COMPACT_POS)
#include <zmk/pointing/input_split.h>
#include "fast_pos.h"
#endif

#define CHECK_PERIOD_MS 25

static atomic_t armed;
static atomic_t last_heard_ms;
static atomic_t guard_releases;
static atomic_t guard_released_bits; /* HID buttons the guard let go of */
static atomic_t state_repairs;
static atomic_t guard_represses;

/* modules/split_esb/esb/central.c */
bool zmk_split_esb_central_key_down(uint8_t position);
void zmk_split_esb_central_set_key(uint8_t source, uint8_t position, bool pressed);

/* Key position -> HID button, as in config/ivymouse.keymap:
 * <&mkp LCLK &mkp RCLK &mkp MB4 &mkp MB5 &mkp MCLK> */
static const zmk_mouse_button_flags_t pos_to_hid[] = {BIT(0), BIT(1), BIT(3), BIT(4), BIT(2)};

#if IS_ENABLED(CONFIG_IVYMOUSE_LINK_STATS)
static struct {
    uint32_t motion, keepalive, gaps_over_5ms, max_gap_us;
    uint32_t prev_cyc;
    bool have_prev;
} stats;
static struct k_spinlock stats_lock;
#endif

void ivymouse_click_guard_heard(bool keepalive) {
    atomic_set(&last_heard_ms, (atomic_val_t)k_uptime_get_32());
    if (keepalive) {
        atomic_set(&armed, 1);
    }

#if IS_ENABLED(CONFIG_IVYMOUSE_LINK_STATS)
    k_spinlock_key_t key = k_spin_lock(&stats_lock);
    uint32_t now = k_cycle_get_32();

    if (keepalive) {
        stats.keepalive++;
    } else {
        stats.motion++;
        if (stats.have_prev) {
            uint32_t gap = k_cyc_to_us_floor32(now - stats.prev_cyc);
            /* gaps over 1 s are the user pausing, not the link */
            if (gap < 1000000U) {
                if (gap > stats.max_gap_us) {
                    stats.max_gap_us = gap;
                }
                if (gap > 5000U) {
                    stats.gaps_over_5ms++;
                }
            }
        }
        stats.prev_cyc = now;
        stats.have_prev = true;
    }
    k_spin_unlock(&stats_lock, key);
#endif
}

static void position_resync(void);

/* Mouse's list of pressed keys. Called from central.c's RX work, in order
 * with the key events, so it can never undo a newer press/release.
 * Bits 8-15 = the mouse's session (0 = older mouse firmware without it). */
static void apply_state(uint32_t value) {
    static uint8_t last_session;
    uint32_t mask = value & 0xFF;
    uint8_t session = (value >> 8) & 0xFF;

    ivymouse_click_guard_heard(true);

    if (session != 0 && session != last_session) {
        if (last_session != 0) {
            LOG_INF("mouse restarted: taking its position as the new start");
            position_resync();
        }
        last_session = session;
    }

    for (uint8_t pos = 0; pos < ARRAY_SIZE(pos_to_hid); pos++) {
        bool want = mask & BIT(pos);
        bool have = zmk_split_esb_central_key_down(pos);
        zmk_mouse_button_flags_t hid = pos_to_hid[pos];

        if (want != have) {
            LOG_WRN("state repair: key %u %s (lost on the radio)", pos,
                    want ? "press" : "release");
            atomic_clear_bit(&guard_released_bits, __builtin_ctz(hid));
            zmk_split_esb_central_set_key(0, pos, want);
            atomic_inc(&state_repairs);
        } else if (want && atomic_test_and_clear_bit(&guard_released_bits, __builtin_ctz(hid))) {
            /* The guard let go during a gap, but the user is still holding. */
            LOG_WRN("button 0x%02x still held after a gap: pressing again", hid);
            zmk_hid_mouse_buttons_press(hid);
            zmk_endpoint_send_mouse_report();
            atomic_inc(&guard_represses);
        } else if (!want) {
            atomic_clear_bit(&guard_released_bits, __builtin_ctz(hid));
        }
    }
}

#if IS_ENABLED(CONFIG_IVYMOUSE_LINK_STATS)
static atomic_t mouse_stats = ATOMIC_INIT(0);
static atomic_t mouse_stats_fresh = ATOMIC_INIT(0);
#endif

void ivymouse_click_guard_mouse_stats(uint32_t value) {
#if IS_ENABLED(CONFIG_IVYMOUSE_LINK_STATS)
    atomic_set(&mouse_stats, (atomic_val_t)value);
    atomic_set(&mouse_stats_fresh, 1);
#else
    ARG_UNUSED(value);
#endif
}

#if IS_ENABLED(CONFIG_IVYMOUSE_LINK_STATS)
static atomic_t sens1, sens2;
static atomic_t sens_fresh = ATOMIC_INIT(0);
#endif

void ivymouse_click_guard_sensor_stats(int which, uint32_t value) {
#if IS_ENABLED(CONFIG_IVYMOUSE_LINK_STATS)
    atomic_set(which == 1 ? &sens1 : &sens2, (atomic_val_t)value);
    if (which == 2) {
        atomic_set(&sens_fresh, 1);
    }
#else
    ARG_UNUSED(which);
    ARG_UNUSED(value);
#endif
}

#if IS_ENABLED(CONFIG_IVYMOUSE_LINK_STATS)
static atomic_t mouse_sync;
static atomic_t mouse_sync_fresh = ATOMIC_INIT(0);
#endif

void ivymouse_click_guard_state(uint32_t value) {
    /* Only reached if the event got past central.c (should not happen). */
    if ((value >> 24) == IVYMOUSE_LINK_STATE_MARK) {
        ivymouse_click_guard_heard(true);
    }
}

#if IS_ENABLED(CONFIG_IVYMOUSE_DONGLE_SUM_MOTION)
/*
 * Motion summing. Motion packets are added up here (radio RX work) instead
 * of being queued one by one. At most one "take it" marker sits in the input
 * queue; when the input thread reaches it, the xy-unpack processor takes the
 * whole sum and ZMK sends one report, waiting for the PC's next poll. All
 * motion that arrives during that wait goes into the next report, so the
 * dongle can never fall behind, whatever rate the mouse sends at.
 */
static struct k_spinlock sum_lock;
static int32_t sum_dx, sum_dy;
static uint32_t sum_packets; /* motion packets in the current sum */
static uint32_t sum_reports, sum_multi; /* debug: reports, reports with 2+ */
#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC)
/* debug: when each report was built, from the start of its packet's frame */
static uint32_t age_n, age_sum, age_max, age_late;
static uint32_t arr_sum, arr_min = UINT32_MAX, arr_max;
#endif
static bool sum_marker_queued;
static uint32_t sum_marker_ms;

/* If the input queue was full, the marker was dropped and nothing would ever
 * take the sum again (frozen cursor). A marker not taken within this time is
 * sent again; a spare marker finds an empty sum and does nothing. */
#define SUM_MARKER_STALE_MS 20

bool ivymouse_sum_take(int32_t *dx, int32_t *dy) {
    k_spinlock_key_t key = k_spin_lock(&sum_lock);
    *dx = sum_dx;
    *dy = sum_dy;
    if (sum_packets > 0) {
        sum_reports++;
        if (sum_packets > 1) {
            sum_multi++;
        }
#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC)
        uint32_t arr;
        uint32_t age = zmk_split_esb_sync_age_us(&arr);
        if (age < 5000) {
            age_n++;
            arr_sum += arr;
            arr_min = MIN(arr_min, arr);
            arr_max = MAX(arr_max, arr);
            age_sum += age;
            age_max = MAX(age_max, age);
            if (age > 1000) {
                age_late++;
            }
        }
#endif
    }
    sum_packets = 0;
    sum_dx = sum_dy = 0;
    sum_marker_queued = false;
    k_spin_unlock(&sum_lock, key);
    return *dx != 0 || *dy != 0;
}

/* Returns true when the event must be dropped (already summed). */
static bool sum_motion(uint16_t *code, int32_t *value) {
    uint32_t v = (uint32_t)*value;
    bool forward_marker;

    k_spinlock_key_t key = k_spin_lock(&sum_lock);
    sum_dx += (int16_t)(v & 0xFFFF);
    sum_dy += (int16_t)(v >> 16);
    sum_packets++;
    uint32_t now = k_uptime_get_32();
    forward_marker = !sum_marker_queued || now - sum_marker_ms > SUM_MARKER_STALE_MS;
    if (forward_marker) {
        sum_marker_ms = now;
    }
    sum_marker_queued = true;
    k_spin_unlock(&sum_lock, key);

    if (!forward_marker) {
        return true;
    }
    *code = IVYMOUSE_LINK_CODE_SUM;
    *value = 0;
    return false;
}
#else
bool ivymouse_sum_take(int32_t *dx, int32_t *dy) {
    *dx = *dy = 0;
    return false;
}
#endif

/*
 * Mouse running position -> delta. A resent packet (its ACK was lost) has
 * the same position and adds nothing. After a link gap (no heartbeat for
 * POS_RESYNC_MS, e.g. the mouse rebooted) the first position is only taken
 * as the new reference.
 */
#define POS_RESYNC_MS 250
static uint16_t rx_pos_x, rx_pos_y;
static bool rx_pos_valid;
/* Positions come from the work queue (split envelope) and from the radio
 * interrupt (compact packet, src/fast_pos.h). */
static struct k_spinlock pos_lock;

/* Next position from the mouse is only taken as the new reference. */
static void position_resync(void) { rx_pos_valid = false; }

static bool position_rx(uint16_t *code, int32_t *value) {
    uint32_t v = (uint32_t)*value;
    uint16_t nx = v & 0xFFFF, ny = v >> 16;
    uint32_t now = k_uptime_get_32();
    k_spinlock_key_t pkey = k_spin_lock(&pos_lock);
    bool resync = !rx_pos_valid ||
                  now - (uint32_t)atomic_get(&last_heard_ms) > POS_RESYNC_MS;
    int16_t dx = resync ? 0 : (int16_t)(uint16_t)(nx - rx_pos_x);
    int16_t dy = resync ? 0 : (int16_t)(uint16_t)(ny - rx_pos_y);

    rx_pos_x = nx;
    rx_pos_y = ny;
    rx_pos_valid = true;
    k_spin_unlock(&pos_lock, pkey);

    if (dx == 0 && dy == 0) {
        ivymouse_click_guard_heard(true); /* resend or resync: link is alive */
        return true;
    }

    *code = INPUT_REL_MISC;
    *value = (int32_t)(((uint32_t)(uint16_t)dy << 16) | (uint16_t)dx);
#if IS_ENABLED(CONFIG_IVYMOUSE_DONGLE_SUM_MOTION)
    ivymouse_click_guard_heard(false);
    return sum_motion(code, value);
#else
    return false; /* xy-unpack takes it from here (and counts it) */
#endif
}

#if IS_ENABLED(CONFIG_IVYMOUSE_COMPACT_POS)
/* Compact motion packet, straight from the ESB event interrupt. */
void ivymouse_fast_pos_rx(const uint8_t *data) {
    uint16_t code = IVYMOUSE_LINK_CODE_POS;
    int32_t value = (int32_t)((uint32_t)(data[2] | (data[3] << 8)) |
                              ((uint32_t)(data[4] | (data[5] << 8)) << 16));

    if (!position_rx(&code, &value)) {
        /* The sum marker: xy-unpack on the input thread takes the sum and
         * ZMK sends the report. K_NO_WAIT inside, fine in an interrupt. */
        zmk_input_split_report_peripheral_event(data[1], INPUT_EV_REL, code, value, true);
    }
}
#endif

/* Hook called by central.c for every input event from the mouse. */
bool ivymouse_link_rx(uint16_t *code, int32_t *value) {
    if (*code == IVYMOUSE_LINK_CODE_STATE &&
        ((uint32_t)*value >> 24) == IVYMOUSE_LINK_STATE_MARK) {
        apply_state((uint32_t)*value);
        return true;
    }
    if (*code == IVYMOUSE_LINK_CODE_STATS) {
        ivymouse_click_guard_heard(true);
        ivymouse_click_guard_mouse_stats((uint32_t)*value);
        return true;
    }
    if (*code == IVYMOUSE_LINK_CODE_SENS1 || *code == IVYMOUSE_LINK_CODE_SENS2) {
        ivymouse_click_guard_heard(true);
        ivymouse_click_guard_sensor_stats(*code == IVYMOUSE_LINK_CODE_SENS1 ? 1 : 2,
                                        (uint32_t)*value);
        return true;
    }
    if (*code == IVYMOUSE_LINK_CODE_SYNC) {
        ivymouse_click_guard_heard(true);
#if IS_ENABLED(CONFIG_IVYMOUSE_LINK_STATS)
        atomic_set(&mouse_sync, (atomic_val_t)*value);
        atomic_set(&mouse_sync_fresh, 1);
#endif
        return true;
    }
    if (*code == IVYMOUSE_LINK_CODE_DPI) {
        ivymouse_click_guard_heard(true);
#if IS_ENABLED(CONFIG_IVYMOUSE_CONFIG_IFACE)
        ivymouse_config_mouse_dpi((uint32_t)*value);
#endif
#if IS_ENABLED(CONFIG_IVYMOUSE_LINK_STATS)
        LOG_INF("mouse CPI: %d", *value);
#endif
        return true;
    }
    if (*code == IVYMOUSE_LINK_CODE_BATT) {
        ivymouse_click_guard_heard(true);
#if IS_ENABLED(CONFIG_IVYMOUSE_LINK_STATS)
        uint32_t b = (uint32_t)*value;
        if (b >> 31) {
            LOG_INF("mouse battery: on USB power (charging), not measured");
        } else {
            LOG_INF("mouse battery: %u mV -> %u%% (readings spread %u mV)", b & 0xFFFF,
                    (b >> 16) & 0xFF, (b >> 24) & 0x7F);
        }
#endif
        return true;
    }
    if (*code == IVYMOUSE_LINK_CODE_POS) {
        return position_rx(code, value);
    }
#if IS_ENABLED(CONFIG_IVYMOUSE_DONGLE_SUM_MOTION)
    if (*code == INPUT_REL_MISC && *value != 0) {
        ivymouse_click_guard_heard(false);
        return sum_motion(code, value);
    }
#endif
    return false;
}

/* Button presses and releases from the mouse also count as "heard". */
static int guard_listener(const zmk_event_t *eh) {
    const struct zmk_position_state_changed *ev = as_zmk_position_state_changed(eh);

    if (ev != NULL && ev->source != ZMK_POSITION_STATE_CHANGE_SOURCE_LOCAL) {
        atomic_set(&last_heard_ms, (atomic_val_t)k_uptime_get_32());
    }
    return ZMK_EV_EVENT_BUBBLE;
}
ZMK_LISTENER(ivymouse_click_guard, guard_listener);
ZMK_SUBSCRIPTION(ivymouse_click_guard, zmk_position_state_changed);

static void check_cb(struct k_work *work) {
    if (atomic_get(&armed)) {
        uint32_t age = k_uptime_get_32() - (uint32_t)atomic_get(&last_heard_ms);
        zmk_mouse_button_flags_t held = zmk_hid_get_mouse_report()->body.buttons;

        if (held && age > CONFIG_IVYMOUSE_CLICK_GUARD_TIMEOUT_MS) {
            LOG_WRN("mouse silent %u ms with buttons 0x%02x held: releasing", age, held);
            zmk_hid_mouse_buttons_release(held);
            zmk_endpoint_send_mouse_report();
            atomic_or(&guard_released_bits, held);
            atomic_inc(&guard_releases);
        }
    }
    k_work_reschedule(k_work_delayable_from_work(work), K_MSEC(CHECK_PERIOD_MS));
}
static K_WORK_DELAYABLE_DEFINE(check_work, check_cb);

#if IS_ENABLED(CONFIG_IVYMOUSE_LINK_STATS)
static void stats_cb(struct k_work *work) {
    k_spinlock_key_t key = k_spin_lock(&stats_lock);
    uint32_t motion = stats.motion, keepalive = stats.keepalive;
    uint32_t gaps = stats.gaps_over_5ms, max_gap = stats.max_gap_us;

    stats.motion = stats.keepalive = stats.gaps_over_5ms = stats.max_gap_us = 0;
    k_spin_unlock(&stats_lock, key);

    if (motion || keepalive) {
        LOG_INF("link: %u motion/s, %u keepalive/s, longest gap %u us, gaps>5ms %u, "
                "guard releases %u, re-presses %u, state repairs %u",
                motion, keepalive, max_gap, gaps, (uint32_t)atomic_get(&guard_releases),
                (uint32_t)atomic_get(&guard_represses), (uint32_t)atomic_get(&state_repairs));
    }
    if (atomic_cas(&mouse_stats_fresh, 1, 0)) {
        uint32_t v = (uint32_t)atomic_get(&mouse_stats);
        LOG_INF("mouse radio: ~%u packets ok, %u given up, ~%u resends, slowest %u ms",
                (v >> 24) * 8, (v >> 16) & 0xFF, ((v >> 8) & 0xFF) * 4, v & 0xFF);
    }
#if IS_ENABLED(CONFIG_IVYMOUSE_DONGLE_SUM_MOTION)
    {
        k_spinlock_key_t skey = k_spin_lock(&sum_lock);
        uint32_t reports = sum_reports, multi = sum_multi;

        sum_reports = sum_multi = 0;
        k_spin_unlock(&sum_lock, skey);
        if (reports) {
            LOG_INF("usb: %u motion reports/s, %u carried 2+ mouse packets (doubled)",
                    reports, multi);
        }
    }
#endif
#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC)
    {
        struct zmk_split_esb_sync_stats ds;
        uint32_t sent, no_sof;

        zmk_split_esb_take_sync_stats(&ds);
        sent = ds.sent;
        no_sof = ds.no_sof;
#if IS_ENABLED(CONFIG_IVYMOUSE_DONGLE_SUM_MOTION)
        {
            k_spinlock_key_t akey = k_spin_lock(&sum_lock);
            uint32_t an = age_n, asum = age_sum, amax = age_max, alate = age_late;
            uint32_t rsum = arr_sum, rmin = arr_min, rmax = arr_max;

            age_n = age_sum = age_max = age_late = 0;
            arr_sum = arr_max = 0;
            arr_min = UINT32_MAX;
            k_spin_unlock(&sum_lock, akey);
            if (an) {
                LOG_INF("usb timing: motion arrives %u..%u us (avg %u) into the USB frame; "
                        "report built avg %u max %u us after frame start, %u too late (>1000)",
                        rmin, rmax, rsum / an, asum / an, amax, alate);
            }
        }
#endif
        if (atomic_cas(&mouse_sync_fresh, 1, 0)) {
            uint32_t v = (uint32_t)atomic_get(&mouse_sync);

            LOG_INF("usb sync: %s, ~%u good samples/s, avg error %u us, rejected %u, "
                    "clock %d ppm (dongle sent %u phase replies, %u without USB frames)",
                    (v >> 31) ? "LOCKED" : "searching", ((v >> 24) & 0x7F) * 8,
                    (v >> 8) & 0xFF, (v >> 16) & 0xFF, (int)(int8_t)(v & 0xFF) * 10, sent,
                    no_sof);
        }
    }
#endif
    if (atomic_cas(&sens_fresh, 1, 0)) {
        uint32_t a = (uint32_t)atomic_get(&sens1), b = (uint32_t)atomic_get(&sens2);
        LOG_INF("mouse sensor: ~%u reads/s, ~%u with motion, longest spacing %u us, "
                "slowest read %u us, SQUAL avg %u min %u, lift %u, errors %u",
                (a >> 24) * 8, ((a >> 16) & 0xFF) * 8, ((a >> 8) & 0xFF) * 50, (a & 0xFF) * 2,
                b >> 24, (b >> 16) & 0xFF, (b >> 8) & 0xFF, b & 0xFF);
    }
    k_work_reschedule(k_work_delayable_from_work(work), K_SECONDS(1));
}
static K_WORK_DELAYABLE_DEFINE(stats_work, stats_cb);
#endif

static int guard_init(void) {
    k_work_reschedule(&check_work, K_MSEC(CHECK_PERIOD_MS));
#if IS_ENABLED(CONFIG_IVYMOUSE_LINK_STATS)
    k_work_reschedule(&stats_work, K_SECONDS(1));
#endif
    return 0;
}
SYS_INIT(guard_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

#endif
