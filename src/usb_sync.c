/*
 * Mouse side of the USB frame sync (see usb_sync.h).
 *
 * Without it the sensor is read every 900 us against the PC's 1000 us USB
 * poll: every ~20 ms two reads land in one USB report (a doubled report)
 * and now and then a report gets none. With it the mouse reads exactly once
 * per USB frame, always at the same place in the frame.
 *
 * The read times form a grid: slot k = anchor + k * period, kept in kernel
 * ticks << 16 (sub-tick precision). For every packet the dongle measures,
 *
 *     error = phase_at_dongle - (t_tx - grid slot before t_tx) - TARGET
 *
 * i.e. where the grid sits in the PC's frame (plus the radio air time),
 * minus where we want it. Any packet works, motion or heartbeat, because
 * the time from the grid slot to the packet's send time is subtracted.
 * The error moves the grid (phase) and slowly trims the period (the mouse
 * clock and the PC's frame clock differ by tens to hundreds of ppm).
 *
 * Everything runs in interrupts (ESB event, sensor GPIO): one spinlock.
 *
 * SPDX-License-Identifier: MIT
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#include "usb_sync.h"

#define TPS ((int64_t)CONFIG_SYS_CLOCK_TICKS_PER_SEC)
/* One USB frame (1000 us) in ticks << 16 */
#define PERIOD_NOM_Q ((TPS << 16) / 1000)
/* Keep the period within +-0.2 % of 1 ms */
#define PERIOD_MAX_DEV_Q (PERIOD_NOM_Q / 500)

#define TARGET_US CONFIG_IVYMOUSE_USB_SYNC_TARGET_US
/* Errors larger than this while locked are a late packet, not drift. */
#define OUTLIER_US 200
/* This many outliers in a row: the grid really is off, search again. */
#define OUTLIER_RELOCK 16
/* Samples within LOCK_US in a row before the grid counts as locked. */
#define LOCK_US 100
#define LOCK_RUN 4
/* No usable sample for this long: not locked any more. */
#define STALE_MS 1000

static struct k_spinlock lock;
static int64_t anchor_q; /* a grid slot, ticks << 16 */
static int64_t period_q = PERIOD_NOM_Q;
static bool locked;
static uint8_t good_run, bad_run;
static int64_t last_sample_ticks;
static bool have_sample;

static struct ivymouse_usb_sync_stats st;

static int64_t us_to_q(int32_t us) { return ((int64_t)us * (TPS << 16)) / 1000000; }
static int32_t q_to_us(int64_t q) { return (int32_t)((q * 1000000) / (TPS << 16)); }

/* Grid slot at or before t_q. */
static int64_t slot_floor_q(int64_t t_q) {
    int64_t d = t_q - anchor_q;
    int64_t n = d / period_q;

    if (d % period_q < 0) {
        n--;
    }
    return anchor_q + n * period_q;
}

static bool stale(int64_t now) {
    return !have_sample || now - last_sample_ticks > (TPS * STALE_MS) / 1000;
}

void ivymouse_usb_sync_feedback(int64_t t_tx_ticks, uint16_t phase_us) {
    k_spinlock_key_t key = k_spin_lock(&lock);
    int64_t now = k_uptime_ticks();
    int64_t t_q = t_tx_ticks << 16;
    int32_t x_us = q_to_us(t_q - slot_floor_q(t_q));
    int32_t e = ((int32_t)phase_us - x_us - TARGET_US) % 1000;

    /* error into [-500, 500) us */
    if (e < -500) {
        e += 1000;
    } else if (e >= 500) {
        e -= 1000;
    }

    if (locked && stale(now)) {
        locked = false;
        good_run = 0;
    }

    if (!locked) {
        /* Searching: jump the grid straight to where it should be. The
         * grid is an abstract lattice, so the next sample (even of a
         * packet sent before this jump) is measured against the new grid. */
        anchor_q -= us_to_q(e);
        bad_run = 0;
        if (e > -LOCK_US && e < LOCK_US) {
            if (++good_run >= LOCK_RUN) {
                locked = true;
            }
        } else {
            good_run = 0;
        }
    } else if (e > OUTLIER_US || e < -OUTLIER_US) {
        /* A packet that was held up (busy radio, interference). */
        st.rejected++;
        if (++bad_run >= OUTLIER_RELOCK) {
            locked = false;
            good_run = 0;
        }
    } else {
        int64_t e_q = us_to_q(e);

        bad_run = 0;
        /* Phase: a quarter of the error per sample filters the 1-tick
         * (30 us) timestamp steps. Period: slow integral trim. */
        anchor_q -= e_q / 4;
        period_q -= e_q / 256;
        period_q = CLAMP(period_q, PERIOD_NOM_Q - PERIOD_MAX_DEV_Q,
                         PERIOD_NOM_Q + PERIOD_MAX_DEV_Q);
        st.accepted++;
        st.abs_err_sum += (uint32_t)(e < 0 ? -e : e);
    }

    /* Keep the anchor near "now" so the numbers stay small. */
    anchor_q = slot_floor_q(now << 16);
    last_sample_ticks = now;
    have_sample = true;
    k_spin_unlock(&lock, key);
}

bool ivymouse_usb_sync_slot_floor(int64_t t_ticks, int64_t *slot_ticks) {
    k_spinlock_key_t key = k_spin_lock(&lock);
    bool ok = locked && !stale(k_uptime_ticks());

    if (ok) {
        *slot_ticks = slot_floor_q(t_ticks << 16) >> 16;
    }
    k_spin_unlock(&lock, key);
    return ok;
}

bool ivymouse_usb_sync_slot_after(int64_t t_ticks, int64_t *slot_ticks) {
    k_spinlock_key_t key = k_spin_lock(&lock);
    bool ok = locked && !stale(k_uptime_ticks());

    if (ok) {
        int64_t t_q = t_ticks << 16;
        int64_t s = slot_floor_q(t_q);

        if (s < t_q) {
            s += period_q;
        }
        anchor_q = s;
        *slot_ticks = (s + 0xFFFF) >> 16;
    }
    k_spin_unlock(&lock, key);
    return ok;
}

void ivymouse_usb_sync_take_stats(struct ivymouse_usb_sync_stats *out) {
    k_spinlock_key_t key = k_spin_lock(&lock);

    *out = st;
    out->locked = locked && !stale(k_uptime_ticks());
    out->ppm = (int32_t)(((period_q - PERIOD_NOM_Q) * 1000000) / PERIOD_NOM_Q);
    st = (struct ivymouse_usb_sync_stats){0};
    k_spin_unlock(&lock, key);
}
