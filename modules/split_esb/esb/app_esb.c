/*
 * Copyright (c) 2022 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

#include "app_esb.h"
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <esb.h>

#include <zmk/events/activity_state_changed.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(app_esb, CONFIG_ZMK_SPLIT_ESB_LOG_LEVEL);

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT)
#include "timeslot.h"
static void on_timeslot_start_stop(zmk_split_esb_timeslot_callback_type_t type);
#endif

#define DT_DRV_COMPAT zmk_esb_split
#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)

#define HAS_BASE_ADDR_0 (DT_INST_NODE_HAS_PROP(0, base_addr_0))
#define HAS_BASE_ADDR_1 (DT_INST_NODE_HAS_PROP(0, base_addr_1))
#define HAS_ADDR_PREFIX (DT_INST_NODE_HAS_PROP(0, addr_prefix))

#define BASE_ADDR_0_LEN (DT_INST_PROP_LEN(0, base_addr_0))
#define BASE_ADDR_1_LEN (DT_INST_PROP_LEN(0, base_addr_1))
#define ADDR_PREFIX_LEN (DT_INST_PROP_LEN(0, addr_prefix))

#if (!HAS_BASE_ADDR_0 || BASE_ADDR_0_LEN != 4)
#error "zmk,esb-split :: base-addr-0 must include 4 bytes"
#endif

#if (!HAS_BASE_ADDR_1 || BASE_ADDR_1_LEN != 4)
#error "zmk,esb-split :: base-addr-1 must include 4 bytes"
#endif

#if (!HAS_ADDR_PREFIX || ADDR_PREFIX_LEN > CONFIG_ESB_PIPE_COUNT)
#error "zmk,esb-split :: base-addr-0 must include 8 bytes"
#endif

uint8_t esb_base_addr_0[BASE_ADDR_0_LEN] = DT_INST_PROP(0, base_addr_0);
uint8_t esb_base_addr_1[BASE_ADDR_1_LEN] = DT_INST_PROP(0, base_addr_1);
uint8_t esb_addr_prefix[ADDR_PREFIX_LEN] = DT_INST_PROP(0, addr_prefix);

#else
#error "Need to create a node with compatible of 'zmk,esb-split` with `all `address` property set."
#endif

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP)

#include <zephyr/sys/util_macro.h>

#define RF_CH_IDX(n, _) (CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP_CH_MIN + (n) * CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP_CH_STEP)
static uint8_t esb_rf_ch[CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP_CH_COUNT] = {
    LISTIFY(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP_CH_COUNT, RF_CH_IDX, (,))
};

static uint8_t esb_rf_ch_idx;

uint8_t esb_rf_ch_hop() {
    esb_rf_ch_idx = ++esb_rf_ch_idx % ARRAY_SIZE(esb_rf_ch);
    LOG_DBG("rf ch: %d", esb_rf_ch[esb_rf_ch_idx]);
    esb_set_rf_channel(esb_rf_ch[esb_rf_ch_idx]);
    return esb_rf_ch[esb_rf_ch_idx];
}

#endif /* IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP) */

static app_esb_callback_t m_callback;
static app_esb_mode_t m_mode;
static bool m_active = false;

#if IS_ENABLED(CONFIG_IVYMOUSE_ESB_FH)
/*
 * ivymouse frequency hopping. Both sides start on the first channel.
 *
 * Mouse:  after CONFIG_IVYMOUSE_ESB_FH_HOP_AFTER_FAILS packets in a row are
 *         given up, move to the next channel. It keeps doing that while
 *         nothing gets through, so it sweeps all channels quickly.
 * Dongle: if nothing has been received for a while (short while the mouse
 *         was streaming, longer when it only sent its 20 ms heartbeat),
 *         move to the next channel and stay there CONFIG_IVYMOUSE_ESB_FH_DWELL_MS
 *         (longer than one full mouse sweep), so the two always meet
 *         within one dwell.
 * Both stay on whatever channel works; a bad channel is simply left.
 */
#define FH_MAX_CH 8
static uint8_t fh_ch[FH_MAX_CH];
static uint8_t fh_count;
static uint8_t fh_idx;

static void fh_parse(void) {
    const char *p = CONFIG_IVYMOUSE_ESB_FH_CHANNELS;
    int v = -1;

    fh_count = 0;
    for (;; p++) {
        if (*p >= '0' && *p <= '9') {
            v = (v < 0 ? 0 : v * 10) + (*p - '0');
        } else {
            if (v >= 0 && v <= 100 && fh_count < FH_MAX_CH) {
                fh_ch[fh_count++] = (uint8_t)v;
            }
            v = -1;
            if (*p == '\0') {
                break;
            }
        }
    }
    if (fh_count == 0) {
        fh_ch[0] = 24;
        fh_count = 1;
    }
    fh_idx = 0;
}

static uint8_t fh_fail_streak;
static uint32_t fh_mouse_hops;
static bool fh_failing;
static uint32_t fh_fail_start_ms;

/*
 * Mouse: called from the ESB event interrupt with the radio idle.
 * A short burst of interference is sat out on the same channel: the dongle
 * only starts searching after CONFIG_IVYMOUSE_ESB_FH_SILENCE_ACTIVE_MS of
 * silence, so leaving earlier would just mean sweeping back to it (a
 * 7-11 ms gap for a 2 ms burst). Once failing that long, sweep quickly.
 */
static void fh_ptx_result(bool ok) {
    uint32_t now = k_uptime_get_32();

    if (ok) {
        fh_fail_streak = 0;
        fh_failing = false;
        return;
    }
    if (!fh_failing) {
        fh_failing = true;
        fh_fail_start_ms = now;
    }
    if (now - fh_fail_start_ms < CONFIG_IVYMOUSE_ESB_FH_MOUSE_HOLD_MS) {
        return;
    }
    if (++fh_fail_streak >= CONFIG_IVYMOUSE_ESB_FH_HOP_AFTER_FAILS && fh_count > 1) {
        fh_fail_streak = 0;
        fh_idx = (fh_idx + 1) % fh_count;
        esb_set_rf_channel(fh_ch[fh_idx]);
        fh_mouse_hops++;
    }
}

/* Dongle */
static volatile uint32_t fh_last_rx_ms;
static volatile uint32_t fh_last_gap_ms;
static uint32_t fh_last_hop_ms;
static uint32_t fh_scan_start_ms;
static bool fh_scanning;
static uint32_t fh_dongle_hops;

static void fh_prx_rx(void) {
    uint32_t now = k_uptime_get_32();
    fh_last_gap_ms = now - fh_last_rx_ms;
    fh_last_rx_ms = now;
}

static void fh_prx_work_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(fh_prx_work, fh_prx_work_cb);

static void fh_prx_work_cb(struct k_work *work) {
    uint32_t now = k_uptime_get_32();
    uint32_t last_rx = fh_last_rx_ms;
    /* A packet can land between reading the clock and reading last_rx:
     * that is "just heard", not 49 days of silence. */
    uint32_t silent = (int32_t)(now - last_rx) > 0 ? now - last_rx : 0;
    uint32_t limit = fh_last_gap_ms <= 3 ? CONFIG_IVYMOUSE_ESB_FH_SILENCE_ACTIVE_MS
                                         : CONFIG_IVYMOUSE_ESB_FH_SILENCE_IDLE_MS;

    if (fh_scanning && silent < now - fh_scan_start_ms) {
        /* Heard the mouse again since the scan started. */
        LOG_INF("radio: link back on %u MHz after %u ms", 2400 + fh_ch[fh_idx],
                now - fh_scan_start_ms - silent);
        fh_scanning = false;
    }

    if (m_active && fh_count > 1 && silent > limit &&
        now - fh_last_hop_ms >= CONFIG_IVYMOUSE_ESB_FH_DWELL_MS) {
        if (!fh_scanning) {
            fh_scanning = true;
            fh_scan_start_ms = now - silent;
            LOG_INF("radio: nothing heard for %u ms on %u MHz, searching", silent,
                    2400 + fh_ch[fh_idx]);
        }
        fh_idx = (fh_idx + 1) % fh_count;
        esb_stop_rx();
        esb_set_rf_channel(fh_ch[fh_idx]);
        esb_start_rx();
        fh_last_hop_ms = now;
        fh_dongle_hops++;
    }
    k_work_reschedule(&fh_prx_work, K_MSEC(2));
}
#endif /* CONFIG_IVYMOUSE_ESB_FH */


// Track msgq full errors
static uint32_t m_msgq_full_last_time;

// Retry table for tracking message retries (includes payload for rebuild)
struct retry_entry {
    uint16_t msg_id;
    uint8_t left;
    uint8_t max;
    struct esb_payload payload;
};
static struct retry_entry m_retry_table[CONFIG_ZMK_SPLIT_ESB_PROTO_MSGQ_ITEMS];
static uint16_t m_current_tx_msg_id;

static void clear_retry_table(void) {
    for (int i = 0; i < CONFIG_ZMK_SPLIT_ESB_PROTO_MSGQ_ITEMS; i++) {
        struct retry_entry *entry = &m_retry_table[i];
        entry->msg_id = 0;
        entry->left = 0;
        entry->max = 0;
        entry->payload.length = 0;
    }    
}

static int find_retry_by_msg_id(uint16_t msg_id) {
    for (int i = 0; i < CONFIG_ZMK_SPLIT_ESB_PROTO_MSGQ_ITEMS; i++) {
        if (m_retry_table[i].msg_id == msg_id) {
            return i;
        }
    }
    return -1;
}

static int find_empty_retry_slot(void) {
    return find_retry_by_msg_id(0);
}

static int add_retry_entry(uint16_t msg_id, uint8_t max, struct esb_payload *payload) {
    int idx = find_empty_retry_slot();
    if (idx >= 0) {
        struct retry_entry *entry = &m_retry_table[idx];
        entry->msg_id = msg_id;
        entry->left = max;
        entry->max = max;
        if (max && payload) {
            memcpy(entry->payload.data, payload->data, payload->length);
            entry->payload.length = payload->length;
            entry->payload.pipe = payload->pipe;
            entry->payload.noack = payload->noack;
        } else {
            entry->payload.length = 0;
        }
    }
    return idx;
}

static void remove_retry_entry_by_msg_id(uint16_t msg_id) {
    int idx = find_retry_by_msg_id(msg_id);
    if (idx >= 0) {
        struct retry_entry *entry = &m_retry_table[idx];
        if (entry->max > 0) {
            memset(&entry->payload, 0, sizeof(struct esb_payload));
        }
        entry->msg_id = 0;
        entry->left = 0;
        entry->max = 0;
    }
}

static uint8_t get_retry_left_by_msg_id(uint16_t msg_id) {
    int idx = find_retry_by_msg_id(msg_id);
    return (idx >= 0) ? m_retry_table[idx].left : 0;
}

static uint8_t decrement_retry_by_msg_id(uint16_t msg_id) {
    int idx = find_retry_by_msg_id(msg_id);
    if (idx >= 0 && m_retry_table[idx].left > 0) {
        m_retry_table[idx].left--;
    }
    return (idx >= 0) ? m_retry_table[idx].left : 0;
}

static bool get_retry_payload_by_msg_id(uint16_t msg_id, struct esb_payload *payload) {
    int idx = find_retry_by_msg_id(msg_id);
    if (idx >= 0 && m_retry_table[idx].max > 0 && payload) {
        struct retry_entry *entry = &m_retry_table[idx];
        memcpy(payload->data, entry->payload.data, entry->payload.length);
        payload->length = entry->payload.length;
        payload->pipe = entry->payload.pipe;
        payload->noack = entry->payload.noack;
        return true;
    }
    return false;
}

// Define a buffer of payloads to store TX payloads in between timeslots
/*
 * ivymouse fix: each queued packet carries its own msg id. The original code
 * set "current msg id" when a packet was queued, not when it was sent, so a
 * TX success/failure was booked against the wrong packet and stale retry
 * entries could later be resent (old clicks / old motion replayed).
 */
struct tx_item {
    struct esb_payload payload;
    uint16_t msg_id;
};

K_MSGQ_DEFINE(m_msgq_tx_payloads, sizeof(struct tx_item),
              CONFIG_ZMK_SPLIT_ESB_PROTO_MSGQ_ITEMS, 4);

static bool m_enabled = false;

static int pull_packet_from_tx_msgq(void);

/* ivymouse: link numbers for the debug log (read once a second) */
static struct {
    uint32_t ok, failed, resends, max_us;
} m_stats;
static uint32_t m_tx_start_cyc;

static volatile bool m_last_failed;
static volatile uint32_t m_fail_start_ms;

/* ivymouse: true while the last finished packet was given up (link down or
 * just moved to another channel). */
bool zmk_split_esb_tx_failing(void) { return m_last_failed; }

/* ivymouse: how long packets have been given up in a row (0 = link fine). */
uint32_t zmk_split_esb_tx_failing_ms(void) {
    unsigned int key = irq_lock();
    uint32_t ms = m_last_failed ? k_uptime_get_32() - m_fail_start_ms : 0;
    irq_unlock(key);
    return ms;
}

static void stats_packet_done(bool ok, uint32_t tx_attempts) {
    uint32_t us = k_cyc_to_us_floor32(k_cycle_get_32() - m_tx_start_cyc);

    if (!ok && !m_last_failed) {
        m_fail_start_ms = k_uptime_get_32();
    }
    m_last_failed = !ok;

    if (ok) {
        m_stats.ok++;
    } else {
        m_stats.failed++;
    }
    m_stats.resends += tx_attempts > 0 ? tx_attempts - 1 : 0;
    if (us > m_stats.max_us) {
        m_stats.max_us = us;
    }
}

void zmk_split_esb_take_stats(uint32_t *ok, uint32_t *failed, uint32_t *resends,
                              uint32_t *max_us) {
    unsigned int key = irq_lock();
    *ok = m_stats.ok;
    *failed = m_stats.failed;
    *resends = m_stats.resends;
    *max_us = m_stats.max_us;
    m_stats.ok = m_stats.failed = m_stats.resends = m_stats.max_us = 0;
    irq_unlock(key);
}

#if IS_ENABLED(CONFIG_IVYMOUSE_COMPACT_POS) && IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
#include "../../../src/fast_pos.h"
#endif

/* ------------------------------------------------------------------------ */
/* ivymouse USB frame sync (src/usb_sync.h)                                   */
#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC)
#include "../../../src/usb_sync.h"

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
/*
 * Dongle. TIMER4 counts microseconds; PPI copies it into CC[0] on every USB
 * start-of-frame and into CC[1] at the end of every radio packet received
 * with a good CRC. No interrupts, no USB stack involvement. After a packet
 * the phase (CC[1] - CC[0]) goes back to the mouse in the next ACK.
 */
#include <nrfx_ppi.h>

#define SYNC_TIMER NRF_TIMER4
#define SYNC_CC_SOF 0
#define SYNC_CC_RX 1
#define SYNC_CC_NOW 2
#define SYNC_CC_AGE 3 /* thread context (zmk_split_esb_sync_age_us) */

static bool sync_hw_ok;
static volatile bool sync_in_fifo; /* our phase reply sits in the ACK FIFO */
static struct zmk_split_esb_sync_stats sync_st;
static volatile uint32_t sync_rx_phase;
static volatile uint32_t sync_rx_sof; /* start of the frame of the last packet */
static volatile bool sync_rx_sof_ok;

void zmk_split_esb_take_sync_stats(struct zmk_split_esb_sync_stats *out) {
    unsigned int key = irq_lock();
    *out = sync_st;
    sync_st = (struct zmk_split_esb_sync_stats){0};
    irq_unlock(key);
}

uint32_t zmk_split_esb_sync_age_us(uint32_t *arrival) {
    if (!sync_hw_ok || !sync_rx_sof_ok) {
        return UINT32_MAX;
    }
    unsigned int key = irq_lock();
    SYNC_TIMER->TASKS_CAPTURE[SYNC_CC_AGE] = 1;
    uint32_t age = SYNC_TIMER->CC[SYNC_CC_AGE] - sync_rx_sof;
    *arrival = sync_rx_phase;
    irq_unlock(key);
    return age;
}

static void sync_hw_init(void) {
    nrf_ppi_channel_t ch_sof, ch_rx;

    if (sync_hw_ok) {
        return;
    }
    SYNC_TIMER->TASKS_STOP = 1;
    SYNC_TIMER->MODE = 0;      /* timer */
    SYNC_TIMER->BITMODE = 3;   /* 32 bit */
    SYNC_TIMER->PRESCALER = 4; /* 16 MHz / 2^4 = 1 MHz */
    SYNC_TIMER->SHORTS = 0;
    SYNC_TIMER->INTENCLR = 0xFFFFFFFF;
    SYNC_TIMER->TASKS_CLEAR = 1;
    SYNC_TIMER->TASKS_START = 1;

    if (nrfx_ppi_channel_alloc(&ch_sof) != NRFX_SUCCESS ||
        nrfx_ppi_channel_alloc(&ch_rx) != NRFX_SUCCESS) {
        LOG_ERR("usb sync: no free PPI channel");
        return;
    }
    nrfx_ppi_channel_assign(ch_sof, (uint32_t)&NRF_USBD->EVENTS_SOF,
                            (uint32_t)&SYNC_TIMER->TASKS_CAPTURE[SYNC_CC_SOF]);
    nrfx_ppi_channel_assign(ch_rx, (uint32_t)&NRF_RADIO->EVENTS_CRCOK,
                            (uint32_t)&SYNC_TIMER->TASKS_CAPTURE[SYNC_CC_RX]);
    nrfx_ppi_channel_enable(ch_sof);
    nrfx_ppi_channel_enable(ch_rx);
    sync_hw_ok = true;
    LOG_INF("usb sync: ready");
}

/* ESB event interrupt, right after one packet was read. */
static void sync_reply(const struct esb_payload *rx);
#else
/* Mouse */
struct sync_rec {
    int64_t t_tx;
    uint8_t tag;
    uint8_t attempts; /* 0 = not finished, 0xFF = resent by the app */
};
static struct sync_rec sync_recs[4];
static uint8_t sync_cur; /* index of the packet in the air */

/* With zmk_split_esb_lock or in the ESB interrupt, right before
 * esb_start_tx(). */
static void sync_rec_start(const struct esb_payload *p) {
    sync_cur = (sync_cur + 1) % ARRAY_SIZE(sync_recs);
    sync_recs[sync_cur] = (struct sync_rec){
        .t_tx = k_uptime_ticks(),
        .tag = p->data[p->length - 1],
        .attempts = 0,
    };
}

static void sync_rec_done(uint8_t attempts) {
    if (sync_recs[sync_cur].attempts == 0) {
        sync_recs[sync_cur].attempts = attempts;
    }
}

static void sync_rec_resent(void) { sync_recs[sync_cur].attempts = 0xFF; }

/* ACK payload from the dongle. Returns true if it was a phase reply. */
static bool sync_rx(const struct esb_payload *rx) {
    const struct sync_rec *found = NULL;

    if (rx->length != IVYMOUSE_SYNC_LEN || rx->data[0] != IVYMOUSE_SYNC_MAGIC0 ||
        rx->data[1] != IVYMOUSE_SYNC_MAGIC1) {
        return false;
    }
    for (int i = 0; i < ARRAY_SIZE(sync_recs); i++) {
        if (sync_recs[i].tag == rx->data[2] && sync_recs[i].attempts != 0) {
            if (found) {
                return true; /* two packets with that tag: cannot tell */
            }
            found = &sync_recs[i];
        }
    }
    /* Only packets that got through on the first try: a resend arrives a
     * retransmit delay later and says nothing about the grid. */
    if (found && found->attempts == 1) {
        ivymouse_usb_sync_feedback(found->t_tx, (uint16_t)(rx->data[3] | (rx->data[4] << 8)));
    }
    return true;
}
#endif
#endif /* CONFIG_IVYMOUSE_USB_SYNC */

static void event_handler(struct esb_evt const *event) {
    app_esb_event_t m_event;
    switch (event->evt_id) {
        case ESB_EVENT_TX_SUCCESS:
#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC) && IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
            if (sync_in_fifo) {
                /* Dongle: our phase reply went out with an ACK. */
                sync_in_fifo = false;
                pull_packet_from_tx_msgq();
                break;
            }
#endif
#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC) && !IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
            sync_rec_done(event->tx_attempts);
#endif
            stats_packet_done(true, event->tx_attempts);
#if IS_ENABLED(CONFIG_IVYMOUSE_ESB_FH)
            fh_ptx_result(true);
#endif
            // LOG_DBG("TX SUCCESS, tx_attempts: %d", event->tx_attempts);
            // Clear retry entry for the message that succeeded
            remove_retry_entry_by_msg_id(m_current_tx_msg_id);
            m_current_tx_msg_id = 0;
            // Forward an event to the application
            m_event.evt_type = APP_ESB_EVT_TX_SUCCESS;
            m_callback(&m_event);
            pull_packet_from_tx_msgq();
            break;
        case ESB_EVENT_TX_FAILED:
            // LOG_WRN("TX FAILED, tx_attempts: %d", event->tx_attempts);
            // Check retry count for failed message
            uint8_t retry_left = decrement_retry_by_msg_id(m_current_tx_msg_id);
            LOG_DBG("Retry left for msg %d: %d", m_current_tx_msg_id, retry_left);

#if IS_ENABLED(CONFIG_IVYMOUSE_ESB_FH)
            fh_ptx_result(false);
#endif
            // Re-insert failed payload into msgq for retry in next cycle
            bool dispose_msg = !retry_left;
            if (retry_left > 0) {
                struct esb_payload retry_payload;
                if (get_retry_payload_by_msg_id(m_current_tx_msg_id, &retry_payload)) {
                    /* ivymouse fix: resend now, ahead of anything queued after it,
                     * so a press can never arrive after its own release. */
                    esb_flush_tx();
#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC) && !IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
                    sync_rec_resent();
#endif
                    if (esb_write_payload(&retry_payload) == 0 &&
                        (m_mode != APP_ESB_MODE_PTX || esb_start_tx() == 0)) {
                        m_stats.resends += event->tx_attempts;
                        break;
                    }
                    dispose_msg = true;
                } else {
                    // This should not be called.
                    LOG_ERR("Failed to get payload form retry table for retry");
                    dispose_msg = true;
                }
            }
            if (dispose_msg) {
                stats_packet_done(false, event->tx_attempts);
                // Clear retry entry for the message that should give up retry
                remove_retry_entry_by_msg_id(m_current_tx_msg_id);
                m_current_tx_msg_id = 0;
                LOG_DBG("Disposed payload form retry table after too much fail");
            }

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP)
            esb_rf_ch_hop();
#endif /* IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP) */

            esb_flush_tx();
            // Forward an event to the application
            m_event.evt_type = APP_ESB_EVT_TX_FAIL;
            m_callback(&m_event);
            pull_packet_from_tx_msgq();
            break;
        case ESB_EVENT_RX_RECEIVED:
            // LOG_DBG("RX SUCCESS");
            struct esb_payload rx_payload;
#if IS_ENABLED(CONFIG_IVYMOUSE_ESB_FH)
            fh_prx_rx();
#endif
#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC) && IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
            int rx_count = 0;
            struct esb_payload first_rx = {0};
#endif
            while (esb_read_rx_payload(&rx_payload) == 0) {
#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC) && IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
                if (rx_count++ == 0) {
                    first_rx = rx_payload;
                }
#endif
#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC) && !IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
                if (sync_rx(&rx_payload)) {
                    continue; /* phase reply, not for the split protocol */
                }
#endif
#if IS_ENABLED(CONFIG_IVYMOUSE_COMPACT_POS) && IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
                if (rx_payload.length == IVYMOUSE_FAST_POS_LEN &&
                    rx_payload.data[0] == IVYMOUSE_FAST_POS_MAGIC) {
                    /* Motion straight to the USB report sum, from here. */
                    ivymouse_fast_pos_rx(rx_payload.data);
                    continue;
                }
#endif
                // LOG_DBG("Chunk %d, pipe: %d, len: %d", 
                //     rx_payload.pid, rx_payload.pipe, rx_payload.length);
                uint8_t buf[CONFIG_ESB_MAX_PAYLOAD_LENGTH];
                memcpy(buf, rx_payload.data, rx_payload.length);
                // LOG_DBG("Packet len: %d", rx_payload.length);
                // LOG_HEXDUMP_INF(buf, rx_payload.length, "rx_payload");
                m_event.evt_type = APP_ESB_EVT_RX;
                m_event.pipe = rx_payload.pipe;
                m_event.buf = buf;
                m_event.data_length = rx_payload.length;
                m_callback(&m_event);
            }
            if (m_mode == APP_ESB_MODE_PRX) {
              pull_packet_from_tx_msgq();
            }
#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC) && IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
            /* One packet: CC[1] is its own timestamp (a backlog would not be). */
            if (rx_count == 1) {
                sync_reply(&first_rx);
            }
#endif
            break;
    }
}

static int clocks_start(void) {
    int err;
    int res;
    struct onoff_manager *clk_mgr;
    struct onoff_client clk_cli;

    clk_mgr = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);
    if (!clk_mgr) {
        LOG_ERR("Unable to get the Clock manager");
        return -ENXIO;
    }

    sys_notify_init_spinwait(&clk_cli.notify);

    err = onoff_request(clk_mgr, &clk_cli);
    if (err < 0) {
        LOG_ERR("Clock request failed: %d", err);
        return err;
    }

    do {
        err = sys_notify_fetch_result(&clk_cli.notify, &res);
        if (!err && res) {
            LOG_ERR("Clock could not be started: %d", res);
            return res;
        }
    } while (err);

    LOG_DBG("HF clock started");
    return 0;
}

static int esb_initialize(app_esb_mode_t mode) {
    int err;
    struct esb_config config = ESB_DEFAULT_CONFIG;

    config.protocol = ESB_PROTOCOL_ESB_DPL;
    config.retransmit_delay = CONFIG_ZMK_SPLIT_ESB_PROTO_TX_RETRANSMIT_DELAY;
    config.retransmit_count = CONFIG_ZMK_SPLIT_ESB_PROTO_TX_RETRANSMIT_COUNT;
    config.bitrate = ESB_BITRATE_2MBPS;
    config.use_fast_ramp_up = true;
    config.event_handler = event_handler;
    config.mode = (mode == APP_ESB_MODE_PTX) ? ESB_MODE_PTX : ESB_MODE_PRX;
    config.tx_mode = ESB_TXMODE_MANUAL_START;
    config.selective_auto_ack = true;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_CTLR_TX_PWR_PLUS_8)
    config.tx_output_power = ESB_TX_POWER_8DBM;
#endif

    err = esb_init(&config);

#if IS_ENABLED(CONFIG_IVYMOUSE_ESB_FH)
    fh_parse();
    esb_set_rf_channel(fh_ch[fh_idx]);
#endif

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP)
    esb_set_rf_channel(esb_rf_ch[esb_rf_ch_idx]);
#endif /* IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP) */

    if (err) {
        return err;
    }

    err = esb_set_base_address_0(esb_base_addr_0);
    if (err) {
        return err;
    }

    err = esb_set_base_address_1(esb_base_addr_1);
    if (err) {
        return err;
    }

    err = esb_set_prefixes(esb_addr_prefix, ARRAY_SIZE(esb_addr_prefix));
    if (err) {
        return err;
    }

    NVIC_SetPriority(RADIO_IRQn, 0);

    if (mode == APP_ESB_MODE_PRX) {
#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC) && IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
        sync_hw_init();
        sync_in_fifo = false; /* esb_init() emptied the FIFO */
#endif
        esb_start_rx();
#if IS_ENABLED(CONFIG_IVYMOUSE_ESB_FH)
        fh_last_rx_ms = k_uptime_get_32();
        k_work_reschedule(&fh_prx_work, K_MSEC(2));
#endif
    }

    return 0;
}

#define ESB_TX_FIFO_REQUE_MAX (CONFIG_ZMK_SPLIT_ESB_PROTO_MSGQ_ITEMS \
                               * CONFIG_ZMK_SPLIT_ESB_PROTO_TX_RETRANSMIT_COUNT)

static int pull_packet_from_tx_msgq(void) {
    int ret = 0;
    int esb_ret;
    struct tx_item item;
    struct esb_payload *tx_payload = &item.payload;
    static uint8_t que_was_fulled = 0;

    if (!esb_is_idle() && m_mode == APP_ESB_MODE_PTX) {
        return -EBUSY;
    }

    if (k_msgq_peek(&m_msgq_tx_payloads, &item) == 0) {
        ret = esb_write_payload(tx_payload);

        if (ret == -ENOMEM) {
            // LOG_WRN("esb_tx_fifo: queue full %d", que_was_fulled);
            // force dequeue, guarding for phantom PRX.
            que_was_fulled++;
            esb_flush_tx();
#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC) && IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
            sync_in_fifo = false;
#endif
            if (que_was_fulled >= ESB_TX_FIFO_REQUE_MAX) {
                // dequeue FIFO msg
                k_msgq_get(&m_msgq_tx_payloads, &item, K_NO_WAIT);
            }

        } else if (ret == -EMSGSIZE) {
            LOG_WRN("esb_tx_fifo: tx_payload size too large (%d) > CONFIG_ESB_MAX_PAYLOAD_LENGTH (%d)",
                    tx_payload->length, CONFIG_ESB_MAX_PAYLOAD_LENGTH);
            // dequeue FIFO msg
            k_msgq_get(&m_msgq_tx_payloads, &item, K_NO_WAIT);
            remove_retry_entry_by_msg_id(item.msg_id);

        } else if (ret) {
            LOG_WRN("esb_write_payload failed (%d)", ret);
            // Check if we should retry before removing
            uint8_t retry_left = get_retry_left_by_msg_id(item.msg_id);
            if (retry_left > 0) {
                // Dequeue from msgq, payload already cached in retry table
                k_msgq_get(&m_msgq_tx_payloads, &item, K_NO_WAIT);
                LOG_WRN("Payload dequeued, retry_left=%d", retry_left);
                // Don't write to ESB, will retry via event_handler in next cycle
            } else {
                // dequeue FIFO msg
                k_msgq_get(&m_msgq_tx_payloads, &item, K_NO_WAIT);
            }

        } else {
            if (m_mode == APP_ESB_MODE_PTX) {
                esb_ret = esb_start_tx();
                if (esb_ret == -EBUSY) {
                    LOG_DBG("ESB busy, will retry on next event");
                    return -EBUSY;
                } else if (esb_ret == -ENODATA) {
                    LOG_DBG("ESB TX FIFO empty");
                    return 0;
                } else if (esb_ret < 0) {
                    LOG_ERR("esb_start_tx failed (%d)", esb_ret);
                    return esb_ret;
                }
            }
            k_msgq_get(&m_msgq_tx_payloads, &item, K_NO_WAIT);
#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC) && !IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
            sync_rec_start(tx_payload);
#endif
            /* ivymouse fix: this is the packet now in the air */
            m_current_tx_msg_id = item.msg_id;
            m_tx_start_cyc = k_cycle_get_32();
            que_was_fulled = 0;
        }
    }

    return ret;
}

int zmk_split_esb_init(app_esb_mode_t mode, app_esb_callback_t callback) {
    int ret;
    m_callback = callback;
    m_mode = mode;
    ret = clocks_start();
    if (ret < 0) {
        return ret;
    }
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT)
    LOG_INF("Timeslothandler init");
    zmk_split_esb_timeslot_init(on_timeslot_start_stop);
#else
    ret = zmk_split_esb_set_enable(true);
    if (ret) {
        LOG_ERR("esb enable failed: %d", ret);
    }
#endif
    return 0;
}

int zmk_split_esb_set_enable(bool enabled) {
    m_enabled = enabled;
    if (enabled) {
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT)
        zmk_split_esb_timeslot_open_session();
#else
        int ret = esb_initialize(m_mode);
        if (ret) {
            LOG_ERR("set_enable: esb_initialize failed: %d", ret);
            return ret;
        }
        m_active = true;
        if (m_mode == APP_ESB_MODE_PTX) {
            clear_retry_table();
            m_current_tx_msg_id = 0;
        }
        pull_packet_from_tx_msgq();
#endif
        return 0;
    } else {
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT)
        zmk_split_esb_timeslot_close_session();
#else
        m_active = false;
        esb_disable();
#endif
        return 0;
    }
}

bool zmk_split_esb_tx_busy(void) {
    return k_msgq_num_used_get(&m_msgq_tx_payloads) > 0 ||
           (m_mode == APP_ESB_MODE_PTX && !esb_is_idle());
}

int zmk_split_esb_send(app_esb_data_t *tx_packet) {
    int ret = 0;
    struct tx_item item = {.msg_id = tx_packet->msg_id};
    struct esb_payload *tx_payload_p = &item.payload;
    tx_payload_p->pipe = tx_packet->pipe;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_PROTO_TX_ACK)
    tx_payload_p->noack = false;
#else
    tx_payload_p->noack = true;
#endif
    memcpy(tx_payload_p->data, tx_packet->data, tx_packet->len);
    tx_payload_p->length = tx_packet->len;
    if (!tx_payload_p->length) {
        LOG_WRN("bypass queuing null payload");
        return 0;
    }
    /* ivymouse fix: only packets that will be retried need a table slot */
    if (tx_packet->max_retry == 0 ||
        add_retry_entry(tx_packet->msg_id, tx_packet->max_retry, tx_payload_p) < 0) {
        item.msg_id = 0;
    }
    ret = k_msgq_put(&m_msgq_tx_payloads, &item, K_NO_WAIT);
    if (ret != 0 && item.msg_id != 0) {
        remove_retry_entry_by_msg_id(item.msg_id);
    }

    if (ret == 0) {
        m_msgq_full_last_time = 0;
    } else if (ret == -ENOMSG) {
        uint32_t now = k_uptime_get_32();
        if (!m_msgq_full_last_time) {
            m_msgq_full_last_time = now;
        }
        if (now - m_msgq_full_last_time > CONFIG_ZMK_SPLIT_ESB_MSGQ_FULL_TIMEOUT_MS) {
            LOG_WRN("Msgq full for %dms, clearing msgq and retry table", 
                CONFIG_ZMK_SPLIT_ESB_MSGQ_FULL_TIMEOUT_MS);
            k_msgq_purge(&m_msgq_tx_payloads);
            clear_retry_table();
            m_current_tx_msg_id = 0;
            if (m_active) {
                esb_flush_tx(); 
            }
            m_msgq_full_last_time = 0;
        }
    } else {
        LOG_DBG("Failed to queue esb tx_payload_q (%d)", ret);
    }
    if (m_active) {
        pull_packet_from_tx_msgq();
    }
    return ret;
}

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT)
static int app_esb_suspend(void) {
    m_active = false;
    if (m_mode == APP_ESB_MODE_PTX) {
        uint32_t irq_key = irq_lock();

        irq_disable(RADIO_IRQn);
        NVIC_DisableIRQ(RADIO_IRQn);

        NRF_RADIO->SHORTS = 0;

        NRF_RADIO->EVENTS_DISABLED = 0;
        NRF_RADIO->TASKS_DISABLE = 1;
        while (NRF_RADIO->EVENTS_DISABLED == 0);

        NRF_TIMER2->TASKS_STOP = 1;
        NRF_RADIO->INTENCLR = 0xFFFFFFFF;
        
        esb_disable();

        NVIC_ClearPendingIRQ(RADIO_IRQn);

        irq_unlock(irq_key);
    }
    else {
        esb_stop_rx();
    }

    // Todo: Figure out how to use the esb_suspend() function 
    // rather than having to disable at the end of every timeslot
    //esb_suspend();
    return 0;
}

static int app_esb_resume(void) {
    if (m_mode == APP_ESB_MODE_PTX) {
        int err = esb_initialize(m_mode);
        m_active = true;
        clear_retry_table();
        m_current_tx_msg_id = 0;
        pull_packet_from_tx_msgq();
        return err;
    }
    else {
        int err = esb_initialize(m_mode);
        m_active = true;
        pull_packet_from_tx_msgq();
        return err;
    }
}

/* Callback function signalling that a timeslot is started or stopped */
static void on_timeslot_start_stop(zmk_split_esb_timeslot_callback_type_t type) {
    switch (type) {
        case APP_TS_STARTED:
            app_esb_resume();
            break;
        case APP_TS_STOPPED:
            app_esb_suspend();
            break;
    }
}
#endif

static int on_activity_state(const zmk_event_t *eh) {
    struct zmk_activity_state_changed *state_ev = as_zmk_activity_state_changed(eh);
    if (!state_ev) {
        return 0;
    }

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT)
    if (m_mode == APP_ESB_MODE_PTX) {
        if (state_ev->state != ZMK_ACTIVITY_ACTIVE && m_enabled) {
            zmk_split_esb_set_enable(false);
        }
        else if (state_ev->state == ZMK_ACTIVITY_ACTIVE && !m_enabled) {
            zmk_split_esb_set_enable(true);
        }
    }
#endif

    return 0;
}

ZMK_LISTENER(zmk_split_esb_idle_sleeper, on_activity_state);
ZMK_SUBSCRIPTION(zmk_split_esb_idle_sleeper, zmk_activity_state_changed);

#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC) && IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
static void sync_reply(const struct esb_payload *rx) {
    if (!sync_hw_ok || rx->length == 0) {
        return;
    }
    SYNC_TIMER->TASKS_CAPTURE[SYNC_CC_NOW] = 1;
    uint32_t now = SYNC_TIMER->CC[SYNC_CC_NOW];
    uint32_t sof = SYNC_TIMER->CC[SYNC_CC_SOF];
    uint32_t crc_ok = SYNC_TIMER->CC[SYNC_CC_RX];
    int32_t phase = (int32_t)(crc_ok - sof);

    /* No SOF for over a frame (USB suspended / not enumerated), or the
     * packet is older than we think: no answer. */
    if (now - sof > 1500 || now - crc_ok > 1000) {
        sync_st.no_sof++;
        return;
    }
    if (phase < 0) {
        phase += 1000; /* a SOF came between the packet and now */
    }
    if (phase < 0 || phase >= 1000) {
        return;
    }
    sync_rx_sof = crc_ok - (uint32_t)phase;
    sync_rx_phase = (uint32_t)phase;
    sync_rx_sof_ok = true;

    static uint8_t reply_div;
    if (++reply_div < CONFIG_IVYMOUSE_USB_SYNC_REPLY_EVERY) {
        return;
    }
    /* Split-protocol replies (commands) go first. */
    if (k_msgq_num_used_get(&m_msgq_tx_payloads) > 0) {
        return;
    }
    struct esb_payload p = {
        .pipe = rx->pipe,
        .length = IVYMOUSE_SYNC_LEN,
        .data = {IVYMOUSE_SYNC_MAGIC0, IVYMOUSE_SYNC_MAGIC1, rx->data[rx->length - 1],
                 (uint8_t)phase, (uint8_t)(phase >> 8)},
    };
    /* With a 1-entry ACK FIFO this fails while the previous reply is still
     * waiting to be confirmed; then the next packet tries again. */
    if (esb_write_payload(&p) == 0) {
        sync_in_fifo = true;
        sync_st.sent++;
        reply_div = 0;
    }
}
#endif
