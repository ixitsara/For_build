/*
 * Copyright (c) 2025 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#include "common.h"
#include "app_esb.h"

#include <zephyr/sys/crc.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_SPLIT_ESB_LOG_LEVEL);

struct k_spinlock zmk_split_esb_lock;

/*
 * ivymouse fix: the TX ring holds records of [prefix|payload|crc][meta]. The
 * meta (msg id + retry count) is for this side only and must never go over
 * the air. The original code sent the whole ring in one packet with only the
 * LAST meta removed: with two or more messages waiting, the inner meta bytes
 * were sent too and the dongle threw its whole RX buffer away ("prefix
 * mismatch" / "data corruption"), and with more than one packet's worth
 * waiting it sent nothing at all until the ring overflowed and was reset.
 *
 * Now whole messages are taken one by one and packed into packets of at most
 * CONFIG_ESB_MAX_PAYLOAD_LENGTH bytes. A message that has its own retry count
 * (button press/release) travels alone, so retrying it never repeats motion.
 */
/* Look at the record at the head of the TX ring without taking it. */
static int peek_record(struct zmk_split_esb_state *state, uint8_t *rec, size_t *msg_len,
                       size_t *rec_len, struct esb_msg_meta *meta) {
    struct esb_msg_prefix prefix;
    uint32_t avail = ring_buf_size_get(state->tx_buf);

    if (avail < sizeof(prefix)) {
        return -EAGAIN;
    }
    ring_buf_peek(state->tx_buf, (uint8_t *)&prefix, sizeof(prefix));

    *msg_len = sizeof(prefix) + prefix.payload_size + ESB_MSG_POSTFIX_SIZE;
    *rec_len = *msg_len + sizeof(*meta);

    if (memcmp(prefix.magic_prefix, ZMK_SPLIT_ESB_ENVELOPE_MAGIC_PREFIX,
               sizeof(prefix.magic_prefix)) != 0 ||
        *msg_len > CONFIG_ESB_MAX_PAYLOAD_LENGTH || avail < *rec_len) {
        LOG_WRN("TX buffer out of sync, dropping it");
        ring_buf_reset(state->tx_buf);
        return -EINVAL;
    }

    ring_buf_peek(state->tx_buf, rec, *rec_len);
    memcpy(meta, &rec[*msg_len], sizeof(*meta));
    return 0;
}

/*
 * ivymouse fix: the TX ring holds records of [prefix|payload|crc][meta]. The
 * meta (msg id + retry count) is for this side only and must never go over
 * the air. The original code sent the whole ring in one packet with only the
 * LAST meta removed: with two or more messages waiting, the inner meta bytes
 * were sent too and the dongle threw its whole RX buffer away ("prefix
 * mismatch" / "data corruption"), and with more than one packet's worth
 * waiting it sent nothing at all until the ring overflowed and was reset.
 *
 * Now whole messages are packed into packets of at most
 * CONFIG_ESB_MAX_PAYLOAD_LENGTH bytes:
 *  - a message with its own retry count (button press/release) goes first
 *    and alone, so retrying it never repeats motion;
 *  - otherwise the summed-up motion (peripheral) goes first, then any other
 *    messages that fit.
 */
void zmk_split_esb_tx(struct zmk_split_esb_state *state) {
    k_spinlock_key_t key = k_spin_lock(&zmk_split_esb_lock);

    /* Peripheral with motion summing: one packet in flight at a time, so the
     * next packet is built from the newest data when the radio is free. */
    if (state->take_motion && zmk_split_esb_tx_busy()) {
        k_spin_unlock(&zmk_split_esb_lock, key);
        return;
    }

    while (true) {
        uint8_t buf[CONFIG_ESB_MAX_PAYLOAD_LENGTH];
        uint8_t rec[CONFIG_ESB_MAX_PAYLOAD_LENGTH + sizeof(struct esb_msg_meta)];
        struct esb_msg_meta meta;
        size_t msg_len, rec_len;
        size_t len = 0;
        uint16_t msg_id = 0;
        uint8_t max_retry = 0;

        int r = peek_record(state, rec, &msg_len, &rec_len, &meta);

        if (r == 0 && meta.max_retry > 0) {
            memcpy(buf, rec, msg_len);
            len = msg_len;
            msg_id = meta.msg_id;
            max_retry = meta.max_retry;
            ring_buf_get(state->tx_buf, rec, rec_len);
        } else {
            if (state->take_motion) {
                len = state->take_motion(buf, sizeof(buf), r != 0);
            }
            while (r == 0 && meta.max_retry == 0 && len + msg_len <= sizeof(buf)) {
                memcpy(&buf[len], rec, msg_len);
                len += msg_len;
                if (msg_id == 0) {
                    msg_id = meta.msg_id;
                }
                ring_buf_get(state->tx_buf, rec, rec_len);
                r = peek_record(state, rec, &msg_len, &rec_len, &meta);
            }
        }

        if (len == 0) {
            break;
        }

        app_esb_data_t tx_data = {
            .pipe = state->tx_pipe,
            .data = buf,
            .len = len,
            .msg_id = msg_id,
            .max_retry = max_retry,
        };
        zmk_split_esb_send(&tx_data);

        if (state->take_motion) {
            break;
        }
    }

    k_spin_unlock(&zmk_split_esb_lock, key);
}

static K_SEM_DEFINE(esb_cb_sem, 1, 1);

void zmk_split_esb_cb(app_esb_event_t *event, struct zmk_split_esb_state *state) {
    switch(event->evt_type) {
        case APP_ESB_EVT_TX_SUCCESS:
        case APP_ESB_EVT_TX_FAIL:
            if (state->motion_result) {
                state->motion_result(event->evt_type == APP_ESB_EVT_TX_SUCCESS);
            }
            zmk_split_esb_tx(state);
            break;
        case APP_ESB_EVT_RX:
            // LOG_DBG("ESB RX received: {%d} %d", event->pipe, event->data_length);

            struct ring_buf *rx_buf = &state->rx_bufs[event->pipe];

            k_spinlock_key_t rx_key = k_spin_lock(&zmk_split_esb_lock);
            if (ring_buf_space_get(rx_buf) < event->data_length) {
                k_spin_unlock(&zmk_split_esb_lock, rx_key);
                LOG_WRN("No room to receive (have %d but only space for %d/%d)",
                        event->data_length, ring_buf_space_get(rx_buf), 
                        ring_buf_capacity_get(rx_buf));
                break;
            }

            size_t received = ring_buf_put(rx_buf, event->buf, event->data_length);
            k_spin_unlock(&zmk_split_esb_lock, rx_key);
            if (received < event->data_length) {
                LOG_ERR("RX overrun! %d < %d", received, event->data_length);
                break;
            }

            // LOG_DBG("RX + %3d and now buffer is %3d", received, ring_buf_size_get(&rx_buf));
            if (state->process_rx_callback) {
                state->process_rx_callback(event->pipe);
            }

            break;
        default:
            LOG_ERR("Unknown APP ESB event!");
            break;
    }
}

static int get_item_locked(struct ring_buf *rx_buf, uint8_t *env, size_t env_size);

int zmk_split_esb_get_item(struct ring_buf *rx_buf, uint8_t *env, size_t env_size) {
    k_spinlock_key_t key = k_spin_lock(&zmk_split_esb_lock);
    int ret = get_item_locked(rx_buf, env, env_size);
    k_spin_unlock(&zmk_split_esb_lock, key);
    return ret;
}

static int get_item_locked(struct ring_buf *rx_buf, uint8_t *env, size_t env_size) {
    // RX buffer only has prefix + postfix
    while (ring_buf_size_get(rx_buf) > (sizeof(struct esb_msg_prefix) 
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_MSG_POSTFIX_CRC)
            + sizeof(struct esb_msg_postfix)
#endif
    )) {
        struct esb_msg_prefix prefix;

        __ASSERT_EVAL(
            (void)ring_buf_peek(rx_buf, (uint8_t *)&prefix, sizeof(prefix)),
            uint32_t peek_read = ring_buf_peek(rx_buf, (uint8_t *)&prefix, sizeof(prefix)),
            peek_read == sizeof(prefix), "Somehow read less than we expect from the RX buffer");

        if (memcmp(&prefix.magic_prefix, &ZMK_SPLIT_ESB_ENVELOPE_MAGIC_PREFIX,
                   sizeof(prefix.magic_prefix)) != 0) {
            LOG_WRN("Multiple prefix mismatches, resetting buffer");
            ring_buf_reset(rx_buf);

            // // LOG_WRN("Prefix mismatch, skipping 1 byte to realign");
            // // Drop a single byte to let the stream re-align
            // uint8_t dummy;
            // ring_buf_get(rx_buf, &dummy, 1);

            return -EINVAL;
        }

        size_t payload_to_read = sizeof(prefix) + prefix.payload_size;

        if (payload_to_read > env_size) {
            LOG_WRN("Invalid message with payload %d bigger than expected max %d", 
                payload_to_read, env_size);
            ring_buf_reset(rx_buf);
            return -EINVAL;
        }

        if (ring_buf_size_get(rx_buf) < (payload_to_read 
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_MSG_POSTFIX_CRC)
            + sizeof(struct esb_msg_postfix)
#endif
        )) {
            return -EAGAIN;
        }

        // Now that prefix matches, read it out so we can read the rest of the payload.
        __ASSERT_EVAL((void)ring_buf_get(rx_buf, env, payload_to_read),
                      uint32_t read = ring_buf_get(rx_buf, env, payload_to_read),
                      read == payload_to_read,
                      "Somehow read less than we expect from the RX buffer");

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_MSG_POSTFIX_CRC)
        struct esb_msg_postfix postfix;
        __ASSERT_EVAL((void)ring_buf_get(rx_buf, (uint8_t *)&postfix, sizeof(postfix)),
                      uint32_t read = ring_buf_get(rx_buf, (uint8_t *)&postfix, sizeof(postfix)),
                      read == sizeof(postfix),
                      "Somehow read less of the postfix than we expect from the RX buffer");

        // LOG_HEXDUMP_DBG(&postfix, sizeof(postfix), "postfix");

        uint32_t crc = crc32_ieee(env, payload_to_read);

        if (crc != postfix.crc) {
            LOG_WRN("Data corruption in received peripheral event, resetting buffer (%d vs %d)",
                    crc, postfix.crc);
            return -EINVAL;
        }
#endif

        return 0;
    }

    return -EAGAIN;
}
