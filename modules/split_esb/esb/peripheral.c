/*
 * Copyright (c) 2025 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#include <zephyr/types.h>
#include <zephyr/init.h>

#include <zephyr/settings/settings.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/ring_buffer.h>

#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_SPLIT_ESB_LOG_LEVEL);

#include <zmk/stdlib.h>
#include <zmk/behavior.h>
#include <zmk/sensors.h>
#include <zmk/split/transport/peripheral.h>
#include <zmk/split/transport/types.h>
#include <zmk/event_manager.h>
#include <zmk/events/position_state_changed.h>
#include <zmk/events/sensor_event.h>
#include <zmk/pointing/input_split.h>
#include <zmk/hid_indicators_types.h>
#include <zmk/physical_layouts.h>
#include <zephyr/input/input.h>

#include "app_esb.h"
#include "common.h"

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_MSG_POSTFIX_CRC)
#define TX_BUFFER_SIZE (sizeof(struct esb_event_envelope) + sizeof(struct esb_msg_postfix) + sizeof(struct esb_msg_meta))
#define RX_BUFFER_SIZE (sizeof(struct esb_command_envelope) + sizeof(struct esb_msg_postfix))
#else
#define TX_BUFFER_SIZE (sizeof(struct esb_event_envelope) + sizeof(struct esb_msg_meta))
#define RX_BUFFER_SIZE (sizeof(struct esb_command_envelope))
#endif

RING_BUF_DECLARE(tx_buf, TX_BUFFER_SIZE * CONFIG_ZMK_SPLIT_ESB_EVENT_BUFFER_ITEMS);

#define RX_RING_BUF_SIZE (RX_BUFFER_SIZE * CONFIG_ZMK_SPLIT_ESB_CMD_BUFFER_ITEMS)
struct ring_buf rx_bufs[CONFIG_ESB_PIPE_COUNT];
uint8_t rx_bufs_data[CONFIG_ESB_PIPE_COUNT][RX_RING_BUF_SIZE];

static const uint8_t peripheral_id = CONFIG_ZMK_SPLIT_ESB_PERIPHERAL_ID;

static void process_rx_cb(uint8_t pipe);

#if IS_ENABLED(CONFIG_IVYMOUSE_ESB_SUM_MOTION)
/*
 * ivymouse: motion as a running position. The mouse's motion arrives as one
 * packed INPUT_REL_MISC event per sensor report (value = dx | dy << 16, see
 * src/input_processor_xy_pack.c). It is added to a running X/Y position
 * (mod 2^16) and the newest position is sent whenever the radio is free.
 * The dongle turns positions back into deltas.
 *
 * Sending positions instead of deltas means a packet whose ACK is lost
 * (the dongle got it, the mouse thinks it failed) can never be counted
 * twice: the resend carries the same position, delta 0. The old "add the
 * failed delta back" scheme counted such motion again and again - the
 * cursor flew far past where it should stop during fast flicks.
 */
#define IVYMOUSE_LINK_CODE_POS 0x0c /* must match src/click_guard.h */

static uint16_t pos_x, pos_y;     /* current position */
static uint16_t acked_x, acked_y; /* last position the dongle confirmed */
static uint16_t sent_x, sent_y;   /* position in the packet in the air */
static bool pos_inflight;
static uint8_t pos_reg;
static uint32_t last_motion_ms;

uint32_t zmk_split_esb_peripheral_last_motion_ms(void) { return last_motion_ms; }

static bool is_packed_motion(const struct zmk_split_transport_peripheral_event *ev) {
    return ev->type == ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_INPUT_EVENT &&
           ev->data.input_event.type == INPUT_EV_REL &&
           ev->data.input_event.code == INPUT_REL_MISC && ev->data.input_event.value != 0;
}

#if IS_ENABLED(CONFIG_IVYMOUSE_COMPACT_POS)
#include "../../../src/fast_pos.h"
#endif

/* Called with zmk_split_esb_lock held. */
static size_t take_motion(uint8_t *buf, size_t room, bool alone) {
    if (pos_x == acked_x && pos_y == acked_y) {
        return 0;
    }
    /* Dongle gone for a while (unplugged, PC off) and the mouse lies still:
     * do not resend the position back to back forever, it drains the
     * battery. The heartbeat keeps probing; as soon as one packet gets
     * through (or the mouse moves) the position goes out again. */
    if (zmk_split_esb_tx_failing_ms() > CONFIG_IVYMOUSE_ESB_BACKOFF_AFTER_MS &&
        k_uptime_get_32() - last_motion_ms > CONFIG_IVYMOUSE_ESB_BACKOFF_AFTER_MS) {
        return 0;
    }

#if IS_ENABLED(CONFIG_IVYMOUSE_COMPACT_POS)
    /* Only motion to send: 7-byte packet (src/fast_pos.h). */
    if (alone && room >= IVYMOUSE_FAST_POS_LEN) {
        static uint8_t seq;

        buf[0] = IVYMOUSE_FAST_POS_MAGIC;
        buf[1] = pos_reg;
        buf[2] = pos_x & 0xFF;
        buf[3] = pos_x >> 8;
        buf[4] = pos_y & 0xFF;
        buf[5] = pos_y >> 8;
        buf[6] = ++seq;
        sent_x = pos_x;
        sent_y = pos_y;
        pos_inflight = true;
        return IVYMOUSE_FAST_POS_LEN;
    }
#else
    ARG_UNUSED(alone);
#endif

    struct zmk_split_transport_peripheral_event ev = {
        .type = ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_INPUT_EVENT,
    };
    ev.data.input_event.reg = pos_reg;
    ev.data.input_event.sync = 1;
    ev.data.input_event.type = INPUT_EV_REL;
    ev.data.input_event.code = IVYMOUSE_LINK_CODE_POS;
    ev.data.input_event.value = (int32_t)(((uint32_t)pos_y << 16) | pos_x);

    size_t payload_size = sizeof(ev.data.input_event) + sizeof(peripheral_id) +
                          sizeof(enum zmk_split_transport_peripheral_event_type);
    struct esb_event_envelope env = {.prefix = {
                                         .magic_prefix = ZMK_SPLIT_ESB_ENVELOPE_MAGIC_PREFIX,
                                         .payload_size = payload_size,
                                     },
                                     .payload = {
                                         .source = peripheral_id,
                                         .event = ev,
                                     }};
    size_t msg_len = sizeof(env.prefix) + payload_size;

    if (msg_len + ESB_MSG_POSTFIX_SIZE > room) {
        return 0;
    }
    memcpy(buf, &env, msg_len);
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_MSG_POSTFIX_CRC)
    struct esb_msg_postfix postfix = {.crc = crc32_ieee((void *)&env, msg_len)};
    memcpy(&buf[msg_len], &postfix, sizeof(postfix));
#endif

    sent_x = pos_x;
    sent_y = pos_y;
    pos_inflight = true;
    return msg_len + ESB_MSG_POSTFIX_SIZE;
}

/* Called from the ESB event interrupt for every finished packet. */
static void motion_result(bool ok) {
    if (pos_inflight && ok) {
        acked_x = sent_x;
        acked_y = sent_y;
    }
    /* On failure nothing to undo: the next packet carries the newest
     * position, which includes everything not yet confirmed. */
    pos_inflight = false;
}
#else
uint32_t zmk_split_esb_peripheral_last_motion_ms(void) { return 0; }
#endif /* CONFIG_IVYMOUSE_ESB_SUM_MOTION */

static struct zmk_split_esb_state state = {
    .tx_pipe = CONFIG_ZMK_SPLIT_ESB_PERIPHERAL_ID % CONFIG_ESB_PIPE_COUNT,
    .process_rx_callback = process_rx_cb,
    .tx_buf = &tx_buf,
    .rx_bufs = rx_bufs,
#if IS_ENABLED(CONFIG_IVYMOUSE_ESB_SUM_MOTION)
    .take_motion = take_motion,
    .motion_result = motion_result,
#endif
};

static void begin_tx(void) {
    zmk_split_esb_tx(&state);
}

void zmk_split_esb_on_ptx_esb_callback(app_esb_event_t *event) {
    zmk_split_esb_cb(event, &state);
}

static ssize_t get_payload_data_size(const struct zmk_split_transport_peripheral_event *evt) {
    switch (evt->type) {
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_INPUT_EVENT:
        return sizeof(evt->data.input_event);
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_KEY_POSITION_EVENT:
        return sizeof(evt->data.key_position_event);
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_SENSOR_EVENT:
        return sizeof(evt->data.sensor_event);
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_BATTERY_EVENT:
        return sizeof(evt->data.battery_event);
    default:
        return -ENOTSUP;
    }
}

static uint8_t get_retry_count(const struct zmk_split_transport_peripheral_event *evt) {
    switch (evt->type) {
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_INPUT_EVENT:
        return CONFIG_ZMK_SPLIT_ESB_RETRY_INPUT_EVENT;
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_KEY_POSITION_EVENT:
        return CONFIG_ZMK_SPLIT_ESB_RETRY_KEY_POSITION;
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_SENSOR_EVENT:
        return CONFIG_ZMK_SPLIT_ESB_RETRY_SENSOR_EVENT;
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_BATTERY_EVENT:
        return CONFIG_ZMK_SPLIT_ESB_RETRY_BATTERY_EVENT;
    default:
        return 0;
    }
}

/* max_retry < 0: the default for the event type */
static int report_event_retry(const struct zmk_split_transport_peripheral_event *event,
                              int max_retry_override);

static int
split_peripheral_esb_report_event(const struct zmk_split_transport_peripheral_event *event) {
    return report_event_retry(event, -1);
}

static int report_event_retry(const struct zmk_split_transport_peripheral_event *event,
                              int max_retry_override) {
#if IS_ENABLED(CONFIG_IVYMOUSE_ESB_SUM_MOTION)
    if (is_packed_motion(event)) {
        uint32_t v = (uint32_t)event->data.input_event.value;
        k_spinlock_key_t key = k_spin_lock(&zmk_split_esb_lock);
        pos_x += (uint16_t)(v & 0xFFFF);
        pos_y += (uint16_t)(v >> 16);
        pos_reg = event->data.input_event.reg;
        last_motion_ms = k_uptime_get_32();
        k_spin_unlock(&zmk_split_esb_lock, key);
        begin_tx();
        return 0;
    }
#endif
    ssize_t data_size = get_payload_data_size(event);
    if (data_size < 0) {
        LOG_WRN("Failed to determine payload data size %d", data_size);
        return data_size;
    }

    size_t payload_size = data_size
                        + sizeof(peripheral_id)
                        + sizeof(enum zmk_split_transport_peripheral_event_type);

    /* ivymouse fix: the three puts below must land as one record */
    k_spinlock_key_t key = k_spin_lock(&zmk_split_esb_lock);

    if (ring_buf_space_get(&tx_buf) < ESB_MSG_EXTRA_SIZE + payload_size) {
        LOG_WRN("No room to send event to the central (have %d but only space for %d/%d)",
                ESB_MSG_EXTRA_SIZE + payload_size, ring_buf_space_get(&tx_buf),
                ring_buf_capacity_get(&tx_buf));
        ring_buf_reset(&tx_buf);
        k_spin_unlock(&zmk_split_esb_lock, key);
        return -ENOSPC;
    }

    struct esb_event_envelope env = {.prefix = {
                                        .magic_prefix = ZMK_SPLIT_ESB_ENVELOPE_MAGIC_PREFIX,
                                        .payload_size = payload_size,
                                    },
                                    .payload = {
                                        .source = peripheral_id,
                                        .event = *event,
                                    }};

    size_t evt_env_len = sizeof(env.prefix) + payload_size;
    // LOG_HEXDUMP_DBG(&env, evt_env_len, "ota payload");

    size_t put = ring_buf_put(&tx_buf, (uint8_t *)&env, evt_env_len);
    if (put != evt_env_len) {
        LOG_WRN("Failed to put the whole message (%d vs %d)", put, evt_env_len);
    }

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_MSG_POSTFIX_CRC)
    struct esb_msg_postfix postfix = {.crc = crc32_ieee((void *)&env, evt_env_len)};

    put = ring_buf_put(&tx_buf, (uint8_t *)&postfix, sizeof(postfix));
    if (put != sizeof(postfix)) {
        LOG_WRN("Failed to put the postfix (%d vs %d)", put, sizeof(postfix));
    }
    // LOG_HEXDUMP_DBG(&postfix, sizeof(postfix), "postfix");
#endif

    static uint16_t evt_msg_id = 0;
    if (++evt_msg_id >= UINT16_MAX - 1000) {
        evt_msg_id = 1;
    }
    // LOG_INF("evt_msg_id: %d", evt_msg_id);

    uint8_t max_retry =
        max_retry_override >= 0 ? (uint8_t)max_retry_override : get_retry_count(event);
    struct esb_msg_meta meta = {.msg_id = evt_msg_id, .max_retry = max_retry};

    put = ring_buf_put(&tx_buf, (uint8_t *)&meta, sizeof(meta));
    if (put != sizeof(meta)) {
        LOG_WRN("Failed to put the meta (%d vs %d)", put, sizeof(meta));
    }
    // LOG_HEXDUMP_DBG(&meta, sizeof(meta), "meta");

    k_spin_unlock(&zmk_split_esb_lock, key);

    begin_tx();

    return 0;
}

/*
 * ivymouse: send an extra input event (link state / stats) straight into the
 * TX queue, in order with the key events raised from the same thread.
 */
int zmk_split_esb_peripheral_send_input_retry(uint16_t code, int32_t value, int max_retry) {
    struct zmk_split_transport_peripheral_event ev = {
        .type = ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_INPUT_EVENT,
    };
    ev.data.input_event.reg = 0;
    ev.data.input_event.sync = 1;
    ev.data.input_event.type = INPUT_EV_REL;
    ev.data.input_event.code = code;
    ev.data.input_event.value = value;
    return report_event_retry(&ev, max_retry);
}

int zmk_split_esb_peripheral_send_input(uint16_t code, int32_t value) {
    return zmk_split_esb_peripheral_send_input_retry(code, value, -1);
}

static zmk_split_transport_peripheral_status_changed_cb_t transport_status_cb;
static bool is_enabled = false;

static int split_peripheral_esb_set_enabled(bool enabled) {
    is_enabled = enabled;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT) 
    return zmk_split_esb_set_enable(enabled);
#else
    return 0;
#endif
}

static int
split_peripheral_esb_set_status_callback(zmk_split_transport_peripheral_status_changed_cb_t cb) {
    transport_status_cb = cb;
    return 0;
}

static struct zmk_split_transport_status split_peripheral_esb_get_status(void) {
    return (struct zmk_split_transport_status){
        .available = true,
        .enabled = is_enabled,
        .connections = ZMK_SPLIT_TRANSPORT_CONNECTIONS_STATUS_ALL_CONNECTED,
    };
}

static const struct zmk_split_transport_peripheral_api peripheral_api = {
    .report_event = split_peripheral_esb_report_event,
    .set_enabled = split_peripheral_esb_set_enabled,
    .set_status_callback = split_peripheral_esb_set_status_callback,
    .get_status = split_peripheral_esb_get_status,
};

ZMK_SPLIT_TRANSPORT_PERIPHERAL_REGISTER(esb_peripheral, &peripheral_api,
                                        CONFIG_ZMK_SPLIT_ESB_PRIORITY);

static void notify_transport_status(void) {
    if (transport_status_cb) {
        transport_status_cb(&esb_peripheral, split_peripheral_esb_get_status());
    }
}

static void notify_status_work_cb(struct k_work *_work) { notify_transport_status(); }

static K_WORK_DEFINE(notify_status_work, notify_status_work_cb);

static int zmk_split_esb_peripheral_init(void) {
    for (int i = 0; i < CONFIG_ESB_PIPE_COUNT; i++) {
        ring_buf_init(&rx_bufs[i], RX_RING_BUF_SIZE, rx_bufs_data[i]);
    }
    int ret = zmk_split_esb_init(APP_ESB_MODE_PTX, zmk_split_esb_on_ptx_esb_callback);
    if (ret < 0) {
        LOG_ERR("zmk_split_esb_init failed (ret %d)", ret);
        return ret;
    }
    k_work_submit(&notify_status_work);
    return 0;
}

SYS_INIT(zmk_split_esb_peripheral_init, APPLICATION, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT);

static void process_rx_work_cb(struct k_work *work) {
    for (int pipe = 0; pipe < CONFIG_ESB_PIPE_COUNT; pipe++) {
        struct ring_buf *rx_buf = &state.rx_bufs[pipe];
        while (ring_buf_size_get(rx_buf) > ESB_MSG_EXTRA_SIZE) {
            struct esb_command_envelope env;
            int item_err = zmk_split_esb_get_item(rx_buf, (uint8_t *)&env,
                                                  sizeof(struct esb_command_envelope));
            if (item_err == -EAGAIN) {
                break; /* ivymouse fix: wait for the rest, do not spin */
            }
            switch (item_err) {
            case 0:
                if (env.payload.cmd.type == ZMK_SPLIT_TRANSPORT_CENTRAL_CMD_TYPE_POLL_EVENTS) {
                    // begin_tx(); // NOTE: Shall NOT be called from central due to ESB natural.
                    break;
                }
                if (env.payload.source != peripheral_id) {
                    LOG_WRN("Ignoring command type %d for source %d (expect %d)", 
                            env.payload.cmd.type, env.payload.source, peripheral_id);
                    break;
                }
                zmk_split_transport_peripheral_command_handler(&esb_peripheral, env.payload.cmd);
                break;
            case -EAGAIN:
                break;
            default:
                // LOG_WRN("Issue fetching an item from the RX buffer: %d", item_err);
                break;
            }
        }
    }
}

K_WORK_DEFINE(process_rx_work, process_rx_work_cb);

static void process_rx_cb(uint8_t pipe) {
    k_work_submit(&process_rx_work);
}
