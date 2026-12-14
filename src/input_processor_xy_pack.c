/*
 * Send X and Y motion as ONE radio event instead of two.
 *
 * The ESB split transport sends every input event as its own packet and waits
 * for an ACK, so a 1000 Hz sensor (X + Y = 2 events per report) needs ~2000
 * packets/s. That keeps the link almost full: a click or one retransmit then
 * builds a queue that shows up as cursor lag.
 *
 *  ivymouse,input-processor-xy-pack   (mouse, last processor on sensor_split)
 *    REL_X without sync is held; the following REL_Y (with sync) is merged
 *    into one INPUT_REL_MISC event: value = (uint16)dx | (dy << 16).
 *
 *  ivymouse,input-processor-xy-unpack (dongle, on sensor_listener)
 *    Turns that event back into REL_X + REL_Y. Other events pass through, so
 *    a mouse without packing still works with this dongle. Packed 0,0 is the
 *    click-guard keepalive and is dropped here.
 *
 * SPDX-License-Identifier: MIT
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/input/input.h>
#include <drivers/input_processor.h>

#include "click_guard.h"

#include <zephyr/logging/log.h>
LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define PACKED_CODE INPUT_REL_MISC

static inline int32_t xy_pack(int16_t dx, int16_t dy) {
    return (int32_t)(((uint32_t)(uint16_t)dy << 16) | (uint16_t)dx);
}

/* ---------------------------------------------------------------- pack */

#define DT_DRV_COMPAT ivymouse_input_processor_xy_pack
#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)

static int32_t held_dx;
static bool holding;

static int16_t clamp16(int32_t v) {
    return v > INT16_MAX ? INT16_MAX : (v < INT16_MIN ? INT16_MIN : (int16_t)v);
}

/* DPI calibration (CONFIG_IVYMOUSE_CPI_SCALE_X/Y, per mille). The part that
 * does not make a whole count is kept and added to the next report, so no
 * distance is lost and slow moves stay smooth. */
static int32_t scale_axis(int32_t v, int32_t permille, int32_t *rest) {
    if (permille == 1000) {
        return v;
    }
    *rest += v * permille;
    int32_t out = *rest / 1000;
    *rest -= out * 1000;
    return out;
}

static int32_t rest_x, rest_y;

static int pack_handle_event(const struct device *dev, struct input_event *event, uint32_t param1,
                             uint32_t param2, struct zmk_input_processor_state *state) {
    ARG_UNUSED(dev);
    ARG_UNUSED(param1);
    ARG_UNUSED(param2);
    ARG_UNUSED(state);

    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }
    if (event->code == INPUT_REL_X) {
        event->value = scale_axis(event->value, CONFIG_IVYMOUSE_CPI_SCALE_X, &rest_x);
    } else if (event->code == INPUT_REL_Y) {
        event->value = scale_axis(event->value, CONFIG_IVYMOUSE_CPI_SCALE_Y, &rest_y);
    }

    if (event->code == INPUT_REL_X) {
        if (!event->sync) {
            /* Y follows in the same report: hold X until then. */
            held_dx += event->value;
            holding = true;
            return ZMK_INPUT_PROC_STOP;
        }
        event->code = PACKED_CODE;
        event->value = xy_pack(clamp16(held_dx + event->value), 0);
    } else if (event->code == INPUT_REL_Y) {
        event->code = PACKED_CODE;
        event->value = xy_pack(clamp16(holding ? held_dx : 0), clamp16(event->value));
        event->sync = true;
    } else {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    held_dx = 0;
    holding = false;
    if (event->value == 0) {
        /* Scaled to no motion; packed 0,0 would look like a keepalive. */
        return ZMK_INPUT_PROC_STOP;
    }
    return ZMK_INPUT_PROC_CONTINUE;
}

static struct zmk_input_processor_driver_api pack_api = {
    .handle_event = pack_handle_event,
};

#define PACK_INST(n)                                                                               \
    DEVICE_DT_INST_DEFINE(n, NULL, NULL, NULL, NULL, POST_KERNEL,                                  \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &pack_api);

DT_INST_FOREACH_STATUS_OKAY(PACK_INST)
#endif
#undef DT_DRV_COMPAT

/* -------------------------------------------------------------- unpack */

#define DT_DRV_COMPAT ivymouse_input_processor_xy_unpack
#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)

static int unpack_handle_event(const struct device *dev, struct input_event *event,
                               uint32_t param1, uint32_t param2,
                               struct zmk_input_processor_state *state) {
    ARG_UNUSED(dev);
    ARG_UNUSED(param1);
    ARG_UNUSED(param2);
    ARG_UNUSED(state);

    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }
    if (event->code == IVYMOUSE_LINK_CODE_STATE) {
        ivymouse_click_guard_state((uint32_t)event->value);
        return ZMK_INPUT_PROC_STOP;
    }
    if (event->code == IVYMOUSE_LINK_CODE_STATS) {
        ivymouse_click_guard_mouse_stats((uint32_t)event->value);
        return ZMK_INPUT_PROC_STOP;
    }
    int16_t dx, dy;

    if (event->code == IVYMOUSE_LINK_CODE_SUM) {
        /* Dongle motion summing (src/click_guard.c): take everything that
         * arrived since the last report. */
        int32_t sx, sy;
        if (!ivymouse_sum_take(&sx, &sy)) {
            return ZMK_INPUT_PROC_STOP;
        }
        dx = clamp16(sx);
        dy = clamp16(sy);
    } else if (event->code != PACKED_CODE) {
        return ZMK_INPUT_PROC_CONTINUE;
    } else if (event->value == 0) {
        /* Packed 0,0 = keepalive from the mouse (click guard). The driver
         * never reports zero motion, so this is never real movement. */
        ivymouse_click_guard_heard(true);
        return ZMK_INPUT_PROC_STOP;
    } else {
        ivymouse_click_guard_heard(false);
        dx = (int16_t)((uint32_t)event->value & 0xFFFF);
        dy = (int16_t)((uint32_t)event->value >> 16);
    }

    if (dx != 0 && dy != 0) {
        /* This event becomes X; Y is queued right behind it with the sync,
         * so both land in the same HID report. */
        event->code = INPUT_REL_X;
        event->value = dx;
        event->sync = false;
        int err = input_report(event->dev, INPUT_EV_REL, INPUT_REL_Y, dy, true, K_NO_WAIT);
        if (err) {
            /* Queue full: keep X and finish the report without Y. */
            LOG_WRN("xy unpack: could not queue Y (%d)", err);
            event->sync = true;
        }
    } else if (dy != 0) {
        event->code = INPUT_REL_Y;
        event->value = dy;
        event->sync = true;
    } else {
        event->code = INPUT_REL_X;
        event->value = dx;
        event->sync = true;
    }
    return ZMK_INPUT_PROC_CONTINUE;
}

static struct zmk_input_processor_driver_api unpack_api = {
    .handle_event = unpack_handle_event,
};

#define UNPACK_INST(n)                                                                             \
    DEVICE_DT_INST_DEFINE(n, NULL, NULL, NULL, NULL, POST_KERNEL,                                  \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &unpack_api);

DT_INST_FOREACH_STATUS_OKAY(UNPACK_INST)
#endif
