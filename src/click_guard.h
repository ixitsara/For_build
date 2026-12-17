/* Click guard and mouse->dongle link messages: see src/click_guard.c */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/input/input.h>

/*
 * Extra input events the mouse sends to the dongle through the normal
 * input-split path. The dongle's xy-unpack processor catches them and never
 * lets them reach the HID report.
 *
 *  STATE  value = 0xA5 << 24 | seq << 16 | session << 8 | pressed keys (bit 0..7)
 *         seq: changes with every state message (the dongle ignores it)
 *         session: changes every time the mouse starts (0 = old firmware)
 *         sent at once on every press/release, then every 20 ms while a
 *         button is held and every 250 ms otherwise (always 20 ms with
 *         CONFIG_IVYMOUSE_ESB_FH, as the dongle's heartbeat).
 *  STATS  value = ok/8 << 24 | failed << 16 | resends/4 << 8 | slowest ms
 *         (each byte saturates at 255), once a second.
 */
#define IVYMOUSE_LINK_CODE_STATE INPUT_REL_DIAL
#define IVYMOUSE_LINK_CODE_STATS INPUT_REL_RX
#define IVYMOUSE_LINK_STATE_MARK 0xA5u
/* Sensor numbers (CONFIG_PAW3395_LL_SENSOR_STATS), once a second:
 *  SENS1 value = reads/8 << 24 | motion reads/8 << 16 |
 *                longest read spacing in 50 us << 8 | slowest read in 2 us
 *  SENS2 value = SQUAL avg << 24 | SQUAL min << 16 | lift reads << 8 | errors
 * (each byte saturates at 255) */
/* Mouse running position: value = y << 16 | x (each mod 2^16). The dongle
 * turns it back into a delta, so a resent packet adds nothing. Must match
 * IVYMOUSE_LINK_CODE_POS in modules/split_esb/esb/peripheral.c. */
#define IVYMOUSE_LINK_CODE_POS 0x0c
/* USB frame sync numbers (CONFIG_IVYMOUSE_USB_SYNC + mouse link stats),
 * once a second: value = locked << 31 | good samples/8 (7 bit) << 24 |
 * rejected << 16 | average |error| in us << 8 | clock offset in 10 ppm
 * (signed). Each field saturates. */
#define IVYMOUSE_LINK_CODE_SYNC 0x0d
/* Battery measurement (debug, CONFIG_IVYMOUSE_MOUSE_LINK_STATS), each time
 * the mouse measures: value = charging << 31 | spread mV (7 bit) << 24 |
 * % << 16 | mV. charging = 1: USB power present, not measured. */
#define IVYMOUSE_LINK_CODE_BATT 0x0e
/* Mouse CPI in use (src/mouse_dpi.c): value = CPI */
#define IVYMOUSE_LINK_CODE_DPI 0x0f

/* Dongle settings interface (src/dongle_config.c) */
void ivymouse_config_mouse_dpi(uint32_t cpi);
#define IVYMOUSE_LINK_CODE_SENS1 INPUT_REL_Z
#define IVYMOUSE_LINK_CODE_SENS2 INPUT_REL_RZ
/* Dongle-internal (CONFIG_IVYMOUSE_DONGLE_SUM_MOTION): "summed motion is
 * waiting, take it now". Never sent over the radio. */
#define IVYMOUSE_LINK_CODE_SUM INPUT_REL_RY

#if IS_ENABLED(CONFIG_IVYMOUSE_CLICK_GUARD) && IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
/* Dongle: something arrived from the mouse. keepalive = an "I am still
 * here" message rather than motion. */
void ivymouse_click_guard_heard(bool keepalive);
/* Dongle: the mouse's own view of which keys are pressed. */
void ivymouse_click_guard_state(uint32_t value);
/* Dongle: the mouse's radio numbers for the last second. */
void ivymouse_click_guard_mouse_stats(uint32_t value);
/* Dongle: the mouse's sensor numbers (which = 1 or 2). */
void ivymouse_click_guard_sensor_stats(int which, uint32_t value);
/* Dongle with CONFIG_IVYMOUSE_DONGLE_SUM_MOTION: take (and clear) the summed
 * motion. Returns false when there is none. */
bool ivymouse_sum_take(int32_t *dx, int32_t *dy);
#else
static inline void ivymouse_click_guard_heard(bool keepalive) { (void)keepalive; }
static inline void ivymouse_click_guard_state(uint32_t value) { (void)value; }
static inline void ivymouse_click_guard_mouse_stats(uint32_t value) { (void)value; }
static inline void ivymouse_click_guard_sensor_stats(int which, uint32_t value) {
    (void)which;
    (void)value;
}
static inline bool ivymouse_sum_take(int32_t *dx, int32_t *dy) { return false; }
#endif
