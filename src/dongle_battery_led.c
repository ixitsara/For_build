/*
 * Dongle side: show the mouse battery level on an RGB LED, all the time.
 *
 *   >= 50 %        green
 *   20 .. 49 %     yellow (red + green)
 *   < 20 %         red, slow blink
 *   charging       blue (mouse on USB power)
 *   no mouse       off (no battery report for IVYMOUSE_BATT_LED_STALE_S)
 *
 * At power-up: red, green, blue for 0.3 s each (LED / colour check).
 *
 * Latency: GPIO, or (IVYMOUSE_BATT_LED_PWM) the chip's PWM hardware dimming
 * the LED with no CPU work at all. A steady colour costs nothing after it is
 * set; the red blink and the "mouse gone" check are one tiny work item a
 * second on the system work queue (a few microseconds). The motion path
 * (radio interrupt -> summed report -> USB) never touches any of it.
 *
 * LED pins: nodes batt_led_red / batt_led_green / batt_led_blue in the
 * dongle overlay (GPIO, full brightness), or with IVYMOUSE_BATT_LED_PWM the
 * board's red_pwm_led / green_pwm_led / blue_pwm_led (nRF52840 Dongle LD2),
 * dimmed to IVYMOUSE_BATT_LED_BRIGHTNESS %.
 *
 * SPDX-License-Identifier: MIT
 */

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/init.h>
#include <zephyr/logging/log.h>

#include <zmk/event_manager.h>
#include <zmk/events/battery_state_changed.h>

LOG_MODULE_REGISTER(ivymouse_led, CONFIG_ZMK_LOG_LEVEL);

#define LOW_PCT CONFIG_IVYMOUSE_BATT_LOW_PCT
#define CHARGING_LEVEL 101 /* sent by the mouse while on USB power */
#define TICK_MS 1000       /* red blink half-period and stale check */
#define BOOT_FLASH_MS 300

#if IS_ENABLED(CONFIG_IVYMOUSE_BATT_LED_PWM)
static const struct pwm_dt_spec led_r = PWM_DT_SPEC_GET(DT_NODELABEL(red_pwm_led));
/* Tested on the user's PCA10059: the board's green_pwm_led lights blue and
 * blue_pwm_led lights green (power-up check showed red, blue, green), so
 * the two are swapped here. */
static const struct pwm_dt_spec led_g = PWM_DT_SPEC_GET(DT_NODELABEL(blue_pwm_led));
static const struct pwm_dt_spec led_b = PWM_DT_SPEC_GET(DT_NODELABEL(green_pwm_led));
/* 2 kHz: no visible flicker even when dimmed (the board's 20 ms = 50 Hz would) */
#define PWM_PERIOD_NS PWM_USEC(500)
#define PWM_ON_NS (PWM_PERIOD_NS / 100 * CONFIG_IVYMOUSE_BATT_LED_BRIGHTNESS)

static void led_set(const struct pwm_dt_spec *led, bool on, bool half) {
    uint32_t pulse = on ? (half ? PWM_ON_NS / 2 : PWM_ON_NS) : 0;
    pwm_set(led->dev, led->channel, PWM_PERIOD_NS, pulse, led->flags);
}
#define led_ready(l) pwm_is_ready_dt(l)
#define led_init(l) ((void)(l))
#else
static const struct gpio_dt_spec led_r = GPIO_DT_SPEC_GET(DT_NODELABEL(batt_led_red), gpios);
static const struct gpio_dt_spec led_g = GPIO_DT_SPEC_GET(DT_NODELABEL(batt_led_green), gpios);
static const struct gpio_dt_spec led_b = GPIO_DT_SPEC_GET(DT_NODELABEL(batt_led_blue), gpios);

static void led_set(const struct gpio_dt_spec *led, bool on, bool half) {
    ARG_UNUSED(half);
    gpio_pin_set_dt(led, on);
}
#define led_ready(l) gpio_is_ready_dt(l)
#define led_init(l) gpio_pin_configure_dt(l, GPIO_OUTPUT_INACTIVE)
#endif

enum color { OFF = 0, RED = BIT(0), GREEN = BIT(1), BLUE = BIT(2), YELLOW = RED | GREEN };

static atomic_t level = ATOMIC_INIT(-1); /* last report, -1 = none */
static atomic_t heard_ms;                /* uptime of the last report */
static enum color shown = OFF;
static bool blink_on;
static bool boot_flash;

static void set_color(enum color c) {
    if (c == shown) {
        return;
    }
    shown = c;
    /* green looks much brighter than red: half of it for yellow */
    led_set(&led_r, c & RED, false);
    led_set(&led_g, c & GREEN, c == YELLOW);
    led_set(&led_b, c & BLUE, false);
}

static enum color wanted(void) {
    int lv = (int)atomic_get(&level);
    uint32_t age = k_uptime_get_32() - (uint32_t)atomic_get(&heard_ms);

    if (lv < 0 || age > CONFIG_IVYMOUSE_BATT_LED_STALE_S * 1000U) {
        return OFF;
    }
    if (lv >= CHARGING_LEVEL) {
        return BLUE;
    }
    if (lv >= 50) {
        return GREEN;
    }
    if (lv >= LOW_PCT) {
        return YELLOW;
    }
    blink_on = !blink_on;
    return blink_on ? RED : OFF;
}

static void tick_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(tick_work, tick_cb);

static uint8_t boot_step;

static void tick_cb(struct k_work *work) {
    if (boot_flash) {
        static const enum color seq[] = {RED, GREEN, BLUE};
        if (boot_step < ARRAY_SIZE(seq)) {
            set_color(seq[boot_step++]);
            k_work_schedule(&tick_work, K_MSEC(BOOT_FLASH_MS));
            return;
        }
        boot_flash = false;
    }
    set_color(wanted());
    k_work_schedule(&tick_work, K_MSEC(TICK_MS));
}

static int on_peripheral_battery(const zmk_event_t *eh) {
    const struct zmk_peripheral_battery_state_changed *ev =
        as_zmk_peripheral_battery_state_changed(eh);
    if (!ev) {
        return ZMK_EV_EVENT_BUBBLE;
    }
    int old = (int)atomic_set(&level, ev->state_of_charge);
    atomic_set(&heard_ms, (atomic_val_t)k_uptime_get_32());
    if (old != ev->state_of_charge) {
        LOG_INF("battery LED: mouse level %u%s", ev->state_of_charge,
                ev->state_of_charge >= CHARGING_LEVEL ? " (charging)" : "");
        if (!boot_flash) {
            k_work_reschedule(&tick_work, K_NO_WAIT); /* show it now */
        }
    }
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(ivymouse_led, on_peripheral_battery);
ZMK_SUBSCRIPTION(ivymouse_led, zmk_peripheral_battery_state_changed);

static int ivymouse_led_init(void) {
    if (!led_ready(&led_r) || !led_ready(&led_g) || !led_ready(&led_b)) {
        LOG_ERR("battery LED not ready");
        return -ENODEV;
    }
    led_init(&led_r);
    led_init(&led_g);
    led_init(&led_b);
    shown = YELLOW; /* force set_color(OFF) below to write all three */
    set_color(OFF);
#if IS_ENABLED(CONFIG_IVYMOUSE_BATT_LED_BOOT_FLASH)
    boot_flash = true;
    k_work_schedule(&tick_work, K_NO_WAIT);
#else
    k_work_schedule(&tick_work, K_MSEC(TICK_MS));
#endif
    return 0;
}

SYS_INIT(ivymouse_led_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
