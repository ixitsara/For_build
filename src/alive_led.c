/*
 * Mouse "I am on" blink on the board's own RGB LED (led0/led1/led2 aliases).
 *
 * - At power-on: one longer flash (CONFIG_IVYMOUSE_ALIVE_LED_BOOT_MS).
 * - Then a very short flash every CONFIG_IVYMOUSE_ALIVE_LED_PERIOD_MS while the
 *   mouse is running. Colour shows the battery: green >= 50 %, yellow
 *   20-49 %, red < 20 % (green when the battery is not measured).
 *
 * With CONFIG_IVYMOUSE_ALIVE_LED_BLUE_PWM: blue only, dimmed to
 * CONFIG_IVYMOUSE_ALIVE_LED_BRIGHTNESS % by the PWM hardware (node
 * ivy_led_blue). The PWM is stopped between blinks.
 *
 * Runs from the system work queue a few times a second at most; it does not
 * touch the sensor, buttons or radio. Average current ~5 uA.
 *
 * SPDX-License-Identifier: MIT
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/init.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(ivymouse_alive_led, CONFIG_ZMK_LOG_LEVEL);

#if IS_ENABLED(CONFIG_IVYMOUSE_ALIVE_LED_BLUE_PWM)
static const struct pwm_dt_spec led_pwm = PWM_DT_SPEC_GET(DT_NODELABEL(ivy_led_blue));
#define PWM_PERIOD_NS PWM_USEC(500)
#define PWM_ON_NS (PWM_PERIOD_NS / 100 * CONFIG_IVYMOUSE_ALIVE_LED_BRIGHTNESS)

static void blue(bool on) {
    /* pulse 0 = constant off: the nRF PWM driver stops the peripheral */
    pwm_set(led_pwm.dev, led_pwm.channel, PWM_PERIOD_NS, on ? PWM_ON_NS : 0, led_pwm.flags);
}
static void colour_on(void) { blue(true); }
static void off_cb(struct k_work *work) { blue(false); }
#else
static const struct gpio_dt_spec led_red = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static const struct gpio_dt_spec led_green = GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios);
static const struct gpio_dt_spec led_blue = GPIO_DT_SPEC_GET(DT_ALIAS(led2), gpios);

#ifdef CONFIG_IVYMOUSE_BATT_LOW_PCT
#define LOW_PCT CONFIG_IVYMOUSE_BATT_LOW_PCT
#else
#define LOW_PCT 20
#endif

/* Battery level in %, or -1 when unknown. src/battery_notify.c provides the
 * real one when battery measuring is on. */
__weak int ivymouse_battery_pct(void) { return -1; }

static void leds(bool r, bool g, bool b) {
    gpio_pin_set_dt(&led_red, r);
    gpio_pin_set_dt(&led_green, g);
    gpio_pin_set_dt(&led_blue, b);
}

static void colour_on(void) {
    int pct = ivymouse_battery_pct();

    if (pct < 0 || pct >= 50) {
        leds(false, true, false);
    } else if (pct >= LOW_PCT) {
        leds(true, true, false);
    } else {
        leds(true, false, false);
    }
}

static void off_cb(struct k_work *work) { leds(false, false, false); }
#endif /* CONFIG_IVYMOUSE_ALIVE_LED_BLUE_PWM */
static K_WORK_DELAYABLE_DEFINE(off_work, off_cb);

static void blink_cb(struct k_work *work) {
    colour_on();
    k_work_reschedule(&off_work, K_MSEC(CONFIG_IVYMOUSE_ALIVE_LED_ON_MS));
    k_work_reschedule(k_work_delayable_from_work(work),
                      K_MSEC(CONFIG_IVYMOUSE_ALIVE_LED_PERIOD_MS));
}
static K_WORK_DELAYABLE_DEFINE(blink_work, blink_cb);

static int alive_led_init(void) {
#if IS_ENABLED(CONFIG_IVYMOUSE_ALIVE_LED_BLUE_PWM)
    if (!pwm_is_ready_dt(&led_pwm)) {
        LOG_ERR("blue PWM LED not ready");
        return -ENODEV;
    }
    blue(false);
#else
    const struct gpio_dt_spec *all[] = {&led_red, &led_green, &led_blue};

    for (size_t i = 0; i < ARRAY_SIZE(all); i++) {
        if (!gpio_is_ready_dt(all[i])) {
            LOG_ERR("LED not ready");
            return -ENODEV;
        }
        gpio_pin_configure_dt(all[i], GPIO_OUTPUT_INACTIVE);
    }
#endif

    /* Power-on flash, then the periodic blink */
    colour_on();
    k_work_reschedule(&off_work, K_MSEC(CONFIG_IVYMOUSE_ALIVE_LED_BOOT_MS));
    k_work_reschedule(&blink_work, K_MSEC(CONFIG_IVYMOUSE_ALIVE_LED_PERIOD_MS));
    return 0;
}

SYS_INIT(alive_led_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
