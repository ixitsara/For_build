/*
 * Mouse: DPI (sensor CPI) set from the dongle's settings page.
 *
 * The dongle invokes the behavior "ivy_dpi" here over the split link with
 * param1 = CPI. This applies it to the PAW3395 (the driver takes its bus
 * lock, so it never collides with a motion read), saves it to flash a
 * moment later (one write per change, not per slider step), and reports
 * the CPI now in use back to the dongle:
 *   - right after a change
 *   - when the settings page asks (param1 = 0: CPI and battery)
 *   - without CONFIG_IVYMOUSE_BATT_ON_REQUEST also once after power-on
 *     and every CONFIG_IVYMOUSE_DPI_REPORT_S (one small packet)
 * A saved CPI is applied at power-on; without one the devicetree cpi stays.
 *
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT ivymouse_behavior_dpi

#include <stdlib.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/init.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/settings/settings.h>
#include <zephyr/logging/log.h>
#include <drivers/behavior.h>
#include <zmk/behavior.h>

#include "click_guard.h"

LOG_MODULE_REGISTER(ivymouse_dpi, CONFIG_ZMK_LOG_LEVEL);

#define SENSOR_NODE DT_NODELABEL(paw3395)
#define CPI_MIN 50
#define CPI_MAX 26000
#define CPI_STEP 50
#define PAW3395_ATTR_CPI 0 /* paw3395_ll.c PAW3395_LL_ATTR_CPI */

int zmk_split_esb_peripheral_send_input(uint16_t code, int32_t value);
#if IS_ENABLED(CONFIG_IVYMOUSE_BATT_NOTIFY)
void ivymouse_batt_report_request(void);
#endif

static const struct device *const sensor = DEVICE_DT_GET(SENSOR_NODE);

static uint32_t cpi_now = DT_PROP(SENSOR_NODE, cpi); /* in the sensor */
static uint32_t cpi_saved;                            /* in flash, 0 = none */
static uint32_t cpi_wanted;                           /* to apply, 0 = none */

static void report_now(void) {
    zmk_split_esb_peripheral_send_input(IVYMOUSE_LINK_CODE_DPI, (int32_t)cpi_now);
}

static void save_work_cb(struct k_work *work) {
    if (cpi_saved == cpi_now) {
        return;
    }
    int err = settings_save_one("ivy/dpi", &cpi_now, sizeof(cpi_now));
    if (err) {
        LOG_ERR("saving CPI failed: %d", err);
        return;
    }
    cpi_saved = cpi_now;
    LOG_INF("CPI %u saved", cpi_now);
}
static K_WORK_DELAYABLE_DEFINE(save_work, save_work_cb);

static void apply_work_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(apply_work, apply_work_cb);

static void apply_work_cb(struct k_work *work) {
    uint32_t want = cpi_wanted;
    if (want == 0) {
        return;
    }
    struct sensor_value v = {.val1 = (int32_t)want};
    int err = sensor_attr_set(sensor, SENSOR_CHAN_ALL, (enum sensor_attribute)PAW3395_ATTR_CPI, &v);
    if (err == -EBUSY) {
        /* sensor still starting up */
        k_work_reschedule(&apply_work, K_MSEC(200));
        return;
    }
    if (err) {
        LOG_ERR("setting CPI %u failed: %d", want, err);
    } else {
        cpi_now = want;
        LOG_INF("CPI %u", want);
        /* save after the slider has settled */
        k_work_reschedule(&save_work, K_SECONDS(2));
    }
    if (cpi_wanted == want) {
        cpi_wanted = 0;
    }
    report_now();
}

static void keep_work_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(keep_work, keep_work_cb);

static void keep_work_cb(struct k_work *work) {
    report_now();
    k_work_reschedule(&keep_work, K_SECONDS(CONFIG_IVYMOUSE_DPI_REPORT_S));
}

static int on_dpi_pressed(struct zmk_behavior_binding *binding,
                          struct zmk_behavior_binding_event event) {
    uint32_t cpi = binding->param1;
    if (cpi == 0) {
        /* status request from the settings page: CPI and battery */
        report_now();
#if IS_ENABLED(CONFIG_IVYMOUSE_BATT_NOTIFY)
        ivymouse_batt_report_request();
#endif
        return ZMK_BEHAVIOR_OPAQUE;
    }
    if (cpi < CPI_MIN || cpi > CPI_MAX) {
        LOG_WRN("CPI %u out of range", cpi);
        report_now();
        return ZMK_BEHAVIOR_OPAQUE;
    }
    cpi = (cpi + CPI_STEP / 2) / CPI_STEP * CPI_STEP;
    if (cpi == cpi_now && cpi_wanted == 0) {
        report_now(); /* the dongle asked again: confirm */
        return ZMK_BEHAVIOR_OPAQUE;
    }
    cpi_wanted = cpi;
    k_work_reschedule(&apply_work, K_NO_WAIT);
    return ZMK_BEHAVIOR_OPAQUE;
}

static int on_dpi_released(struct zmk_behavior_binding *binding,
                           struct zmk_behavior_binding_event event) {
    return ZMK_BEHAVIOR_OPAQUE;
}

static const struct behavior_driver_api dpi_api = {
    .binding_pressed = on_dpi_pressed,
    .binding_released = on_dpi_released,
    .locality = BEHAVIOR_LOCALITY_EVENT_SOURCE,
};

/* ---- saved CPI ---- */

static int dpi_settings_set(const char *name, size_t len, settings_read_cb read_cb, void *cb_arg) {
    if (strcmp(name, "dpi") != 0 || len != sizeof(uint32_t)) {
        return -ENOENT;
    }
    uint32_t v;
    if (read_cb(cb_arg, &v, sizeof(v)) == sizeof(v) && v >= CPI_MIN && v <= CPI_MAX) {
        cpi_saved = v;
    }
    return 0;
}

SETTINGS_STATIC_HANDLER_DEFINE(ivy_dpi, "ivy", NULL, dpi_settings_set, NULL, NULL);

static int dpi_init(void) {
    int err = settings_subsys_init();
    if (err == 0) {
        settings_load_subtree("ivy");
    } else {
        LOG_ERR("settings init failed: %d", err);
    }
    if (cpi_saved && cpi_saved != cpi_now) {
        cpi_wanted = cpi_saved;
        k_work_reschedule(&apply_work, K_SECONDS(1));
    }
#if !IS_ENABLED(CONFIG_IVYMOUSE_BATT_ON_REQUEST)
    /* first report once the radio link is up, then every
     * CONFIG_IVYMOUSE_DPI_REPORT_S. Gaming builds report only when the
     * settings page asks. */
    k_work_reschedule(&keep_work, K_SECONDS(3));
#endif
    return 0;
}

/* Settings and the saved CPI after the flash and sensor drivers are up */
SYS_INIT(dpi_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

#define IVY_DPI_INST(n)                                                                            \
    BEHAVIOR_DT_INST_DEFINE(n, NULL, NULL, NULL, NULL, POST_KERNEL,                                \
                            CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &dpi_api);

DT_INST_FOREACH_STATUS_OKAY(IVY_DPI_INST)
