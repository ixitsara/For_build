/*
 * kscan driver for SPDT switches wired NO + NC (e.g. Huano 3-pin mouse
 * switches), read as an SR latch:
 *
 *   released --(NO touches GND)--> pressed --(NC touches GND)--> released
 *
 * Bounce only ever happens on the contact the lever just hit, and that is
 * the one we stop listening to, so there is no debounce delay at all.
 *
 * Only the contact we wait for has its pull-up on; the other one is
 * disconnected. The contact the lever rests on is therefore never pulled up,
 * so the switches draw no current, pressed or released.
 *
 * Interrupts are level-triggered (nRF SENSE): no GPIOTE channels used and no
 * edge can be missed while re-arming.
 *
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT ivymouse_kscan_spdt

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/kscan.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(ivymouse_spdt, CONFIG_ZMK_LOG_LEVEL);

#define SETTLE_US 10        /* pull-up charge time before reading a contact */
#define FAULT_RETRY_MS 10   /* both contacts closed: poll instead of IRQ storm */
#define MAX_FLIPS 4

/* Clicks get their own high-priority work queue instead of waiting behind
 * whatever else is queued on the system work queue. */
K_THREAD_STACK_DEFINE(spdt_wq_stack, 1024);
static struct k_work_q spdt_wq;
static bool spdt_wq_started;

struct spdt_pin_cb {
    struct gpio_callback cb;
    const struct gpio_dt_spec *spec;
    struct k_work_delayable *work;
};

struct spdt_config {
    const struct gpio_dt_spec *no;
    const struct gpio_dt_spec *nc;
    size_t count;
};

struct spdt_data {
    const struct device *dev;
    kscan_callback_t callback;
    struct k_work_delayable work;
    struct spdt_pin_cb *cbs; /* 2 per switch: [2i] = NO, [2i+1] = NC */
    bool *pressed;
    bool enabled;
};

static const struct gpio_dt_spec *watched(const struct spdt_config *cfg, size_t i, bool pressed) {
    return pressed ? &cfg->nc[i] : &cfg->no[i];
}

static const struct gpio_dt_spec *resting(const struct spdt_config *cfg, size_t i, bool pressed) {
    return pressed ? &cfg->no[i] : &cfg->nc[i];
}

/* Input buffer and pull-up both off. Not gpio_pin_configure_dt(): that would
 * add the devicetree pull-up back. */
static void disconnect(const struct gpio_dt_spec *spec) {
    gpio_pin_configure(spec->port, spec->pin, GPIO_DISCONNECTED);
}

/* Listen only for the contact that ends the current state. */
static void arm(const struct device *dev, size_t i) {
    const struct spdt_config *cfg = dev->config;
    struct spdt_data *data = dev->data;
    const struct gpio_dt_spec *w = watched(cfg, i, data->pressed[i]);
    const struct gpio_dt_spec *r = resting(cfg, i, data->pressed[i]);

    gpio_pin_interrupt_configure_dt(r, GPIO_INT_DISABLE);
    disconnect(r);
    gpio_pin_configure_dt(w, GPIO_INPUT); /* pull-up from the devicetree flags */
    k_busy_wait(SETTLE_US);
    gpio_pin_interrupt_configure_dt(w, GPIO_INT_LEVEL_ACTIVE);
}

static void spdt_pin_isr(const struct device *port, struct gpio_callback *cb, uint32_t pins) {
    struct spdt_pin_cb *pc = CONTAINER_OF(cb, struct spdt_pin_cb, cb);

    ARG_UNUSED(port);
    ARG_UNUSED(pins);
    /* Level interrupt: silence it until the work item has handled it. */
    gpio_pin_interrupt_configure_dt(pc->spec, GPIO_INT_DISABLE);
    k_work_reschedule_for_queue(&spdt_wq, pc->work, K_NO_WAIT);
}

static void spdt_work(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct spdt_data *data = CONTAINER_OF(dwork, struct spdt_data, work);
    const struct device *dev = data->dev;
    const struct spdt_config *cfg = dev->config;

    if (!data->enabled) {
        return;
    }

    for (size_t i = 0; i < cfg->count; i++) {
        int flips = 0;

        /* Watched contact closed = the lever reached the other side. */
        while (gpio_pin_get_dt(watched(cfg, i, data->pressed[i])) > 0) {
            if (++flips > MAX_FLIPS) {
                break;
            }
            data->pressed[i] = !data->pressed[i];
            if (data->callback) {
                data->callback(dev, 0, i, data->pressed[i]);
            }
            arm(dev, i);
        }

        if (flips > MAX_FLIPS) {
            /* Both contacts read closed (wiring fault): retry later. */
            LOG_WRN("switch %u: NO and NC both closed", (unsigned int)i);
            k_work_reschedule_for_queue(&spdt_wq, &data->work, K_MSEC(FAULT_RETRY_MS));
            continue;
        }
        arm(dev, i);
    }
}

static int spdt_configure(const struct device *dev, kscan_callback_t callback) {
    struct spdt_data *data = dev->data;

    if (!callback) {
        return -EINVAL;
    }
    data->callback = callback;
    return 0;
}

static int spdt_enable(const struct device *dev) {
    const struct spdt_config *cfg = dev->config;
    struct spdt_data *data = dev->data;

    /* Start from the real lever position. */
    for (size_t i = 0; i < cfg->count; i++) {
        gpio_pin_configure_dt(&cfg->no[i], GPIO_INPUT);
        k_busy_wait(SETTLE_US);
        data->pressed[i] = gpio_pin_get_dt(&cfg->no[i]) > 0;
        if (data->pressed[i] && data->callback) {
            data->callback(dev, 0, i, true);
        }
        arm(dev, i);
    }
    data->enabled = true;
    return 0;
}

static int spdt_disable(const struct device *dev) {
    const struct spdt_config *cfg = dev->config;
    struct spdt_data *data = dev->data;

    data->enabled = false;
    for (size_t i = 0; i < cfg->count; i++) {
        gpio_pin_interrupt_configure_dt(&cfg->no[i], GPIO_INT_DISABLE);
        gpio_pin_interrupt_configure_dt(&cfg->nc[i], GPIO_INT_DISABLE);
    }
    k_work_cancel_delayable(&data->work);
    return 0;
}

static int spdt_init(const struct device *dev) {
    const struct spdt_config *cfg = dev->config;
    struct spdt_data *data = dev->data;

    if (!spdt_wq_started) {
        k_work_queue_start(&spdt_wq, spdt_wq_stack, K_THREAD_STACK_SIZEOF(spdt_wq_stack),
                           CONFIG_IVYMOUSE_KSCAN_SPDT_WQ_PRIORITY, NULL);
        k_thread_name_set(&spdt_wq.thread, "spdt_wq");
        spdt_wq_started = true;
    }

    data->dev = dev;
    k_work_init_delayable(&data->work, spdt_work);

    for (size_t i = 0; i < cfg->count; i++) {
        const struct gpio_dt_spec *pins[2] = {&cfg->no[i], &cfg->nc[i]};

        for (size_t p = 0; p < 2; p++) {
            struct spdt_pin_cb *pc = &data->cbs[2 * i + p];
            int err;

            if (!gpio_is_ready_dt(pins[p])) {
                LOG_ERR("GPIO port not ready");
                return -ENODEV;
            }
            disconnect(pins[p]);
            pc->spec = pins[p];
            pc->work = &data->work;
            gpio_init_callback(&pc->cb, spdt_pin_isr, BIT(pins[p]->pin));
            err = gpio_add_callback(pins[p]->port, &pc->cb);
            if (err) {
                LOG_ERR("gpio_add_callback failed: %d", err);
                return err;
            }
        }
    }
    return 0;
}

static const struct kscan_driver_api spdt_api = {
    .config = spdt_configure,
    .enable_callback = spdt_enable,
    .disable_callback = spdt_disable,
};

#define SPDT_SPEC(node_id, prop, idx) GPIO_DT_SPEC_GET_BY_IDX(node_id, prop, idx)
#define SPDT_COUNT(n) DT_INST_PROP_LEN(n, no_gpios)

#define SPDT_INST(n)                                                                               \
    BUILD_ASSERT(DT_INST_PROP_LEN(n, no_gpios) == DT_INST_PROP_LEN(n, nc_gpios),                  \
                 "no-gpios and nc-gpios must list the same number of switches");                  \
    static const struct gpio_dt_spec spdt_no_##n[] = {                                             \
        DT_INST_FOREACH_PROP_ELEM_SEP(n, no_gpios, SPDT_SPEC, (, ))};                              \
    static const struct gpio_dt_spec spdt_nc_##n[] = {                                             \
        DT_INST_FOREACH_PROP_ELEM_SEP(n, nc_gpios, SPDT_SPEC, (, ))};                              \
    static struct spdt_pin_cb spdt_cbs_##n[2 * SPDT_COUNT(n)];                                     \
    static bool spdt_pressed_##n[SPDT_COUNT(n)];                                                   \
    static const struct spdt_config spdt_config_##n = {                                            \
        .no = spdt_no_##n,                                                                         \
        .nc = spdt_nc_##n,                                                                         \
        .count = SPDT_COUNT(n),                                                                    \
    };                                                                                             \
    static struct spdt_data spdt_data_##n = {                                                      \
        .cbs = spdt_cbs_##n,                                                                       \
        .pressed = spdt_pressed_##n,                                                               \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(n, spdt_init, NULL, &spdt_data_##n, &spdt_config_##n, POST_KERNEL,       \
                          CONFIG_KSCAN_INIT_PRIORITY, &spdt_api);

DT_INST_FOREACH_STATUS_OKAY(SPDT_INST)
