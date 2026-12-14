/*
 * Low-latency PAW3395 input driver for ZMK
 *
 * Drop-in replacement for the wrapper in badjeff/zmk-paw3395-driver
 * (same devicetree binding "pixart,paw3395", same PixArt static library),
 * rewritten for wired 1000 Hz use:
 *
 *  - Motion is never thrown away. The sensor accumulates delta in its own
 *    registers, so instead of reading on every motion IRQ and pushing every
 *    sample into ZMK's input queue (which overflows at high frame rates and
 *    silently drops movement with K_NO_WAIT), we read at most once per HID
 *    report interval and let the sensor do the accumulation.
 *  - The first motion after a pause is read and reported immediately
 *    (no added latency); subsequent reads are paced to the USB poll interval
 *    so the input queue never builds a backlog (= no growing lag).
 *  - Runs on a dedicated high-priority work queue instead of the shared
 *    system work queue, so keyscan/debounce/other ZMK work cannot delay
 *    sensor reads.
 *  - All SPI access is serialised with a mutex (IRQ path, activity
 *    handler and runtime CPI changes can no longer collide on the bus).
 *
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT pixart_paw3395

#include <stdarg.h>
#include <stdio.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/input/input.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include <zmk/event_manager.h>
#include <zmk/events/activity_state_changed.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(paw3395_ll, CONFIG_PAW3395_LL_LOG_LEVEL);

/* PixArt static library (shipped by badjeff/zmk-paw3395-driver) */
#include "paw3395/include/paw3395.h"

#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC)
#include "usb_sync.h"

/* With USB frame sync, reads go on the PC's 1 ms frame grid (usb_sync.c).
 * A read is never closer than half a frame to the previous one, and the
 * first read after a pause goes out at once (no added latency). */
#define SYNC_MIN_GAP_TICKS ((int64_t)CONFIG_SYS_CLOCK_TICKS_PER_SEC / 2000)
#define SYNC_RESTART_TICKS ((int64_t)CONFIG_SYS_CLOCK_TICKS_PER_SEC * 3 / 1000)
/* Motion that shows up shortly after this frame's slot, when the slot had
 * nothing to read (slow movement), is read at once: it still makes this
 * frame's USB poll, where waiting for the next slot would cost a frame. */
#define SYNC_LATE_TICKS ((int64_t)CONFIG_SYS_CLOCK_TICKS_PER_SEC * \
                         CONFIG_IVYMOUSE_USB_SYNC_LATE_US / 1000000)
#endif

/* Runtime attribute, kept compatible with the original driver */
#define PAW3395_LL_ATTR_CPI 0 /* == PAW3395_ATTR_CPI */

/* ------------------------------------------------------------------------ */
/* Logger hooks required by the static library                              */

void paw3395_lib_log_err(const char *fmt, ...) {
#if CONFIG_PAW3395_LL_LOG_LEVEL >= LOG_LEVEL_ERR
    char buf[96];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    LOG_ERR("lib: %s", buf);
#else
    ARG_UNUSED(fmt);
#endif
}

void paw3395_lib_log_inf(const char *fmt, ...) {
#if CONFIG_PAW3395_LL_LOG_LEVEL >= LOG_LEVEL_INF
    char buf[96];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    LOG_INF("lib: %s", buf);
#else
    ARG_UNUSED(fmt);
#endif
}

/* ------------------------------------------------------------------------ */
/* Dedicated work queue                                                     */

K_THREAD_STACK_DEFINE(paw3395_ll_wq_stack, CONFIG_PAW3395_LL_WORKQUEUE_STACK_SIZE);
static struct k_work_q paw3395_ll_wq;
static bool paw3395_ll_wq_started;

/* ------------------------------------------------------------------------ */

struct paw3395_ll_config {
    struct spi_dt_spec spi;
    struct gpio_dt_spec irq_gpio;
    uint32_t cpi;
    bool swap_xy;
    bool inv_x;
    bool inv_y;
    bool force_awake;
    uint16_t evt_type;
    uint16_t x_input_code;
    uint16_t y_input_code;
};

enum init_step {
    INIT_STEP_POWER_UP,
    INIT_STEP_FW_LOAD,
    INIT_STEP_CONFIGURE,
    INIT_STEP_COUNT,
};

static const uint16_t init_delay_ms[INIT_STEP_COUNT] = {
    [INIT_STEP_POWER_UP] = 50 + CONFIG_PAW3395_LL_INIT_POWER_UP_EXTRA_DELAY_MS,
    [INIT_STEP_FW_LOAD] = 5,
    [INIT_STEP_CONFIGURE] = 1,
};

struct paw3395_ll_data {
    const struct device *dev;
    struct k_mutex bus_lock;

    struct gpio_callback irq_cb;
    struct k_work_delayable read_work;
    struct k_work_delayable init_work;
    struct k_work perf_work;

    uint32_t last_report_cyc;
#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC)
    int64_t last_read_ticks;
#endif
    uint8_t init_step;
    atomic_t perf_wanted;
    bool ready;
};

/* Minimum spacing between two reports, in hardware cycles (rounded up so we
 * can never out-run the host's poll interval and build a queue backlog). */
#define REPORT_INTERVAL_CYC                                                                        \
    ((uint32_t)k_us_to_cyc_ceil32(CONFIG_PAW3395_LL_REPORT_INTERVAL_US))

/* ------------------------------------------------------------------------ */

static inline int motion_irq_set(const struct device *dev, bool en) {
    const struct paw3395_ll_config *cfg = dev->config;
    return gpio_pin_interrupt_configure_dt(&cfg->irq_gpio,
                                           en ? GPIO_INT_LEVEL_ACTIVE : GPIO_INT_DISABLE);
}

static int set_performance_locked(const struct device *dev, bool enable) {
    const struct paw3395_ll_config *cfg = dev->config;
    if (!cfg->force_awake) {
        return 0;
    }
    int err = paw3395_lib_set_performance(&cfg->spi, enable);
    if (err) {
        LOG_ERR("set_performance(%d) failed: %d", enable, err);
    }
    return err;
}

/* ---- motion path ------------------------------------------------------- */

#if IS_ENABLED(CONFIG_PAW3395_LL_RATE_LOG)
/* Once a second: how many burst reads ran and how many motion reports were
 * sent. reports/s is the polling rate the firmware delivers while moving. */
static void rate_log(bool reported) {
    static uint32_t reads, reports, max_gap_us;
    static uint32_t prev_cyc;
    static int64_t window_start;
    uint32_t now_cyc = k_cycle_get_32();
    int64_t now = k_uptime_get();

    reads++;
    if (reported) {
        uint32_t gap = k_cyc_to_us_floor32(now_cyc - prev_cyc);
        if (reports > 0 && gap > max_gap_us) {
            max_gap_us = gap;
        }
        prev_cyc = now_cyc;
        reports++;
    }
    if (now - window_start >= 1000) {
        if (reports > 0) {
            LOG_INF("rate: %u reports/s, %u reads/s, longest gap %u us", reports, reads,
                    max_gap_us);
        }
        reads = reports = max_gap_us = 0;
        window_start = now;
    }
}
#define RATE_LOG(reported) rate_log(reported)
#else
#define RATE_LOG(reported)
#endif

#if IS_ENABLED(CONFIG_PAW3395_LL_SENSOR_STATS)
#include "paw3395_ll_stats.h"

/*
 * Full motion burst layout (PixArt): 0 Motion, 1 Observation, 2-3 Delta X,
 * 4-5 Delta Y, 6 SQUAL, 7 RawData_Sum, 8 Max_Raw, 9 Min_Raw, 10-11 Shutter.
 * Normally only the first 6 bytes are read; with stats on, all 12.
 */
#define BURST_LEN 12
#define BURST_SQUAL_POS 6
#define MOTION_LIFT_BIT BIT(3)

static struct k_spinlock sstats_lock;
static struct paw3395_ll_stats sstats = {.squal_min = 255};
static uint32_t sstats_prev_cyc;
static bool sstats_prev_motion;

void paw3395_ll_take_stats(struct paw3395_ll_stats *out) {
    k_spinlock_key_t key = k_spin_lock(&sstats_lock);
    *out = sstats;
    sstats = (struct paw3395_ll_stats){.squal_min = 255};
    k_spin_unlock(&sstats_lock, key);
}

static void sensor_stats(uint32_t start_cyc, uint32_t end_cyc, int err, const uint8_t *buf,
                         bool motion) {
    k_spinlock_key_t key = k_spin_lock(&sstats_lock);
    uint32_t read_us = k_cyc_to_us_floor32(end_cyc - start_cyc);

    sstats.reads++;
    if (read_us > sstats.max_read_us) {
        sstats.max_read_us = read_us;
    }
    if (err) {
        sstats.errors++;
    } else {
        if (sstats_prev_motion) {
            uint32_t iv = k_cyc_to_us_floor32(start_cyc - sstats_prev_cyc);
            if (iv > sstats.max_interval_us && iv < 1000000U) {
                sstats.max_interval_us = iv;
            }
        }
        if (buf[0] & MOTION_LIFT_BIT) {
            sstats.lift_reads++;
        }
        if (motion) {
            sstats.motion_reads++;
            sstats.squal_sum += buf[BURST_SQUAL_POS];
            sstats.squal_n++;
            if (buf[BURST_SQUAL_POS] < sstats.squal_min) {
                sstats.squal_min = buf[BURST_SQUAL_POS];
            }
        }
    }
    sstats_prev_cyc = start_cyc;
    sstats_prev_motion = motion;
    k_spin_unlock(&sstats_lock, key);
}
#else
#define BURST_LEN PAW3395_BURST_SIZE
#endif

#if IS_ENABLED(CONFIG_PAW3395_LL_FAST_BURST)
/*
 * Same SPI sequence as paw3395_lib_motion_burst_read() (address 0x16 with CS
 * held, tSRAD wait, read, release), but the 1-2 us waits are busy-waits.
 * The library uses k_usleep() for them, and each of its five sleeps rounds up
 * to whole kernel ticks (~30 us at 32768 Hz) plus a reschedule, which made one
 * read take several hundred microseconds.
 */
static int motion_burst_read(const struct spi_dt_spec *spi, uint8_t *buf, size_t len) {
    uint8_t addr = 0x16; /* Motion_Burst */
    const struct spi_buf tx_buf = {.buf = &addr, .len = 1};
    const struct spi_buf_set tx = {.buffers = &tx_buf, .count = 1};
    const struct spi_buf rx_buf = {.buf = buf, .len = len};
    const struct spi_buf_set rx = {.buffers = &rx_buf, .count = 1};
    int err;

    k_busy_wait(1);
    err = spi_write_dt(spi, &tx);
    if (err) {
        spi_release_dt(spi);
        return err;
    }
    k_busy_wait(2); /* tSRAD_MOTBR */
    err = spi_read_dt(spi, &rx);
    k_busy_wait(2);
    spi_release_dt(spi); /* CS high ends the burst */
    k_busy_wait(1);
    return err;
}
#else
#define motion_burst_read(spi, buf, len) paw3395_lib_motion_burst_read(spi, buf, len)
#endif

static void read_and_report(const struct device *dev) {
    struct paw3395_ll_data *data = dev->data;
    const struct paw3395_ll_config *cfg = dev->config;
    uint8_t buf[BURST_LEN] = {0};

    /* Pace from the START of each read, so the time the read itself takes
     * is part of the interval instead of being added on top of it. */
    data->last_report_cyc = k_cycle_get_32();
#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC)
    {
        /* 64-bit, also read by the sensor IRQ */
        unsigned int key = irq_lock();
        data->last_read_ticks = k_uptime_ticks();
        irq_unlock(key);
    }
#endif

    k_mutex_lock(&data->bus_lock, K_FOREVER);
    int err = motion_burst_read(&cfg->spi, buf, sizeof(buf));
    k_mutex_unlock(&data->bus_lock);

    int16_t dx = err ? 0 : (int16_t)sys_get_le16(&buf[PAW3395_DX_POS]);
    int16_t dy = err ? 0 : (int16_t)sys_get_le16(&buf[PAW3395_DY_POS]);

#if IS_ENABLED(CONFIG_PAW3395_LL_SENSOR_STATS)
    sensor_stats(data->last_report_cyc, k_cycle_get_32(), err, buf, dx != 0 || dy != 0);
#endif

    if (err) {
        LOG_ERR("burst read failed: %d", err);
        return;
    }

    if (dx == 0 && dy == 0) {
        RATE_LOG(false);
        return;
    }
    RATE_LOG(true);

    if (dx != 0) {
        input_report(dev, cfg->evt_type, cfg->x_input_code, dx, dy == 0, K_FOREVER);
    }
    if (dy != 0) {
        input_report(dev, cfg->evt_type, cfg->y_input_code, dy, true, K_FOREVER);
    }
}

static void read_work_cb(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct paw3395_ll_data *data = CONTAINER_OF(dwork, struct paw3395_ll_data, read_work);
    const struct device *dev = data->dev;

    read_and_report(dev);

    /* Level interrupt: fires again immediately if the sensor already has
     * new motion, which then gets paced by the scheduling below. */
    motion_irq_set(dev, true);
}

static void irq_cb(const struct device *port, struct gpio_callback *cb, uint32_t pins) {
    struct paw3395_ll_data *data = CONTAINER_OF(cb, struct paw3395_ll_data, irq_cb);
    const struct device *dev = data->dev;

    motion_irq_set(dev, false);

#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC)
    {
        int64_t now = k_uptime_ticks();
        int64_t since = now - data->last_read_ticks;
        int64_t slot;

        if (since > SYNC_RESTART_TICKS) {
            /* Start of a movement: read now. */
            k_work_reschedule_for_queue(&paw3395_ll_wq, &data->read_work, K_NO_WAIT);
            return;
        }
        if (ivymouse_usb_sync_slot_floor(now, &slot) && data->last_read_ticks < slot &&
            now - slot <= SYNC_LATE_TICKS) {
            /* This frame's slot passed without a read: this read takes its
             * place (still one read per frame). */
            k_work_reschedule_for_queue(&paw3395_ll_wq, &data->read_work, K_NO_WAIT);
            return;
        }
        if (ivymouse_usb_sync_slot_after(MAX(now, data->last_read_ticks + SYNC_MIN_GAP_TICKS),
                                       &slot)) {
            /* Sensor keeps accumulating delta until we read it: nothing lost. */
            k_work_reschedule_for_queue(&paw3395_ll_wq, &data->read_work,
                                        slot <= now ? K_NO_WAIT : K_TIMEOUT_ABS_TICKS(slot));
            return;
        }
        /* Not locked to the PC (old dongle, no USB): pace as before. */
    }
#endif

    k_timeout_t delay = K_NO_WAIT;
#if CONFIG_PAW3395_LL_REPORT_INTERVAL_US > 0
    uint32_t elapsed = k_cycle_get_32() - data->last_report_cyc;
    /* A kernel timeout always runs up to one tick late, so ask for one
     * tick less; otherwise every interval comes out ~30 us long. */
    if (elapsed + 1 < REPORT_INTERVAL_CYC) {
        /* Sensor keeps accumulating delta until we read it: nothing lost. */
        delay = K_CYC(REPORT_INTERVAL_CYC - elapsed - 1);
    }
#endif
    k_work_reschedule_for_queue(&paw3395_ll_wq, &data->read_work, delay);
}

/* ---- init sequence ----------------------------------------------------- */

static int init_power_up(const struct device *dev) {
    const struct paw3395_ll_config *cfg = dev->config;
    return paw3395_lib_power_up_reset(&cfg->spi);
}

static int init_fw_load(const struct device *dev) {
    const struct paw3395_ll_config *cfg = dev->config;
    int err = paw3395_lib_verify_product_id(&cfg->spi);
    if (err) {
        LOG_ERR("product id mismatch (check SPI wiring / CS / mode): %d", err);
        return -EIO;
    }
    err = paw3395_lib_power_up_init_regs(&cfg->spi);
    if (err) {
        return err;
    }
    return paw3395_lib_clear_motion_pin_state(&cfg->spi);
}

static int init_configure(const struct device *dev) {
    const struct paw3395_ll_config *cfg = dev->config;
    int err;

#if IS_ENABLED(CONFIG_PAW3395_LL_OP_MODE_CORDED_GAMING)
    err = paw3395_lib_set_op_mode_corded_gaming(&cfg->spi);
#elif IS_ENABLED(CONFIG_PAW3395_LL_OP_MODE_OFFICE)
    err = paw3395_lib_set_op_mode_office(&cfg->spi);
#elif IS_ENABLED(CONFIG_PAW3395_LL_OP_MODE_LOW_POWER)
    err = paw3395_lib_set_op_mode_low_power(&cfg->spi);
#else
    err = paw3395_lib_set_op_mode_high_performance(&cfg->spi);
#endif
    if (err < 0) {
        LOG_ERR("set op mode failed: %d", err);
        return err;
    }

    set_performance_locked(dev, true);

    err = paw3395_lib_set_cpi(&cfg->spi, cfg->cpi);
    if (err < 0) {
        LOG_ERR("set cpi failed: %d", err);
        return err;
    }

    err = paw3395_lib_set_axis(&cfg->spi, cfg->swap_xy, cfg->inv_x, cfg->inv_y);
    if (err < 0) {
        LOG_ERR("set axis failed: %d", err);
        return err;
    }

    /* Drop anything that accumulated during configuration. */
    uint8_t buf[PAW3395_BURST_SIZE];
    (void)paw3395_lib_motion_burst_read(&cfg->spi, buf, sizeof(buf));
    return 0;
}

static int (*const init_fn[INIT_STEP_COUNT])(const struct device *) = {
    [INIT_STEP_POWER_UP] = init_power_up,
    [INIT_STEP_FW_LOAD] = init_fw_load,
    [INIT_STEP_CONFIGURE] = init_configure,
};

/* ---- optional sensor status on the board's own RGB LED (debug builds) ----
 *   blue  = starting up
 *   red   = sensor does not answer (power, RESET pin or SPI wiring)
 *   green = sensor initialised and running
 */
#if IS_ENABLED(CONFIG_PAW3395_LL_STATUS_LED)
static const struct gpio_dt_spec status_led[3] = {
    GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios), /* red */
    GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios), /* green */
    GPIO_DT_SPEC_GET(DT_ALIAS(led2), gpios), /* blue */
};

static void status_led_show(int idx) {
    static bool configured;

    for (int i = 0; i < 3; i++) {
        if (!configured) {
            gpio_pin_configure_dt(&status_led[i], GPIO_OUTPUT_INACTIVE);
        }
        gpio_pin_set_dt(&status_led[i], i == idx);
    }
    configured = true;
}
#define STATUS_STARTING() status_led_show(2)
#define STATUS_FAILED() status_led_show(0)
#define STATUS_READY() status_led_show(1)
#else
#define STATUS_STARTING()
#define STATUS_FAILED()
#define STATUS_READY()
#endif

static void init_work_cb(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct paw3395_ll_data *data = CONTAINER_OF(dwork, struct paw3395_ll_data, init_work);
    const struct device *dev = data->dev;

    k_mutex_lock(&data->bus_lock, K_FOREVER);
    int err = init_fn[data->init_step](dev);
    k_mutex_unlock(&data->bus_lock);

    if (err) {
        LOG_ERR("init step %d failed (%d), retrying from power-up in 500 ms", data->init_step,
                err);
        STATUS_FAILED();
        data->init_step = INIT_STEP_POWER_UP;
        k_work_reschedule_for_queue(&paw3395_ll_wq, &data->init_work, K_MSEC(500));
        return;
    }

    data->init_step++;
    if (data->init_step < INIT_STEP_COUNT) {
        k_work_reschedule_for_queue(&paw3395_ll_wq, &data->init_work,
                                    K_MSEC(init_delay_ms[data->init_step]));
        return;
    }

    data->ready = true;
    data->last_report_cyc = k_cycle_get_32() - REPORT_INTERVAL_CYC;
#if IS_ENABLED(CONFIG_IVYMOUSE_USB_SYNC)
    data->last_read_ticks = k_uptime_ticks() - SYNC_RESTART_TICKS - 1;
#endif
    LOG_INF("PAW3395 ready");
    STATUS_READY();
    motion_irq_set(dev, true);
}

/* ---- performance mode following ZMK activity --------------------------- */

static void perf_work_cb(struct k_work *work) {
    struct paw3395_ll_data *data = CONTAINER_OF(work, struct paw3395_ll_data, perf_work);
    if (!data->ready) {
        return;
    }
    k_mutex_lock(&data->bus_lock, K_FOREVER);
    set_performance_locked(data->dev, atomic_get(&data->perf_wanted) != 0);
    k_mutex_unlock(&data->bus_lock);
}

/* ---- sensor API (runtime CPI) ------------------------------------------ */

static int paw3395_ll_attr_set(const struct device *dev, enum sensor_channel chan,
                               enum sensor_attribute attr, const struct sensor_value *val) {
    struct paw3395_ll_data *data = dev->data;
    const struct paw3395_ll_config *cfg = dev->config;

    if (chan != SENSOR_CHAN_ALL) {
        return -ENOTSUP;
    }
    if (!data->ready) {
        return -EBUSY;
    }
    if ((uint32_t)attr != PAW3395_LL_ATTR_CPI) {
        return -ENOTSUP;
    }

    k_mutex_lock(&data->bus_lock, K_FOREVER);
    int err = paw3395_lib_set_cpi(&cfg->spi, (uint32_t)val->val1);
    k_mutex_unlock(&data->bus_lock);
    return err;
}

static DEVICE_API(sensor, paw3395_ll_api) = {
    .attr_set = paw3395_ll_attr_set,
};

/* ---- device init ------------------------------------------------------- */

static int paw3395_ll_init(const struct device *dev) {
    struct paw3395_ll_data *data = dev->data;
    const struct paw3395_ll_config *cfg = dev->config;
    int err;

    if (!paw3395_ll_wq_started) {
        struct k_work_queue_config qcfg = {.name = "paw3395_wq", .no_yield = false};
        k_work_queue_start(&paw3395_ll_wq, paw3395_ll_wq_stack,
                           K_THREAD_STACK_SIZEOF(paw3395_ll_wq_stack),
                           CONFIG_PAW3395_LL_WORKQUEUE_PRIORITY, &qcfg);
        paw3395_ll_wq_started = true;
    }

    if (!spi_is_ready_dt(&cfg->spi)) {
        LOG_ERR("SPI bus not ready");
        return -ENODEV;
    }
    if (!gpio_is_ready_dt(&cfg->irq_gpio)) {
        LOG_ERR("IRQ GPIO not ready");
        return -ENODEV;
    }

    data->dev = dev;
    k_mutex_init(&data->bus_lock);
    k_work_init_delayable(&data->read_work, read_work_cb);
    k_work_init_delayable(&data->init_work, init_work_cb);
    k_work_init(&data->perf_work, perf_work_cb);
    atomic_set(&data->perf_wanted, 1);

    err = gpio_pin_configure_dt(&cfg->irq_gpio, GPIO_INPUT);
    if (err) {
        LOG_ERR("IRQ GPIO configure failed: %d", err);
        return err;
    }
    gpio_init_callback(&data->irq_cb, irq_cb, BIT(cfg->irq_gpio.pin));
    err = gpio_add_callback(cfg->irq_gpio.port, &data->irq_cb);
    if (err) {
        LOG_ERR("IRQ callback add failed: %d", err);
        return err;
    }

    STATUS_STARTING();
    k_work_reschedule_for_queue(&paw3395_ll_wq, &data->init_work,
                                K_MSEC(init_delay_ms[INIT_STEP_POWER_UP]));
    return 0;
}

/* Same SPI framing as the original driver (mode 3, MSB first). */
#define PAW3395_LL_SPI_OP                                                                          \
    (SPI_WORD_SET(8) | SPI_MODE_CPOL | SPI_MODE_CPHA | SPI_TRANSFER_MSB | SPI_OP_MODE_MASTER |     \
     SPI_HOLD_ON_CS | SPI_LOCK_ON)

#define PAW3395_LL_DEFINE(n)                                                                       \
    static struct paw3395_ll_data paw3395_ll_data_##n;                                             \
    static const struct paw3395_ll_config paw3395_ll_cfg_##n = {                                   \
        .spi = SPI_DT_SPEC_INST_GET(n, PAW3395_LL_SPI_OP, 0),                                      \
        .irq_gpio = GPIO_DT_SPEC_INST_GET(n, irq_gpios),                                           \
        .cpi = DT_INST_PROP(n, cpi),                                                               \
        .swap_xy = DT_INST_PROP(n, swap_xy),                                                       \
        .inv_x = DT_INST_PROP(n, invert_x),                                                        \
        .inv_y = DT_INST_PROP(n, invert_y),                                                        \
        .force_awake = DT_INST_PROP(n, force_awake),                                               \
        .evt_type = DT_INST_PROP(n, evt_type),                                                     \
        .x_input_code = DT_INST_PROP(n, x_input_code),                                             \
        .y_input_code = DT_INST_PROP(n, y_input_code),                                             \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(n, paw3395_ll_init, NULL, &paw3395_ll_data_##n, &paw3395_ll_cfg_##n,     \
                          POST_KERNEL, CONFIG_PAW3395_LL_INIT_PRIORITY, &paw3395_ll_api);

DT_INST_FOREACH_STATUS_OKAY(PAW3395_LL_DEFINE)

/* ---- follow ZMK activity state (only matters with force-awake) --------- */

#define PAW3395_LL_DEV_REF(n) DEVICE_DT_INST_GET(n),
static const struct device *const paw3395_ll_devs[] = {
    DT_INST_FOREACH_STATUS_OKAY(PAW3395_LL_DEV_REF)};

static int paw3395_ll_on_activity(const zmk_event_t *eh) {
    const struct zmk_activity_state_changed *ev = as_zmk_activity_state_changed(eh);
    if (!ev) {
        return ZMK_EV_EVENT_BUBBLE;
    }
    bool active = ev->state == ZMK_ACTIVITY_ACTIVE;
    for (size_t i = 0; i < ARRAY_SIZE(paw3395_ll_devs); i++) {
        struct paw3395_ll_data *data = paw3395_ll_devs[i]->data;
        atomic_set(&data->perf_wanted, active ? 1 : 0);
        k_work_submit_to_queue(&paw3395_ll_wq, &data->perf_work);
    }
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(paw3395_ll_activity, paw3395_ll_on_activity);
ZMK_SUBSCRIPTION(paw3395_ll_activity, zmk_activity_state_changed);
