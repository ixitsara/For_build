/*
 * Mouse: hold left + right + back + forward together for
 * CONFIG_IVYMOUSE_FLASH_COMBO_HOLD_MS -> restart into the UF2 bootloader,
 * so new firmware can be flashed without the board's reset button.
 *
 * Not a ZMK combo on purpose: a ZMK combo holds back every press of its keys
 * until it knows whether the combo is happening, which would delay normal
 * clicks. This only watches the button events and lets them through
 * untouched, so clicks are not delayed at all.
 *
 * SPDX-License-Identifier: MIT
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/logging/log.h>

#include <zmk/event_manager.h>
#include <zmk/events/position_state_changed.h>

#if IS_ENABLED(CONFIG_RETENTION_BOOT_MODE)
#include <zephyr/retention/bootmode.h>
#endif

LOG_MODULE_REGISTER(ivymouse_flash_combo, CONFIG_ZMK_LOG_LEVEL);

/* Key positions (config/ivymouse.keymap): 0 LCLK, 1 RCLK, 2 MB4, 3 MB5, 4 MCLK */
#define COMBO_MASK (BIT(0) | BIT(1) | BIT(2) | BIT(3)) /* left right back forward */

static uint32_t pressed;

static void enter_bootloader(struct k_work *work) {
    if ((pressed & COMBO_MASK) != COMBO_MASK) {
        return;
    }
    LOG_WRN("flash combo held: restarting into the bootloader");
    k_msleep(50); /* let the log line out */
#if IS_ENABLED(CONFIG_RETENTION_BOOT_MODE)
    if (bootmode_set(BOOT_MODE_TYPE_BOOTLOADER) == 0) {
        sys_reboot(SYS_REBOOT_WARM);
    }
#endif
    /* Adafruit nRF52 bootloader: GPREGRET 0x57 = stay in UF2 mode */
    sys_reboot(0x57);
}
static K_WORK_DELAYABLE_DEFINE(combo_work, enter_bootloader);

static int on_position(const zmk_event_t *eh) {
    const struct zmk_position_state_changed *ev = as_zmk_position_state_changed(eh);

    if (ev == NULL || ev->position >= 32) {
        return ZMK_EV_EVENT_BUBBLE;
    }
    bool was_full = (pressed & COMBO_MASK) == COMBO_MASK;
    if (ev->state) {
        pressed |= BIT(ev->position);
    } else {
        pressed &= ~BIT(ev->position);
    }
    bool full = (pressed & COMBO_MASK) == COMBO_MASK;

    if (full && !was_full) {
        k_work_reschedule(&combo_work, K_MSEC(CONFIG_IVYMOUSE_FLASH_COMBO_HOLD_MS));
    } else if (!full && was_full) {
        k_work_cancel_delayable(&combo_work);
    }
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(ivymouse_flash_combo, on_position);
ZMK_SUBSCRIPTION(ivymouse_flash_combo, zmk_position_state_changed);
