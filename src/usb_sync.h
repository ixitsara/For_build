/*
 * USB frame sync: the mouse reads its sensor once per USB frame of the PC,
 * at the same place in every frame, so each 1 ms USB report carries exactly
 * one sensor read (no doubled / empty reports). See src/usb_sync.c.
 *
 * Dongle: hardware timestamps every USB start-of-frame (SOF) and every
 *         received radio packet, and puts "this packet arrived N us after
 *         SOF" into the radio ACK of a following packet.
 * Mouse:  keeps a 1 ms grid of read times on its own clock and nudges it
 *         until the dongle reports the wanted arrival phase.
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* ACK payload from the dongle: magic, magic, tag, phase lo, phase hi.
 * tag = last byte of the measured packet (its CRC), so the mouse knows
 * which of its packets the phase belongs to. */
#define IVYMOUSE_SYNC_MAGIC0 0xA7
#define IVYMOUSE_SYNC_MAGIC1 0x5C
#define IVYMOUSE_SYNC_LEN 5

/* Mouse: a packet that left on its first attempt at t_tx_ticks (kernel
 * ticks) reached the dongle phase_us after the PC's USB frame start.
 * Called from the ESB event interrupt. */
void ivymouse_usb_sync_feedback(int64_t t_tx_ticks, uint16_t phase_us);

/* Mouse: the grid slot at or before t_ticks, rounded down to a whole tick.
 * Returns false while not locked to the PC. */
bool ivymouse_usb_sync_slot_floor(int64_t t_ticks, int64_t *slot_ticks);

/* Mouse: first read slot at or after t_ticks, rounded up to a whole tick.
 * Returns false (and leaves *slot_ticks alone) while not locked to the PC. */
bool ivymouse_usb_sync_slot_after(int64_t t_ticks, int64_t *slot_ticks);

struct ivymouse_usb_sync_stats {
    bool locked;
    uint32_t accepted;    /* phase samples used */
    uint32_t rejected;    /* outliers (late packets, interference) */
    uint32_t abs_err_sum; /* sum of |error| in us over accepted samples */
    int32_t ppm;          /* mouse clock vs PC frame clock */
};

/* Mouse: numbers since the last call (for the debug link log). */
void ivymouse_usb_sync_take_stats(struct ivymouse_usb_sync_stats *out);

/* Dongle (modules/split_esb/esb/app_esb.c), numbers since the last call. */
struct zmk_split_esb_sync_stats {
    uint32_t sent;   /* phase replies sent */
    uint32_t no_sof; /* packets not measured (USB not running) */
};
void zmk_split_esb_take_sync_stats(struct zmk_split_esb_sync_stats *out);

/* Dongle: microseconds from the start of the USB frame in which the last
 * measured packet arrived until now (UINT32_MAX if unknown; over ~1000 =
 * the motion missed that frame's poll). *arrival = that packet's arrival,
 * us into its frame. */
uint32_t zmk_split_esb_sync_age_us(uint32_t *arrival);
