/*
 * Compact motion packet (CONFIG_IVYMOUSE_COMPACT_POS).
 *
 * When the mouse has only motion to send (no click, state or stats message
 * waiting), the radio packet is 7 bytes instead of the ~22-byte split
 * envelope + CRC32 (the ESB radio CRC already protects it):
 *
 *   [0] IVYMOUSE_FAST_POS_MAGIC
 *   [1] input-split register of the mouse (same as the envelope's reg)
 *   [2..3] running X position, little endian (same meaning as code 0x0c)
 *   [4..5] running Y position
 *   [6] sequence number (also the packet's tag for USB frame sync)
 *
 * The dongle handles it straight in the radio event interrupt: position ->
 * delta -> motion sum -> one marker into the input queue. No ring buffer,
 * no work queue, no envelope parsing.
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <stdint.h>

#define IVYMOUSE_FAST_POS_MAGIC 0xB5 /* split envelopes start with 'Z' (0x5A) */
#define IVYMOUSE_FAST_POS_LEN 7

/* Dongle (src/click_guard.c), called from the ESB event interrupt. */
void ivymouse_fast_pos_rx(const uint8_t *data);
