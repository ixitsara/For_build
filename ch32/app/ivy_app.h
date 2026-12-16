/*
 * IvyMouse CH32V307 USB High-Speed dongle: hooks the USB driver calls.
 * SPDX-License-Identifier: MIT
 */
#ifndef IVY_APP_H
#define IVY_APP_H

#include <stdint.h>

/* Standard RISC-V machine interrupt (the WCH "WCH-Interrupt-fast" attribute
 * needs WCH's own GCC; this builds with any RISC-V GCC). */
#define IVY_ISR __attribute__((interrupt))

/* Called from the USBHS interrupt */
void ivy_usb_sof(void);         /* every High-Speed microframe (125 us) */
void ivy_usb_mouse_sent(void);  /* the host took the mouse report (EP2 IN) */

/* Used by the WCH USB driver */
extern volatile uint8_t KB_LED_Cur_Status;
void MCU_Sleep_Wakeup_Operate(void);

#endif
