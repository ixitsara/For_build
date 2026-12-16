/*
 * IvyMouse CH32V307 dongle, step 1: USB High-Speed 2000 Hz test.
 *
 * No radio yet. After the PC sets the dongle up, it moves the cursor in a
 * circle (one turn a second) for TEST_SECONDS, one step per report, then
 * stops. Press RESET on the board to run it again.
 *
 * What it proves:
 *   - the board's High-Speed port (P6) works with this PC
 *   - Windows polls the mouse every 500 us (2000 reports/s)
 * Check: MousePlotter shows ~0.5 ms between reports, and the serial log
 * (WCH-Link USB serial, 115200) prints the counts every second.
 *
 * SPDX-License-Identifier: MIT
 */

#include <math.h>
#include <string.h>

#include "debug.h"
#include "ch32v30x_usbhs_device.h"
#include "ivy_app.h"

#define TEST_SECONDS 20
#define REPORTS_PER_TURN 2000 /* one circle a second at 2000 Hz */
#define RADIUS 2000.0f        /* counts: about 6 counts per report */
#define SOF_PER_SECOND 8000   /* High-Speed microframes */

volatile uint8_t KB_LED_Cur_Status;

static volatile uint32_t sof_count;     /* microframes since start */
static volatile uint32_t sent_count;    /* reports the host took */
static volatile uint32_t sof_window;    /* microframes in this second */
static volatile uint32_t sent_window;   /* reports in this second */
static volatile uint8_t streaming;      /* a report is loaded or in flight */
static volatile uint32_t test_end_sof;  /* stop the circle at this SOF count */
static volatile uint8_t test_running;

static uint32_t step;
static float last_x = RADIUS, last_y;

/* Next circle step as a 6-byte report: buttons, x (16 bit), y (16 bit), wheel */
static void make_report(uint8_t *r) {
    step++;
    float a = 6.2831853f * (float)(step % REPORTS_PER_TURN) / REPORTS_PER_TURN;
    float x = RADIUS * cosf(a), y = RADIUS * sinf(a);
    int16_t dx = (int16_t)lrintf(x - last_x);
    int16_t dy = (int16_t)lrintf(y - last_y);
    last_x += dx; /* keep the rounding error, so the circle closes */
    last_y += dy;
    r[0] = 0;
    r[1] = (uint8_t)dx;
    r[2] = (uint8_t)((uint16_t)dx >> 8);
    r[3] = (uint8_t)dy;
    r[4] = (uint8_t)((uint16_t)dy >> 8);
    r[5] = 0;
}

static void load_next(void) {
    uint8_t r[6];
    make_report(r);
    if (USBHS_Endp_DataUp(DEF_UEP2, r, sizeof(r), DEF_UEP_CPY_LOAD) == READY) {
        streaming = 1;
    }
}

void ivy_usb_sof(void) {
    sof_count++;
    sof_window++;
    if (test_running && (int32_t)(sof_count - test_end_sof) >= 0) {
        test_running = 0;
    }
}

void ivy_usb_mouse_sent(void) {
    sent_count++;
    sent_window++;
    streaming = 0;
    if (test_running) {
        load_next(); /* ready for the next poll, 500 us from now */
    }
}

void MCU_Sleep_Wakeup_Operate(void) {
    /* Suspend: nothing to do for this test */
}

static const char *speed_name(void) {
    switch (USBHSD->SPEED_TYPE & USBHS_USB_SPEED_TYPE) {
    case USBHS_USB_SPEED_HIGH:
        return "HIGH-SPEED";
    case USBHS_USB_SPEED_FULL:
        return "full-speed (wrong port or cable? use P6)";
    default:
        return "low-speed";
    }
}

int main(void) {
    SystemCoreClockUpdate();
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    Delay_Init();
    USART_Printf_Init(115200);
    printf("\r\nIvyMouse CH32V307 USB 2000 Hz test, clock %lu Hz\r\n",
           (unsigned long)SystemCoreClock);

    USBHS_RCC_Init();
    USBHS_Device_Init(ENABLE);

    uint8_t was_enum = 0;
    uint32_t last_print_sof = 0;

    while (1) {
        uint8_t en = USBHS_DevEnumStatus;
        if (en && !was_enum) {
            printf("USB set up by the PC: %s. Circle test for %d s.\r\n", speed_name(),
                   TEST_SECONDS);
            NVIC_DisableIRQ(USBHS_IRQn);
            test_end_sof = sof_count + TEST_SECONDS * SOF_PER_SECOND;
            test_running = 1;
            if (!streaming) {
                load_next();
            }
            NVIC_EnableIRQ(USBHS_IRQn);
        } else if (!en && was_enum) {
            printf("USB disconnected / reset\r\n");
            test_running = 0;
            streaming = 0;
        }
        was_enum = en;

        if (sof_count - last_print_sof >= SOF_PER_SECOND) {
            NVIC_DisableIRQ(USBHS_IRQn);
            uint32_t sofs = sof_window, sent = sent_window;
            sof_window = 0;
            sent_window = 0;
            last_print_sof = sof_count;
            uint8_t running = test_running;
            NVIC_EnableIRQ(USBHS_IRQn);
            printf("usb %s: %lu microframes/s, %lu mouse reports/s%s\r\n", speed_name(),
                   (unsigned long)sofs, (unsigned long)sent,
                   running ? " (circle running)" : " (idle, RESET to run again)");
        }
    }
}
