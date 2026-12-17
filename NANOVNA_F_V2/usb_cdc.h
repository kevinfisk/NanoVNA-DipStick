/* usb_cdc.h - the NanoVNA-F V3 build's USB serial port (CDC ACM), bare metal, no USB stack.
 * The rest of the firmware runs with interrupts off; this is the one interrupt it takes (USB, IRQ 20),
 * so the host's requests are answered whatever the screens are doing.
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>

void usb_cdc_init(void);                    /* clock, reset, pull-up; enables the one interrupt */
bool usb_cdc_configured(void);              /* the host has set the configuration: the port is open for traffic */
int  usb_cdc_getc(void);                    /* next received byte, or -1 */
void usb_cdc_write(const void *p, int n);   /* queue bytes; waits while the queue is full, drops if no host reads */
void usb_cdc_flush(void);                   /* start sending what is queued (also done when a packet fills) */
void USB_IRQHandler(void);
