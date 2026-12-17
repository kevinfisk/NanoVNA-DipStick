/* usb_cdc_desc.h - USB descriptors of the NanoVNA-F V3 build's serial port (CDC ACM).
 * Kept apart from usb_cdc.c so tools/test_usb_desc.c can check them on a PC.
 *
 * VID 0483 / PID 5740 is the ID every NanoVNA firmware uses (edy555, DiSlord, SYSJOINT's stock F V3
 * firmware): NanoVNA-Saver looks for exactly this pair when it lists serial ports.
 */
#pragma once
#include <stdint.h>

#define USB_VID 0x0483
#define USB_PID 0x5740

#define CDC_EP_NOTIFY 0x82                  /* interrupt IN, never sends: no serial-state changes to report */
#define CDC_EP_OUT    0x01                  /* bulk OUT, host to device */
#define CDC_EP_IN     0x81                  /* bulk IN, device to host */
#define CDC_PACKET    64

static const uint8_t usb_device_desc[18] = {
  18, 1,                                    /* bLength, DEVICE */
  0x00, 0x02,                               /* USB 2.0 (full speed) */
  0x02, 0x00, 0x00,                         /* class CDC at device level */
  64,                                       /* EP0 packet size */
  USB_VID & 0xFF, USB_VID >> 8, USB_PID & 0xFF, USB_PID >> 8,
  0x00, 0x02,                               /* bcdDevice 2.00 */
  1, 2, 3,                                  /* manufacturer, product, serial number strings */
  1                                         /* one configuration */
};

#define USB_CONFIG_LEN 67
static const uint8_t usb_config_desc[USB_CONFIG_LEN] = {
  9, 2, USB_CONFIG_LEN, 0, 2, 1, 0, 0x80, 50,  /* CONFIGURATION: 2 interfaces, bus powered, 100 mA */
  /* interface 0: communication class, abstract control model, AT commands (V.250) */
  9, 4, 0, 0, 1, 0x02, 0x02, 0x01, 0,
  5, 0x24, 0x00, 0x10, 0x01,                /* header functional descriptor, CDC 1.10 */
  5, 0x24, 0x01, 0x00, 0x01,                /* call management: none, data interface 1 */
  4, 0x24, 0x02, 0x02,                      /* ACM: line coding and serial state */
  5, 0x24, 0x06, 0x00, 0x01,                /* union: master 0, slave 1 */
  7, 5, CDC_EP_NOTIFY, 0x03, 8, 0, 0xFF,    /* interrupt IN, 8 bytes, 255 ms */
  /* interface 1: data class */
  9, 4, 1, 0, 2, 0x0A, 0x00, 0x00, 0,
  7, 5, CDC_EP_OUT, 0x02, CDC_PACKET, 0, 0, /* bulk OUT */
  7, 5, CDC_EP_IN, 0x02, CDC_PACKET, 0, 0,  /* bulk IN */
};

static const uint8_t usb_lang_desc[4] = {4, 3, 0x09, 0x04};   /* English (US) */
static const char usb_str_manufacturer[] = "DipStick";
static const char usb_str_product[] = "NanoVNA-F V3 (DipStick)";
