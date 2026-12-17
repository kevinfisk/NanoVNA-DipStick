/* usb_cdc.c - USB serial port (CDC ACM) for the NanoVNA-F V3 build.
 *
 * The AT32F403A's USB device block (USBFS at 0x40005C00) works like the STM32F103's: endpoint registers
 * with toggle-to-write status bits, a 512-byte packet memory at 0x40006000 seen as 16-bit words on a
 * 32-bit stride, and a buffer descriptor table in that memory. Two AT32 additions are used: a D+ pull-up
 * inside the chip (register CFG at +0x60, bit 1 = pull-up OFF) and a USB clock divider that gives 48 MHz
 * from the 168 MHz PLL (divide by 3.5). Register facts only, from Artery's reference manual and headers;
 * no vendor code.
 *
 * Endpoints: 0 control (64 bytes), 1 bulk IN and OUT (64), 2 interrupt IN (never sends).
 */
#include <string.h>
#include "hw.h"
#include "usb_cdc.h"
#include "usb_cdc_desc.h"

#define USB_BASE   0x40005C00u
#define EPR(n)     (*(volatile uint32_t *)(USB_BASE + 4u * (n)))
#define USB_CNTR   (*(volatile uint32_t *)(USB_BASE + 0x40))
#define USB_ISTR   (*(volatile uint32_t *)(USB_BASE + 0x44))
#define USB_DADDR  (*(volatile uint32_t *)(USB_BASE + 0x4C))
#define USB_BTABLE (*(volatile uint32_t *)(USB_BASE + 0x50))
#define USB_CFG    (*(volatile uint32_t *)(USB_BASE + 0x60))   /* AT32: bit 1 = D+ pull-up off */
#define PMA_BASE   0x40006000u
#define PMA16(a)   (*(volatile uint16_t *)(PMA_BASE + 2u * (a)))   /* packet-memory address a (even) */

#define CRM_CFG    (*(volatile uint32_t *)0x40021004u)
#define CRM_APB1RST (*(volatile uint32_t *)0x40021010u)
#define CRM_APB1EN (*(volatile uint32_t *)0x4002101Cu)
#define CRM_MISC1  (*(volatile uint32_t *)0x40021030u)   /* bit 24: packet memory moved to 0x40007800 */
#define CRM_MISC3  (*(volatile uint32_t *)0x40021054u)   /* bit 8: USB clock from the internal 48 MHz */
#define CRM_INTMAP (*(volatile uint32_t *)0x4002105Cu)   /* bit 0: USB interrupts on IRQ 73/74 instead */
#define NVIC_ISER0 (*(volatile uint32_t *)0xE000E100u)
#define NVIC_ICER(n) (*(volatile uint32_t *)(0xE000E180u + 4u * (n)))
#define NVIC_ICPR(n) (*(volatile uint32_t *)(0xE000E280u + 4u * (n)))
#define USB_IRQ    20

/* CNTR / ISTR bits */
#define CNTR_FRES  0x0001u
#define CNTR_PDWN  0x0002u
#define CNTR_RESETM 0x0400u
#define CNTR_CTRM  0x8000u
#define ISTR_RESET 0x0400u
#define ISTR_CTR   0x8000u
/* endpoint register bits */
#define EP_CTR_RX  0x8000u
#define EP_DTOG_RX 0x4000u
#define EP_STAT_RX 0x3000u
#define EP_SETUP   0x0800u
#define EP_TYPE    0x0600u
#define EP_KIND    0x0100u
#define EP_CTR_TX  0x0080u
#define EP_DTOG_TX 0x0040u
#define EP_STAT_TX 0x0030u
#define EP_ADDR    0x000Fu
#define EP_KEEP    (EP_CTR_RX | EP_SETUP | EP_TYPE | EP_KIND | EP_CTR_TX | EP_ADDR)   /* bits written as read */
#define T_BULK     0x0000u
#define T_CONTROL  0x0200u
#define T_INTR     0x0600u
#define ST_STALL   1u
#define ST_NAK     2u
#define ST_VALID   3u

/* packet memory: the descriptor table, then the buffers */
#define BT(n)      (8u * (n))
#define BUF_EP0_TX 0x40u
#define BUF_EP0_RX 0x80u
#define BUF_EP1_TX 0xC0u
#define BUF_EP1_RX 0x100u
#define BUF_EP2_TX 0x140u
#define RX_COUNT64 0x8400u                  /* 2 blocks of 32 bytes */

static inline void irq_off(void) { __asm volatile ("cpsid i" ::: "memory"); }
static inline void irq_on(void)  { __asm volatile ("cpsie i" ::: "memory"); }
#define BARRIER() __asm volatile ("" ::: "memory")   /* queue byte written before its index moves */

/* Status and toggle bits flip when 1 is written; work out what to write to reach a value */
static void ep_set(int n, uint16_t type_addr, uint32_t stat_rx, uint32_t stat_tx, bool reset_toggles) {
  uint32_t r = EPR(n);
  uint32_t w = (r & (EP_STAT_RX | EP_STAT_TX | (reset_toggles ? (EP_DTOG_RX | EP_DTOG_TX) : 0))) ^
               ((stat_rx << 12) | (stat_tx << 4));
  EPR(n) = w | type_addr | EP_CTR_RX | EP_CTR_TX;
}
static void ep_stat_tx(int n, uint32_t st) {
  uint32_t r = EPR(n);
  EPR(n) = ((r & (EP_KEEP | EP_STAT_TX)) ^ (st << 4)) | EP_CTR_RX | EP_CTR_TX;
}
static void ep_stat_rx(int n, uint32_t st) {
  uint32_t r = EPR(n);
  EPR(n) = ((r & (EP_KEEP | EP_STAT_RX)) ^ (st << 12)) | EP_CTR_RX | EP_CTR_TX;
}
static void ep_clear_ctr_rx(int n) { EPR(n) = (EPR(n) & EP_KEEP & ~EP_CTR_RX) | EP_CTR_TX; }
static void ep_clear_ctr_tx(int n) { EPR(n) = (EPR(n) & EP_KEEP & ~EP_CTR_TX) | EP_CTR_RX; }

static void pma_write(uint16_t at, const uint8_t *p, int n) {
  for (int i = 0; i < n; i += 2) PMA16(at + i) = (uint16_t)(p[i] | (i + 1 < n ? p[i + 1] << 8 : 0));
}
static void pma_read(uint16_t at, uint8_t *p, int n) {
  for (int i = 0; i < n; i += 2) {
    uint16_t v = PMA16(at + i);
    p[i] = (uint8_t)v;
    if (i + 1 < n) p[i + 1] = (uint8_t)(v >> 8);
  }
}
static int rx_count(int n) { return PMA16(BT(n) + 6) & 0x3FF; }

/* ---- state ---- */
static volatile uint8_t configured, pending_addr;
static uint8_t line_coding[7] = {0x00, 0xC2, 0x01, 0x00, 0, 0, 8};   /* 115200 8N1: only reported back */
static const uint8_t *ctl_p;                /* control IN data still to send */
static int ctl_left;
static bool ctl_zlp;                        /* a zero-length packet ends this IN data stage */
static bool ctl_line_coding_out;            /* SET_LINE_CODING: its 7 bytes come next */
static uint8_t ctl_buf[64];                 /* GET_STATUS, strings built here */

#define TXQ 2048                            /* device to host: the shell's output */
#define RXQ 256                             /* host to device: command lines */
static uint8_t txq[TXQ], rxq[RXQ];
static volatile uint16_t tx_head, tx_tail, rx_head, rx_tail;
static volatile bool tx_busy, tx_need_zlp, rx_held;

/* ---- control endpoint ---- */
static void ctl_send_next(void) {
  int n = ctl_left > 64 ? 64 : ctl_left;
  if (n) pma_write(BUF_EP0_TX, ctl_p, n);
  PMA16(BT(0) + 2) = (uint16_t)n;
  ctl_p += n; ctl_left -= n;
  if (n < 64) ctl_zlp = false;              /* a short packet ends the stage; after a full one, ctl_zlp says */
  ep_stat_tx(0, ST_VALID);
}
static void ctl_reply(const uint8_t *p, int len, int asked) {
  if (len > asked) len = asked;
  ctl_p = p; ctl_left = len;
  ctl_zlp = len < asked && (len % 64) == 0 && len > 0;   /* shorter than asked, packet-aligned: say it ended */
  ctl_send_next();
}
static void ctl_status_in(void) { ctl_reply(NULL, 0, 0); }   /* zero-length IN: the status stage */
static void ctl_stall(void) { ep_stat_tx(0, ST_STALL); }

static int string_desc(int idx) {          /* builds string idx in ctl_buf, returns its length */
  char hex[25];
  const char *s;
  if (idx == 1) s = usb_str_manufacturer;
  else if (idx == 2) s = usb_str_product;
  else if (idx == 3) {                      /* serial number: the chip's 96-bit unique ID in hex */
    const uint8_t *uid = (const uint8_t *)0x1FFFF7E8u;
    for (int i = 0; i < 12; i++) { hex[2 * i] = "0123456789ABCDEF"[uid[i] >> 4]; hex[2 * i + 1] = "0123456789ABCDEF"[uid[i] & 15]; }
    hex[24] = 0; s = hex;
  } else return 0;
  int n = 0;
  while (s[n] && n < 31) { ctl_buf[2 + 2 * n] = (uint8_t)s[n]; ctl_buf[3 + 2 * n] = 0; n++; }
  ctl_buf[0] = (uint8_t)(2 + 2 * n); ctl_buf[1] = 3;
  return ctl_buf[0];
}

static void configure_data_eps(void) {
  PMA16(BT(1) + 0) = BUF_EP1_TX; PMA16(BT(1) + 2) = 0;
  PMA16(BT(1) + 4) = BUF_EP1_RX; PMA16(BT(1) + 6) = RX_COUNT64;
  ep_set(1, T_BULK | 1, ST_VALID, ST_NAK, true);
  PMA16(BT(2) + 0) = BUF_EP2_TX; PMA16(BT(2) + 2) = 0;
  ep_set(2, T_INTR | 2, 0, ST_NAK, true);
  tx_busy = false; tx_need_zlp = false; rx_held = false;
}

static void ctl_setup(const uint8_t *s) {
  uint8_t type = s[0], req = s[1];
  uint16_t value = (uint16_t)(s[2] | s[3] << 8), len = (uint16_t)(s[6] | s[7] << 8);
  if ((type & 0x60) == 0x00) {              /* standard */
    switch (req) {
    case 0x06:                              /* GET_DESCRIPTOR */
      switch (value >> 8) {
      case 1: ctl_reply(usb_device_desc, sizeof usb_device_desc, len); return;
      case 2: ctl_reply(usb_config_desc, sizeof usb_config_desc, len); return;
      case 3:
        if ((value & 0xFF) == 0) { ctl_reply(usb_lang_desc, sizeof usb_lang_desc, len); return; }
        { int n = string_desc(value & 0xFF); if (n) { ctl_reply(ctl_buf, n, len); return; } }
        break;
      }
      break;                                /* device qualifier and the rest: stall (full speed only) */
    case 0x05: pending_addr = (uint8_t)(value & 0x7F); ctl_status_in(); return;   /* SET_ADDRESS, after the status stage */
    case 0x09:                              /* SET_CONFIGURATION */
      if ((value & 0xFF) == 1) { configure_data_eps(); configured = 1; }
      else configured = 0;
      ctl_status_in(); return;
    case 0x08: ctl_buf[0] = configured; ctl_reply(ctl_buf, 1, len); return;   /* GET_CONFIGURATION */
    case 0x0A: ctl_buf[0] = 0; ctl_reply(ctl_buf, 1, len); return;            /* GET_INTERFACE */
    case 0x0B: ctl_status_in(); return;                                       /* SET_INTERFACE */
    case 0x00: ctl_buf[0] = 0; ctl_buf[1] = 0; ctl_reply(ctl_buf, 2, len); return;   /* GET_STATUS */
    case 0x01: case 0x03: ctl_status_in(); return;                            /* CLEAR / SET_FEATURE */
    }
  } else if ((type & 0x60) == 0x20) {       /* class (CDC) */
    switch (req) {
    case 0x20: ctl_line_coding_out = true; ep_stat_rx(0, ST_VALID); return;   /* SET_LINE_CODING: data follows */
    case 0x21: ctl_reply(line_coding, 7, len); return;                         /* GET_LINE_CODING */
    case 0x22: case 0x23: ctl_status_in(); return;                             /* SET_CONTROL_LINE_STATE, SEND_BREAK */
    }
  }
  ctl_stall();
}

static void ep0_event(void) {
  uint32_t r = EPR(0);
  if (r & EP_CTR_TX) {                      /* an IN packet went */
    ep_clear_ctr_tx(0);
    if (pending_addr) { USB_DADDR = 0x80u | pending_addr; pending_addr = 0; }
    if (ctl_left || ctl_zlp) ctl_send_next();
    ep_stat_rx(0, ST_VALID);
  }
  if (r & EP_CTR_RX) {
    if (r & EP_SETUP) {
      uint8_t s[8];
      pma_read(BUF_EP0_RX, s, 8);
      ep_clear_ctr_rx(0);
      ctl_left = 0; ctl_zlp = false; ctl_line_coding_out = false;
      ctl_setup(s);
    } else {                                /* OUT: line coding data, or the status stage of an IN request */
      if (ctl_line_coding_out && rx_count(0) >= 7) {
        pma_read(BUF_EP0_RX, line_coding, 7);
        ctl_line_coding_out = false;
        ep_clear_ctr_rx(0);
        ctl_status_in();
      } else ep_clear_ctr_rx(0);
    }
    ep_stat_rx(0, ST_VALID);
  }
}

/* ---- bulk endpoints ---- */
static void tx_kick(void) {                 /* interrupts off or in the handler */
  if (tx_busy || !configured) return;
  int n = 0;
  uint8_t pkt[CDC_PACKET];
  while (n < CDC_PACKET && tx_tail != tx_head) { pkt[n++] = txq[tx_tail]; tx_tail = (uint16_t)((tx_tail + 1) % TXQ); }
  if (!n && !tx_need_zlp) return;
  if (n) pma_write(BUF_EP1_TX, pkt, n);
  PMA16(BT(1) + 2) = (uint16_t)n;
  tx_need_zlp = n == CDC_PACKET;            /* a full packet: the host waits for a short one to end the transfer */
  tx_busy = true;
  ep_stat_tx(1, ST_VALID);
}
static int rx_space(void) { return (rx_tail + RXQ - rx_head - 1) % RXQ; }
static void rx_take(void) {                 /* the OUT packet waiting in packet memory into the queue */
  int n = rx_count(1);
  uint8_t pkt[CDC_PACKET];
  if (n > CDC_PACKET) n = CDC_PACKET;
  pma_read(BUF_EP1_RX, pkt, n);
  for (int i = 0; i < n; i++) { rxq[rx_head] = pkt[i]; BARRIER(); rx_head = (uint16_t)((rx_head + 1) % RXQ); }
  rx_held = false;
  ep_stat_rx(1, ST_VALID);
}
static void ep1_event(void) {
  uint32_t r = EPR(1);
  if (r & EP_CTR_TX) { ep_clear_ctr_tx(1); tx_busy = false; tx_kick(); }
  if (r & EP_CTR_RX) {
    ep_clear_ctr_rx(1);
    if (rx_space() >= CDC_PACKET) rx_take();
    else rx_held = true;                    /* left NAKed until the shell reads some */
  }
}

static void bus_reset(void) {
  USB_BTABLE = 0;
  PMA16(BT(0) + 0) = BUF_EP0_TX; PMA16(BT(0) + 2) = 0;
  PMA16(BT(0) + 4) = BUF_EP0_RX; PMA16(BT(0) + 6) = RX_COUNT64;
  ep_set(0, T_CONTROL | 0, ST_VALID, ST_NAK, true);
  USB_DADDR = 0x80;                         /* enabled, address 0 */
  configured = 0; pending_addr = 0; ctl_left = 0; ctl_zlp = false;
  tx_busy = false; tx_need_zlp = false;
}

void USB_IRQHandler(void) {
  uint32_t is;
  while ((is = USB_ISTR) & (ISTR_CTR | ISTR_RESET)) {
    if (is & ISTR_RESET) { USB_ISTR = (uint16_t)~ISTR_RESET; bus_reset(); continue; }
    int ep = is & 0xF;
    if (ep == 0) ep0_event();
    else if (ep == 1) ep1_event();
    else { ep_clear_ctr_tx(ep); ep_clear_ctr_rx(ep); }
  }
}

void usb_cdc_init(void) {
  CRM_CFG = (CRM_CFG & ~(3u << 22)) | (1u << 27);   /* USB clock = PLL 168 MHz / 3.5 = 48 MHz */
  CRM_MISC3 &= ~(1u << 8);                  /* from the PLL, not the internal 48 MHz oscillator */
  CRM_MISC1 &= ~(1u << 24);                 /* packet memory at 0x40006000 */
  CRM_INTMAP &= ~1u;                        /* interrupts on IRQ 19/20 */
  CRM_APB1EN |= 1u << 23;
  CRM_APB1RST |= 1u << 23;                  /* start clean, whatever the bootloader's USB drive left */
  CRM_APB1RST &= ~(1u << 23);
  for (int i = 0; i < 8; i++) { NVIC_ICER(i) = 0xFFFFFFFFu; NVIC_ICPR(i) = 0xFFFFFFFFu; }   /* only USB will interrupt */
  USB_CFG |= 2u;                            /* pull-up off: the host sees the bootloader's drive leave */
  USB_CNTR = CNTR_FRES;                     /* powered, held in reset */
  delay_ms(20);
  USB_CNTR = 0;
  USB_ISTR = 0;
  bus_reset();
  USB_CNTR = CNTR_CTRM | CNTR_RESETM;
  USB_CFG &= ~2u;                           /* pull-up on: the host enumerates */
  NVIC_ISER0 = 1u << USB_IRQ;
  irq_on();
}

bool usb_cdc_configured(void) { return configured; }

int usb_cdc_getc(void) {
  if (rx_tail == rx_head) return -1;
  int c = rxq[rx_tail];
  rx_tail = (uint16_t)((rx_tail + 1) % RXQ);
  if (rx_held && rx_space() >= CDC_PACKET) { irq_off(); if (rx_held) rx_take(); irq_on(); }
  return c;
}

void usb_cdc_flush(void) { irq_off(); tx_kick(); irq_on(); }

static bool tx_stalled;                     /* the host stopped reading: drop output until it reads again */
void usb_cdc_write(const void *p, int n) {
  const uint8_t *b = p;
  while (n > 0) {
    if (!configured) return;
    uint16_t next = (uint16_t)((tx_head + 1) % TXQ);
    if (next == tx_tail) {                  /* full: wait for the host, up to 200 ms, then give up */
      usb_cdc_flush();
      if (tx_stalled) return;               /* waited once already: a long scan must not hang the unit */
      uint32_t t0 = now_ms();
      while (next == tx_tail && configured && now_ms() - t0 < 200) {}
      if (next == tx_tail) { tx_stalled = true; return; }
      continue;
    }
    tx_stalled = false;
    txq[tx_head] = *b++; n--;
    BARRIER();
    tx_head = next;
    if ((tx_head + TXQ - tx_tail) % TXQ >= CDC_PACKET) usb_cdc_flush();
  }
}
