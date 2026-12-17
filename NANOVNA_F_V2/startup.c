#include <stdint.h>
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
int main(void);
#if defined(DT_FV2_REVC) || defined(DT_FV3)
#define Reset_Handler start_c   /* the stack is set first, whatever the bootloader left */
__attribute__((used))
#endif
void Reset_Handler(void) {
  uint32_t *s = &_sidata, *d = &_sdata;
  while (d < &_edata) *d++ = *s++;
  for (d = &_sbss; d < &_ebss;) *d++ = 0;
#ifdef DT_FV3
  {                                       /* the RAM above 96 KB exists only when EOPB0 = 0xFE */
    extern uint32_t _sbss_hi, _ebss_hi;
    if (*(volatile const uint16_t *)0x1FFFF810u == 0x01FEu)
      for (d = &_sbss_hi; d < &_ebss_hi;) *d++ = 0;
  }
#endif
  main();
  for (;;) {}
}
#ifdef DT_FV3
#undef Reset_Handler
/* The AT32F403A gives 224 KB of RAM when the option byte EOPB0 (0x1FFFF810) is 0xFE, which the stock
   firmware needs (its stack starts at 0x20037950), and 96 KB otherwise. The program and its variables
   stay in the first 96 KB (link_v3.ld); the stack goes to the top of whichever RAM is really there. */
__attribute__((naked)) void Reset_Handler(void) {
  __asm volatile (
    "cpsid i\n movs r0, #0\n msr control, r0\n isb\n"
    "ldr r0, =0x1FFFF810\n ldrh r0, [r0]\n movw r1, #0x01FE\n cmp r0, r1\n"
    "ite eq\n ldreq r0, =0x20038000\n ldrne r0, =_estack\n"
    "msr msp, r0\n b start_c");
}
void Default_Handler(void) { for (;;) {} }
#elif defined(DT_FV2_REVC)
#undef Reset_Handler
__attribute__((naked)) void Reset_Handler(void) {
  __asm volatile ("cpsid i\n movs r0, #0\n msr control, r0\n isb\n ldr r0, =_estack\n msr msp, r0\n b start_c");
}
__attribute__((naked)) void Default_Handler(void) {
  __asm volatile ("mrs r0, msp\n ldr r1, =_estack\n msr msp, r1\n b fault_show");
}
#else
void Default_Handler(void) { for (;;) {} }
#endif
#ifdef DT_FV3
void USB_IRQHandler(void);                  /* usb_cdc.c */
#endif
#pragma GCC diagnostic ignored "-Woverride-init"   /* the USB entries replace the default on purpose */
__attribute__((section(".isr_vector"), used))
const void *const vectors[16 + 60] = {
  &_estack, (void *)Reset_Handler,
  [2 ... 75] = (void *)Default_Handler,
#ifdef DT_FV3
  [16 + 19] = (void *)USB_IRQHandler,       /* USB high priority (unused endpoints types) */
  [16 + 20] = (void *)USB_IRQHandler,       /* USB low priority: everything this build uses */
#endif
};
