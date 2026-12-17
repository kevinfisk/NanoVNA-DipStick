// Host check of the NanoVNA-F V3 USB descriptors (NANOVNA_F_V2/usb_cdc_desc.h): lengths add up,
// the IDs are the ones NanoVNA-Saver looks for, and the endpoints match what usb_cdc.c sets up.
#include <stdio.h>
#include "usb_cdc_desc.h"

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

int main(void) {
  const uint8_t *d = usb_device_desc;
  CHECK(d[0] == 18 && d[1] == 1, "device header");
  CHECK((d[8] | d[9] << 8) == 0x0483 && (d[10] | d[11] << 8) == 0x5740, "VID/PID 0483:5740 (NanoVNA-Saver's list)");
  CHECK(d[7] == 64 && d[4] == 2, "EP0 64 bytes, CDC class");
  const uint8_t *c = usb_config_desc;
  int total = c[2] | c[3] << 8;
  CHECK(c[0] == 9 && c[1] == 2 && total == (int)sizeof usb_config_desc, "config total %d vs %zu", total, sizeof usb_config_desc);
  int n_if = 0, n_ep = 0, eps[8];
  for (int i = 0; i < total;) {
    CHECK(c[i] >= 2 && i + c[i] <= total, "descriptor at %d runs past the end", i);
    if (c[i] < 2) break;
    if (c[i + 1] == 4) n_if++;
    if (c[i + 1] == 5) { CHECK(c[i] == 7, "endpoint length"); if (n_ep < 8) eps[n_ep] = c[i + 2]; n_ep++; }
    i += c[i];
  }
  CHECK(n_if == c[4] && n_if == 2, "interfaces %d", n_if);
  CHECK(n_ep == 3 && eps[0] == CDC_EP_NOTIFY && eps[1] == CDC_EP_OUT && eps[2] == CDC_EP_IN, "endpoints");
  CHECK(usb_lang_desc[0] == 4 && usb_lang_desc[1] == 3, "language");
  CHECK(sizeof usb_str_product - 1 <= 31, "product string fits the 64-byte buffer");
  printf("%d checks\n%s: %d failure(s)\n", checks, fails ? "FAILED" : "ALL PASSED", fails);
  return fails != 0;
}
