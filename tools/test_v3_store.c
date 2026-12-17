/* Host test for NANOVNA_F_V2/v3_store.h: the V0.4 settings move, on a fake flash.
   run from tools/host_tests.sh */
#include <stdio.h>
#include <string.h>
#include "v3_store.h"

#define SZ 0xC000u
static uint8_t flash[0x80000];                 /* fake 512 KB from 0x08000000 */
#define A(x) ((uintptr_t)(flash + ((x) - 0x08000000u)))
static int fail_write, erases, writes;
static int valid(uintptr_t a) { return memcmp((void *)a, "CFGOK", 5) == 0; }
static int erase(uintptr_t a, uint32_t n) { erases++; memset((void *)a, 0xFF, n); return 1; }
static int wr(uintptr_t a, const void *d, uint32_t n) { writes++; if (fail_write) return 0; memcpy((void *)a, d, n); return 1; }
static int fails;
static void check(const char *name, int got, int want) {
  printf("%-46s %s (got %d, want %d)\n", name, got == want ? "PASS" : "FAIL", got, want);
  if (got != want) fails++;
}
static int run(uintptr_t image_end) {
  v3_store_ops_t o = {A(0x0803C000u), A(0x08074000u), SZ, image_end, valid, erase, wr};
  return v3_store_migrate(&o);
}
int main(void) {
  uintptr_t small = A(0x08038600u), big = A(0x08060000u);
  /* 1: old settings, new area blank, V0.4-size image -> moved, byte for byte */
  memset(flash, 0xFF, sizeof flash);
  memcpy((void *)A(0x0803C000u), "CFGOK", 5);
  for (uint32_t i = 5; i < SZ; i++) ((uint8_t *)A(0x0803C000u))[i] = (uint8_t)(i * 7);
  check("old settings are moved", run(small), V3S_MOVED);
  check("copy is byte-identical", memcmp((void *)A(0x0803C000u), (void *)A(0x08074000u), SZ) == 0, 1);
  /* 2: second start -> nothing done */
  erases = writes = 0;
  check("second start leaves it alone", run(small), V3S_IN_PLACE);
  check("  and does not erase or write", erases + writes, 0);
  /* 3: later big image over the old area, settings already moved -> in place */
  check("bigger image after the move: in place", run(big), V3S_IN_PLACE);
  /* 4: user skipped V0.4: big image, new area blank -> too late, nothing copied */
  memset((void *)A(0x08074000u), 0xFF, SZ);
  erases = writes = 0;
  check("skipped V0.4: old area overwritten", run(big), V3S_OLD_GONE);
  check("  and nothing is written", erases + writes, 0);
  /* 5: a new unit: nothing anywhere */
  memset(flash, 0xFF, sizeof flash);
  check("new unit: fresh", run(small), V3S_FRESH);
  /* 6: write fails -> failed, reported */
  memcpy((void *)A(0x0803C000u), "CFGOK", 5);
  fail_write = 1;
  check("write fails: reported as failed", run(small), V3S_FAILED);
  fail_write = 0;
  /* 7: garbage (not a valid config) in the old area is never copied */
  memset(flash, 0x5A, sizeof flash);
  memset((void *)A(0x08074000u), 0xFF, SZ);
  check("garbage in old area is not copied", run(small), V3S_FRESH);
  printf("%s: %d failure(s)\n", fails ? "FAILED" : "ALL PASSED", fails);
  return fails != 0;
}
