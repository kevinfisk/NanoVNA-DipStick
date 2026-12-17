/*
 * DipStick for NanoVNA-F V3: moving the settings area out of the program's way (V0.4).
 * GPL v3 or later, like DipStick.
 *
 * Up to V0.3 the settings, calibrations and S21 thru calibrations sat at 0x0803C000-0x08047FFF, right
 * after a program area of 176 KB. The program needs to grow past that, and update.bin is one flat
 * image, so the settings move to the top of the first 512 KB: 0x08074000-0x0807FFFF (same layout
 * inside). The first V0.4 start copies the old area across, once. Later versions keep this code: when
 * their own image has already covered the old area, there is nothing left to copy.
 *
 * Pure logic with the flash access passed in, so it can be tested on a PC
 * (tools/test_v3_store.c in the project files).
 */
#pragma once
#include <stdint.h>

typedef struct {
  uintptr_t old_base, new_base;     /* the two areas, same size and layout */
  uint32_t size;
  uintptr_t image_end;              /* first address past this firmware's own image */
  int (*valid)(uintptr_t area);     /* 1 if the area holds a good settings sector */
  int (*erase)(uintptr_t addr, uint32_t len);
  int (*write)(uintptr_t addr, const void *data, uint32_t len);
} v3_store_ops_t;

enum {
  V3S_IN_PLACE,          /* the new area already holds settings: nothing to do */
  V3S_FRESH,             /* no settings anywhere: a new unit, or never saved */
  V3S_MOVED,             /* copied from the old area */
  V3S_FAILED,            /* copy did not read back: settings start fresh */
  V3S_OLD_GONE           /* the old area is under this image: too late to copy */
};

static int v3_store_migrate(const v3_store_ops_t *o) {
  if (o->valid(o->new_base)) return V3S_IN_PLACE;
  if (o->image_end > o->old_base) return V3S_OLD_GONE;
  if (!o->valid(o->old_base)) return V3S_FRESH;
  if (!o->erase(o->new_base, o->size)) return V3S_FAILED;
  if (!o->write(o->new_base, (const void *)o->old_base, o->size)) return V3S_FAILED;
  return o->valid(o->new_base) ? V3S_MOVED : V3S_FAILED;
}
