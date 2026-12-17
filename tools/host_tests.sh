#!/usr/bin/env bash
# Host (PC) unit tests for DipStick Lite code that can't run in the simulators:
# the DSP table and ISR math, printf formats, analyzer math, calibration repair.
# Run from anywhere:  tools/host_tests.sh
# Also checks that every %f in the Lite build goes through ARG_F() (check_argf.py).
set -euo pipefail
cd "$(dirname "$0")/.."
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
CFLAGS="-O2 -Wall -Wextra -Wno-unused-function -Werror"
run() {   # name, extra gcc args...
  local name=$1; shift
  gcc $CFLAGS "$@" -o "$T/$name" "tools/test_$name.c" -lm
  echo "== test_$name"; "$T/$name" | tail -n 2
}
run chprintf
# NanoVNA-F V3: the V0.4 settings-area move (NANOVNA_F_V2/v3_store.h)
run v3_store -INANOVNA_F_V2
# NanoVNA-F V3 V0.6: the USB shell as NanoVNA-Saver drives it, and the USB descriptors
run v3_shell -INANOVNA_F_V2
run usb_desc -INANOVNA_F_V2
# Generator band tables: the H4's (F303) and the H/Lite's
run si5351 -DNANOVNA_F303 -Itools/sim/stub -I. -Ivna_modules
run si5351 -Itools/sim/stub -I. -Ivna_modules
python3 tools/check_argf.py
python3 tools/check_argf.py SMITH=1
