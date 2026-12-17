# NanoVNA-F V3 build: changes by version

Each version is one snapshot commit on the branch, with a test plan in the project docs
(`docs/roadmap/`). Build with `make -C NANOVNA_F_V2 V3=1`.

## V0.4: room to grow (settings moved, big buffers above 96 KB)

- **Settings area moved** from `0x0803C000` to `0x08074000` (48 KB, same layout: config, saved results,
  five S11 calibrations, S21 thru calibrations). The first V0.4 start copies the old area across once
  (`v3_store.h`) and says so on the start screen. Nothing needs recalibrating.
  - V0.4 must stay within the old 176 KB program area: it is the release that rescues the old settings
    before a bigger image can overwrite them. **Install V0.4 before any later version.**
  - From V0.5 the program may use up to 400 KB (`0x08010000`-`0x08073FFF`).
- **Big buffers above 96 KB** (`.bss_hi` in `link_v3.ld`): the drawing buffer, the ADC ring, the sweep
  data and the S21 buffers, about 30 KB. Low RAM use drops from about 72 KB to 43 KB, which leaves room
  for USB buffers. The stack keeps 24 KB at the top of 224 KB.
- **Start-screen checks**: the build stops with a message if the RAM is not 224 KB (option byte EOPB0)
  or the flash is under 512 KB. The report line now shows the flash size too:
  `Flash 1024 KB, RAM 224 KB (EOPB0 01FE), stack high`.
- PC test `tools/test_v3_store.c` (run by `tools/host_tests.sh`): the move, a second start, a skipped
  V0.4, a new unit, a failed write and garbage in the old area.
