# NanoVNA-F V3 build: changes by version

Each version is one snapshot commit on the branch, with a test plan in the project docs
(`docs/roadmap/`). Build with `make -C NANOVNA_F_V2 V3=1`.

## V0.6: USB serial port and the NanoVNA shell (NanoVNA-Saver)

- **USB serial port** (`usb_cdc.c`, `usb_cdc_desc.h`): a bare-metal CDC ACM device on the AT32F403A's
  USB block, 48 MHz from the PLL (168 MHz / 3.5), the chip's own D+ pull-up. VID/PID `0483:5740`, the
  pair every NanoVNA uses and NanoVNA-Saver looks for. Serial number = the MCU's unique ID, so Windows
  keeps the same COM port number. Windows 10/11, Linux and macOS use their built-in CDC driver.
  - The USB interrupt (IRQ 20) is the **first interrupt this build takes**; everything else stays polled.
    At start every other interrupt is cleared in the NVIC, so nothing the bootloader left enabled fires.
  - If the PC stops reading, output is dropped after 200 ms instead of hanging the unit.
- **NanoVNA text shell** (`v3_shell.h`): `help`, `info`, `version`, `sweep`, `scan` (with output mask),
  `frequencies`, `data 0|1`, `pause`, `resume`. `info` says `NanoVNA-F_V3`, so Saver uses its F_V3
  driver (to 6.3 GHz, 11-801 points); `version` is `0.7.1-DipStick-V3-V0.6`, so Saver uses the one-command
  `scan ... 0b110` sweep. Values are **raw** (no DipStick calibration applied): calibrate in Saver.
  - Commands run between DipStick's own sweeps: a waiting command cuts the current sweep short. They wait
    while a full-screen tool (S21 screen, calibration, menus that block) is open.
  - No `capture` (screenshots) and no `bandwidth` yet; `help` does not list them, so Saver does not try.
- PC tests: `tools/test_v3_shell.c` (Saver's detection, info/version parsing, scan mask output, 801
  points to 6.3 GHz, limits, echo and backspace) and `tools/test_usb_desc.c` (descriptor lengths, IDs,
  endpoints), both in `tools/host_tests.sh`.

## V0.5: 64-bit frequencies, 50 kHz to 6.3 GHz

- **Frequencies are 64-bit on the V3 build** (`freq_t` in `dipstick.c`, `dt_freq_t` in `dt_screens.h`,
  `rf_freq_t` in `rf.h`). `FREQUENCY_MAX` goes from 4.2 GHz to 6.3 GHz, the stock firmware's limit and
  NanoVNA-Saver's F_V3 limit. Every other build keeps 32-bit: F V2 and Rev.C binaries are byte-identical
  to V0.4's, and H4 differs only in its build-time string.
- **Saved S11 calibrations are converted once** at start (V0.2-V0.4 layout, magic `F2TD`, into the new
  layout, magic `F3T6`). The start screen says how many were converted. Calibration preset 4 is now
  **1-6.3 GHz** (was 1-3 GHz); a 1-3 GHz calibration in that slot still loads but no longer matches the
  preset, so recalibrate it.
- **S21 screen ranges**: band, HF, VHF, UHF, **1-3 GHz, 3-6.3 GHz, Full 0.05-6.3 GHz** (was 1-4.2 GHz
  and full 0.05-4.2 GHz). The S21 thru store moves to version 2; version 1 is read once, keeping the
  band, HF, VHF and UHF thru calibrations and dropping the two ranges that changed.
- **Saved antenna results** from V0.4 or older are not shown (their layout changed); save them again.
- **Recalibration notices**: on the first V0.5 start the start screen lists what happened to saved data
  (S11 calibrations kept or lost, S21 thru cals above 1 GHz to redo, old saved results cleared) and stays
  up 8 s instead of 3 s. A calibration that is lost is always announced, never silently dropped.
- **Keypad** accepts frequencies up to the 64-bit limit; the sweep is clamped to 6.3 GHz as before.
- **Program area** in `link_v3.ld` is now 400 KB, with a link-time check that the image ends before the
  settings area (`0x08074000`). V0.5 itself is about 171 KB, so it still ends below `0x0803C000` and
  installing it straight over V0.3 also rescues the old settings, as V0.4 does.
- Checks: `tools/v3_regress.sh` adds 4.4, 5.0, 5.76, 6.0 and 6.3 GHz on both synthesizer types (golden
  re-saved; the old 1254 lines are unchanged). `tools/stock_tune_compare.sh` matches the stock firmware's
  synthesizer words on both types from 23.5 MHz to 6.3 GHz.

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
