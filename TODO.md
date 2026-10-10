# ARB2 TODO

Open bugs, things to verify on hardware, and planned improvements. Each entry names the
file and function so it can be found quickly. Move an item to **Done** with the version
number when it is fixed.

## Verify on hardware (version 2.27)

Version 2.27 (the PlatformIO port) changed behaviour in the places listed under **Done**.
None of it has been run on an ARB yet.

- [ ] **JTAG / CPLD programming.** The JTAG library is the public `mrjimenez/JTAG` with a SAM
      pin layer added (`lib/JTAG/src/ArduinoPin.h`). The old build used a private modified copy.
      Program a CPLD with the `JTAG` command before relying on it.
- [ ] **`_sbrk` override.** `MemoryFix.cpp` is linked with `--allow-multiple-definition`
      instead of editing the core. The ELF uses the project version, but check that `new`
      returns NULL when memory runs out.
- [ ] **`SALTWFM` reply.** It now sends a full ACK (`\x06\n\r`) like the other set commands,
      where it used to send `\x06` only. Check that the MIPS host app accepts it.
- [ ] **`SAVE`.** It no longer turns the outputs off. Only the saved copy has its run-time
      flags cleared. `SAVE` and `RESTORE` now reply NAK on failure.
- [ ] **Commands that now apply immediately.** `SWFDIR`, `SFWDPS`, `SREVPS`,
      `TWI_SET_FWDPS`, `TWI_SET_REVPS` and `SWFVEC` now rebuild the DAC buffer as soon as they
      are received.
- [ ] **Points per period.** `SPPP` and `TWI_SET_PPP` accept 4 to 128 only and rebuild the
      waveform tables.
- [ ] Full regression on a module with MIPS: Twave, compression, alternate waveform,
      ARB mode with a sync trigger, sweep, and the calibration commands.

## Open bugs

- [ ] **Power enable polarity is inconsistent.** `Hardware.h` says logic high disables
      `PowerEnable`, and `SPWR ON` drives it LOW. But `TWI_SET_PWR` with 1 drives it HIGH,
      and the end of `setup()` drives it HIGH under the comment "Turn on power supplies".
      Find the correct polarity for each hardware rev and make all three agree.
- [ ] **Heavy work in the TWI interrupt.** `receiveEvent()` runs inside the TWI ISR, but it
      rebuilds waveform tables (`SetWaveformType`, many `sin()` calls), writes FLASH
      (`TWI_SAVE`), and runs serial commands (`TWI_CMD`). Set flags here and do the work in
      `loop()`, the way `FreqUpdate` and `AuxDACupdate` already work.
- [ ] **`TWI_CMD` busy-waits up to 250 ms in the ISR.** `onReceive` already has the whole
      message, so waiting on `Wire.available()` can never get more bytes. Without a `\n` it
      always waits the full timeout.
- [ ] **Alternate frequency forces internal clock.** On entering the alternate waveform,
      `DMAC_Handler` drives `ClockMode` LOW after `SetFrequency`, so external clock mode is
      dropped until the alternate waveform ends. Check whether this is intended.
- [ ] **SPI/I2C calls from interrupts.** `DMAC_Handler` calls `WriteWFrange` (SPI) and
      `SetFrequency`. Only `AD5592writeDAC` guards against re-entry, and its queue holds one
      request, so an older queued write is lost. `AD5592write` and `AD5592readADC` have no
      guard.
- [ ] **`SWFVEC` can be processed half-received.** `ProcessSerial()` runs
      `ProcessVectorString()` whenever `VectorString` is non-empty. That can happen while a
      vector is still arriving, if another command line completes first.
- [ ] **Sweep does not update `ActualFreq`.** `GWFREQ` reports the pre-sweep value during a
      sweep. The sweep also changes only the DMA clock, so it does nothing in ISR mode.
- [ ] **Mode change while running.** `SMODE` and `TWI_SET_MODE` change `ARBparms.Mode`, but
      the DMA/clock stays set up for the old mode until the next enable.
- [ ] **Polled alternate hardware ignores edge modes.** With `ISRcompress` false, `loop()`
      treats the compress line as a level for the alternate waveform, even when
      `AltHwdMode` is 1 or 2 (edge with delay and duration).
- [ ] **`Status` is never set.** `TWI_READ_STATUS` always returns 0.
- [ ] **Voltage test / shutdown not implemented.** `TWI_SET_TST_ENABLE` sets
      `VoltageTestEnable`, which nothing reads (rev 3.0 feature list in `ARB2.cpp`).
- [ ] **Missing range checks** on `TWI_SET_RANGE`, `TWI_SET_FREQ`, `TWI_SET_AFRQ`,
      `STWIADD`, `SARBNUM`, `SWFORD` and `SALTFRQ`.
- [ ] **Saved settings have no layout check.** `RestoreSettings()` only checks the
      signature, so an `ARB_PARMS` layout change restores garbage. `ValidateParms()` now
      catches the fields that size buffers. Add a size or layout version field.
- [ ] **Ramp restarts badly.** A new `SWFVRNG` / `TWI_SET_RANGE` during a ramp keeps the
      old start time and base, so the output can jump.
- [ ] **`MeasureVoltages()` reads without settling.** It switches `MUXSEL` and reads
      straight away, and leaves `MUXSEL` LOW. The readback commands set it HIGH and wait 1 ms.
- [ ] **`GOPT` sends no ACK** before the value, unlike the other `G` commands.

## Questions / cleanup

- [ ] **Direction naming.** The `SWFDIR` comment said "forward = TRUE", while `ARB.h` said
      "true is reversed". In the code, `Direction == true` plays `WaveformR` and uses `fwdPS`.
      Confirm the intended meaning and rename `fwdPS` / `revPS` or the flag to match.
- [ ] **Interrupt-driven waveform mode.** It (`RealTimeTWAVEISR` / `RealTimeARBISR`) is only
      used when the DAC clock is at or below `MINDMAFREQ` (0), so in practice never. It also
      needs `ppp` to be a power of two. Remove it or set a real crossover frequency.
- [ ] **Reverse alternate waveform (type 2).** It mirrors raw DAC counts between channels,
      which ignores the per-channel calibration (noted in the original code).
- [ ] **`receiveEvent()` is very long.** Consider splitting it into a table of handlers like
      the serial command table.
- [ ] **`SerialBuffer` is shared with MIPS** (`lib/SerialBuffer`, copied from the MIPS repo).
      `peek()` always returns 0 and the header has no include guard. Fix it upstream in the
      MIPS repo first.

## Hardware redesign

- [ ] The CPLD (XC2C64A) is obsolete. Plan to replace it and move to an STM32H743, see
      [docs/STM32_Migration.md](docs/STM32_Migration.md). First answer the open questions in
      [docs/CPLD.md](docs/CPLD.md), which need the ARB board schematic.

## Done

### 2.27 (PlatformIO port)
- Ported from the Arduino IDE. Added `include/ARB2.h` for shared declarations, and libraries
  are now taken from GitHub (see README).
- `TWI_SET_FWDPS` / `TWI_SET_REVPS` read the value but never stored it.
- `AD5625()` (3-argument form) returned no value.
- `TWI_CMD` set the serial port to `Serial` (the UART) when it finished, so the USB host
  lost all responses after any TWI command.
- `TWI_SET_VECTOR` could write up to 510 bytes into the 128-byte `ARBwaveform`.
- ARB buffer length (`TWI_SET_BUFFER_LEN`, `SARBBUF`) was unchecked, so the DMA read past
  `ARBbuffer` and could write past the `lliA` / `lliB` arrays. `SetARBchannelRange()` did
  not check the channel or the indexes, so `TWI_SET_SET_CHN_RNG` could write far past
  `ARBbuffer`.
- `SWFVEC` stored characters with no length check into a 200-byte buffer, while a
  128-point vector needs about 640. The buffer is now sized for `PPP` values and writes are
  bounded.
- `FillDACbuffer()` read and stored each sample at the shifted index, so the phase shift commands
  (`SFWDPS`, `SREVPS`, `TWI_SET_FWDPS`, `TWI_SET_REVPS`) had no effect. Not yet tested on hardware.
- Points per period (`TWI_SET_PPP`, `SPPP`) was unchecked. A value over 128 overran the
  waveform tables, and the tables were not rebuilt for the new value.
- The triangle waveform only built the table for the current direction, so a later
  direction change played a stale table.
- `SWFRM` did not set `ARBparms.wft`, so a later direction change switched back to the old
  waveform.
- `SWFDIR`, `SFWDPS`, `SREVPS` and `SWFVEC` had no effect until the next waveform type
  change.
- Leaving the alternate waveform restored the frequency from `ActualFreq`, which left the
  output one divider step lower each time.
- `ProcessSweep()` compared an uninitialized local with `millis()`. It is now static, as the
  2.15 change intended.
- A negative phase shift gave the wrong offset when `ppp` was not a power of two.
- `SAVE` turned the outputs off. `SAVE` and `RESTORE` replied ACK on failure.
- `PUTFLASH` leaked its buffer on every call, did not check the byte count (it could write
  past the end of FLASH), and sent no NAK on failure.
- `ARBPGM` could write anywhere, including over the running program. It is now limited to
  FLASH bank 1 below the settings area.
- `SCALDAC` did not check the channel (an out-of-range channel wrote over `ARBparms`), never
  replied, and could consume the next command's tokens.
- `CALBIAS` used uninitialized values if -1 was entered at the first prompt.
- `SREFMUL` was ignored; 0.545 was hard-coded in `WriteWFrange()`.
- `SDACV` did not clamp the DAC counts, so large values wrapped around.
- A requested frequency of 0 divided by zero.
- The ISR-mode compress buffer was fixed at the `ppp = 32` offset.
- `SACHRNG` could not set the last sample of the buffer.
- `TWI_SWPGO` accepted invalid sweep states.
- `Serial.h` redefined `EOF`. The `Ch2Index` macro was missing parentheses. The `CMDint`
  case fell through to `CMDfloat`.
