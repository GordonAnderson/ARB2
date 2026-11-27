# ARB2

Firmware for the GAA Custom Electronics **ARB module**, an 8-channel arbitrary waveform
generator for the MIPS system. It is used to drive traveling wave (Twave) ion devices.
The module has an integrated Atmel SAM3X8E (Arduino Due compatible, 84 MHz Cortex-M3) and
supports hardware rev 4.1 and later.

Current version: **2.27**. The revision history is at the top of [src/ARB2.cpp](src/ARB2.cpp),
and open issues are in [TODO.md](TODO.md).

## What it does

The firmware has two operating modes:

- **TWAVE mode.** All 8 outputs play the same waveform, each shifted 1/8 of a period (45°)
  from the one before. The waveform can be sine, ramp, triangle, pulse, or a user-defined
  ARB vector. Each period has 4 to 128 points (32 by default), and the module supports
  direction reversal, phase shift, compression, an alternate waveform, and
  frequency/amplitude sweeps.
- **ARB mode.** A conventional arbitrary waveform generator with a buffer of up to 8000
  samples per channel. It plays the buffer a set number of times on each sync trigger.

The waveform buffer is streamed by DMA to two memory-mapped quad 8-bit DACs on the 16-bit
parallel bus (SMC). The DMA clock comes from the timer, or from an external clock through
the CPLD. An AD5592 on SPI sets the voltage range, offset and aux outputs. The processor's
own DACs set the two board bias outputs.

## Interfaces

| Interface | Use |
|---|---|
| TWI (I2C) slave, `Wire`, default address `0x40` | Control from the MIPS controller. Command codes are the `TWI_*` constants in [include/ARB.h](include/ARB.h). |
| Native USB serial | ASCII host commands, calibration, FLASH upload and download, and CPLD programming. |
| `Wire1` (I2C master) | Readback muxes (AD728 or LTC1380) on the ARB AMP board. |
| Line 1 (A6) / Line 2 (pin 22) | Hardware sync and compress inputs. Either function can be moved to either line with `SSYNCLINE` / `SCOMPLINE`. |

### Serial commands

Commands are comma-delimited and end with `\n` or `;`. Commands starting with `S` set a
value and reply with ACK (`0x06`). Commands starting with `G` reply with ACK followed by
the value. An invalid command or argument returns NAK (`0x15`) and sets the error code
read by `GERR`. `GCMDS` lists every command. The full table, with a comment on each entry,
is `CmdArray` in [src/Serial.cpp](src/Serial.cpp).

Commonly used commands:

| Command | Description |
|---|---|
| `GVER` | Firmware version |
| `SMODE,TWAVE` / `SMODE,ARB` | Select the mode |
| `SWFENA` / `SWFDIS` | Start / stop waveform generation |
| `SWFREQ,f` | Frequency in Hz |
| `SWFRM,SIN` | Waveform type: `SIN`, `RAMP`, `TRIANGLE`, `PULSE`, `ARB` |
| `SWFVEC,v1,v2,...` | ARB waveform points, -100 to 100 |
| `SWFVRNG,v` / `SWFVOFF,v` / `SWFVAUX,v` | Range, offset and aux voltages |
| `SWFDIR,TRUE` | Twave direction |
| `SWFCMP,TRUE` / `SWFORD,n` | Compression on/off, compression order |
| `SAVE` / `RESTORE` | Save settings to FLASH / load them |
| `CALAUX`, `CALOFF`, `CALRNG`, `CALCHN,n`, `CALBIAS,n` | Interactive calibration |

## Building

This is a [PlatformIO](https://platformio.org) project (`env:dueUSB`, `atmelsam`, Arduino
framework).

```sh
pio run                 # build
pio run -t upload       # build and upload over the native USB port
```

Every build also copies the binary to `firmware/ARB2-V<version>.bin`. The version
number comes from the `Version` string in `src/ARB2.cpp`, and the copy is made by
[rename_firmware.py](rename_firmware.py).

`platformio.ini` links with `-Wl,--allow-multiple-definition`. This lets
[src/MemoryFix.cpp](src/MemoryFix.cpp) replace the core's `_sbrk`, so `malloc` and `new`
return NULL when memory runs out. With the Arduino IDE this needed a hand-edited
`syscalls_sam3.c`.

### Libraries

No libraries are taken from the build machine. Everything is either in `lib/` or pulled
from GitHub:

| Library | Source |
|---|---|
| `MIPStimer`, `SerialBuffer`, `DueFlashStorage` | `lib/`, copied from [GordonAnderson/MIPS](https://github.com/GordonAnderson/MIPS) `lib/` |
| `JTAG` (`PlayXSVFJTAGArduino`) | `lib/JTAG`, from [mrjimenez/JTAG](https://github.com/mrjimenez/JTAG) 1.0.18 with a SAM pin layer added (see below) |
| `Parallel` | `lib/Parallel`, the GAA-modified [delsauce/ArduinoDueParallel](https://github.com/delsauce/ArduinoDueParallel) with 16 bit bus support. The upstream version forces an 8 bit bus and must not be used |
| `Wire`, `SPI` | Arduino SAM core |

On rev 4.2 and later boards, the CPLD JTAG pins are wired to processor pins that the Due
pin table doesn't include. `lib/JTAG/src/ArduinoPin.h` has an `ARDUINO_ARCH_SAM` path that
calls `mydigitalPinToBitMask`, `mydigitalPinToPort` and `mypinMode` in
[src/Hardware.cpp](src/Hardware.cpp). Those functions map the JTAG pin numbers (`TMS`,
`TDI`, ... in `Hardware.h`) to the right PIO pins.

## Project layout

| Path | Contents |
|---|---|
| `src/ARB2.cpp` | `setup()` / `loop()`, waveform generation, clocking, the TWI command handler, and the serial command handlers |
| `src/Hardware.cpp` | DMA engine, AD5592 / AD5593 / AD5625 drivers, readback muxes, option jumpers, CPLD JTAG pins, and FLASH upload/download |
| `src/Serial.cpp` | Serial command table and parser, plus the input ring buffer |
| `src/Calibration.cpp` | Interactive calibration routines |
| `src/MemoryFix.cpp` | `_sbrk` replacement and `freeMemory()` |
| `include/ARB2.h` | Declarations shared between the source files |
| `include/ARB.h` | TWI command codes and `ARB_PARMS`, the saved parameter block |
| `include/Hardware.h` | Pin assignments, DAC channels, and DMA helpers |
| `docs/CPLD.md` | What the XC2C64A CPLD does and how the firmware depends on it |
| `docs/STM32_Migration.md` | Proposal for moving to an STM32H743 and removing the obsolete CPLD |

## Settings storage

`ARB_PARMS` is written as raw bytes to the last 1000 bytes of FLASH (`NonVolStorage`).
Settings are restored at boot if the stored signature matches. `GETFLASH` / `PUTFLASH`
transfer this block to and from the MIPS host app as hex with an 8-bit CRC. Run-time state
(enable, sync, compression and alternate waveform flags) is cleared in the saved copy, so
the module always powers up idle.

## Firmware and CPLD updates

- **ARB firmware.** `ARBPGM,address,size` writes a hex image into FLASH bank 1 (the
  firmware rejects any address outside bank 1). The ARB image goes to `0xD0000` and the
  mover application to `0xC0000`. `MOVEIT,5410` then boots the mover, which copies the
  image into bank 0 and restarts.
- **CPLD (rev 4.2+).** The `JTAG` command plays an XSVF file streamed over USB. It is used
  with the uploader in the [JTAG library](https://github.com/mrjimenez/JTAG/tree/master/extras/python).

## Hardware options

The option jumper block, added on rev 4.2, is read by `readOptionPins()`. A position is
active when its jumper is installed:

| Position | Function |
|---|---|
| 1 | Use DACoffsetA to set the ARB AMP reference to range × `RefMultiplier` (rev 5.0 ARB) |
| 2 | LTC1380 readback mux; without the jumper, the AD728 mux is used |
| 3 | Not used |

`ARBparms.rev` (set with `SREV`) is a behaviour flag, not the firmware version. At 3 or
above, calibration also calibrates the readbacks, and the reference multiplier
(`SREFMUL`) is used.
