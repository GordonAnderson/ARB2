# ARB on STM32: proposal

Notes on moving the ARB from the SAM3X8E to an STM32 and removing the obsolete CPLD. This
is a proposal and nothing in it has been built or measured. The numbers come from the
current firmware and datasheet clock rates.

## Recommendation

Use the **STM32H743ZIT6 (LQFP-144)**, the same part as MIPS Rev 6
([MIPS_STM32](https://github.com/GordonAnderson/MIPS_STM32)). That way the ARB shares the
STM32Cube HAL/LL toolchain, the serial command processor and the TWI code with MIPS. The
part has a 16-bit FMC bus for the DACs, 32-bit timers, 1 MB of RAM, and dual-bank flash.

An STM32G474 has a high-resolution timer, but its 128 KB of RAM is barely more than the
SAM3X's, and it wouldn't share a part with MIPS.

## What improves

| Today (SAM3X8E, 84 MHz Cortex-M3) | STM32H743 |
|---|---|
| The timer counts at 42 MHz. At 40 kHz and 32 points per period the divider is about 33, so the nearest settable frequencies are about 3 % (~1.2 kHz) apart. | Timers run at about 220 MHz, so the divider is about 172 and the steps are about 0.6 % apart, roughly 5× finer. |
| The DMA copies memory to memory and is paced by CPLD wait states. It moves at most 4095 words per descriptor, so the buffer is split across linked lists, with an interrupt on every pass. | The timer triggers each DMA transfer directly, with up to 65,535 items per transfer. The DMA's double-buffer mode switches between the waveform and the alternate (compress) period by swapping two pointers. |
| Sync goes through an interrupt, a 1 µs delay, a pin read, then a `ResetTMR` restart. | The sync pin starts the output timer in hardware. |
| No floating-point unit. Rebuilding a waveform takes about 2,000 software `sin()` calls (estimated at tens of ms), currently run inside the TWI interrupt. | The M7 has a hardware FPU, so the same rebuild should take well under 1 ms. |
| 96 KB of RAM, 78 % used. The ARB buffer holds 8,000 samples. | 1 MB of RAM. The 512 KB AXI SRAM holds about 60,000 samples. |
| Firmware updates go through `ARBPGM` to bank 1, then `MOVEIT` boots a separate mover program that copies the image into bank 0. | Write the new image to the other flash bank and swap banks. No mover program needed. |

What does **not** necessarily improve is the maximum Twave frequency. The 8-bit DACs and
the HV amplifiers on the ARB AMP may set that limit. Measure the amp slew rate at the
highest frequency in use before counting on more. Moving to 10- or 12-bit DACs would
improve waveform quality more than the processor change.

## Removing the CPLD

The CPLD holds 11 gates and 2 flip-flops (see [CPLD.md](CPLD.md)). Each function maps to
the H743:

| CPLD function | STM32H743 replacement |
|---|---|
| `NWAIT` sample pacing | Not needed. A timer update event triggers the DMA, which moves the 4 halfwords (8 bytes) to the FMC address as one 4-transfer burst. If only the low address lines go to the DACs, the incrementing address wraps onto the same 4 registers, as it does today. |
| `LDAC`, internal clock | A PWM channel on the same timer, placed late in the period after the DMA writes are done. |
| `LDAC`, external clock | The `EXTCLK` edge triggers the timer in hardware: the DMA request fires on the edge, and a one-pulse output generates `LDAC` a fixed delay later. Jitter is about 1 timer tick (~4.5 ns). |
| `WR0` / `WR1` | The FMC write line `NWE` drives the DACs' write pins, with chip select from `NE1` if the DACs have a CS pin. Otherwise use `NWE` alone (nothing else is on the bus) or add one 74LVC1G32 OR gate. |
| `EXTCLKOUT` | Exporting the internal clock is a timer output. Passing `EXTCLKIN` straight through can't be done with zero delay in a processor, so if it's still needed, use a 74LVC1G157 2:1 mux with `MODE` as a GPIO. |
| `EXTSELOUT` | A GPIO. |
| Glitch masking during frequency changes | The timer buffers the new period and compare values and loads them at the next update, so the frequency changes without a glitch. |
| JTAG programming | Removed, along with the `JTAG` command and `lib/JTAG`. |

Expected glue logic: none, or a 74LVC1G157 and possibly a 74LVC1G32.

## Risks and things to check

- **DMA and the data cache.** The DAC buffers must be in a non-cacheable MPU region. The
  general-purpose DMA (DMA1/2) can't reach DTCM, so put the buffers in AXI SRAM or SRAM1–3.
- **FMC timing against the DAC datasheet:** setup, hold and write pulse width, in units of
  the 220 MHz bus clock. Also confirm 3.3 V logic levels.
- **The 4-write burst must finish well before `LDAC`** at the highest sample rate. Check on a
  Nucleo-H743 board wired to the DACs before laying out a board.
- **A new board and a full firmware port.** Arduino SAM code does not carry over; reuse the
  MIPS_STM32 infrastructure where possible.
- The open questions in [CPLD.md](CPLD.md) (DAC `LDAC` behaviour, clock wiring) need
  answering from the board schematic first.

## Suggested next steps

1. Get the ARB and ARB AMP schematics and answer the open questions in CPLD.md.
2. Bench test on a Nucleo-H743: timer-triggered DMA bursts to the FMC driving the current
   DACs, with `LDAC` from a timer channel, in both internal and external clock modes.
3. Measure the analog chain's maximum frequency to set the target sample rate.
4. Choose the DACs (keep the 8-bit parts, or move to 10/12-bit) and lay out the board.
