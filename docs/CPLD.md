# ARB CPLD (XC2C64A) reference

What the CPLD on the rev 4.x ARB does, and how the firmware depends on it. The CPLD
(Xilinx CoolRunner-II **XC2C64A-5-VQ44**) is obsolete. This document is the reference for
replacing it (see [STM32_Migration.md](STM32_Migration.md)) and for supporting boards
already in the field.

**Source:** ISE 14.7 schematic project `MIPS/ARB/Xilinx/ARB2.0`. The design was drawn as a
schematic (`ARB.sch`). The analysis below comes from the generated Verilog (`ARB.vf`,
12/25/2020), the fitter equations (`ARB.rpt`, 12/28/2020) and the pin constraints
(`ARB.ucf`). The schematic, the Verilog and the fitted equations all match, and the
programming files built from them are `ARB.jed` / `ARB.xsvf`. Field boards are programmed
by playing `ARB.xsvf` through the firmware's `JTAG` command.

The board schematic was not available, so anything about what connects outside the CPLD
is inferred from the firmware. Open questions are listed at the end.

## Pins

| Pin | Signal | Dir | Connected to (from the firmware) |
|---|---|---|---|
| 33 | `NCS0` | in | SAM3X SMC chip select 0, the DAC bus at `0x60000000` |
| 34 | `NWE` | in | SMC write strobe |
| 38 | `A0` | in | SMC A0. **Not used** inside the CPLD |
| 37 | `A1` | in | SMC A1, halfword address bit 0 |
| 36 | `A2` | in | SMC A2, halfword address bit 1 |
| 30 | `TIOA0` | in | Timer 0 output (`DMAclk`), the internal sample clock |
| 44 | `MODE` | in | Firmware `ClockMode` (pin 23), high = external clock |
| 43 | `EXTCLK` | in | External sample clock |
| 1 | `EXTCLKIN` | in | External clock input, passed through to `EXTCLKOUT` |
| 22 | `EXTSELIN` | in | Firmware `ExtClockSel` (pin 24), MIPS / EXT clock source |
| 29 | `WR0` | out | DAC 0 write strobe |
| 28 | `WR1` | out | DAC 1 write strobe |
| 27 | `LDAC` | out | Both DACs' update input |
| 23 | `NWAIT` | out | SMC NWAIT, holds the bus to pace the DMA |
| 42 | `EXTCLKOUT` | out | Exported clock |
| 39 | `EXTSELOUT` | out | Clock source select output |

All I/O is LVTTL, with 3.3 V on the I/O banks.

## Logic

Fitted equations, from `ARB.rpt`:

```
WR0 = WR1     = NOT (NOT NCS0 AND NOT NWE)                 -- low while NCS0 and NWE are both low

LDAC          = (TIOA0 AND NOT MODE) OR (MODE AND NOT Q36)
EXTCLKOUT     = (TIOA0 AND NOT MODE) OR (MODE AND EXTCLKIN)
EXTSELOUT     = MODE AND EXTSELIN

Q13 (NWAIT)   D = NOT NCS0 AND A2 AND NOT A1, clocked on NWE rising, cleared while LDAC is low
NWAIT         = NOT Q13
Q36           D = Q13, clocked on EXTCLK falling, cleared while NWE is high
```

## How it works

### DAC bus

The two quad 8-bit DACs share the 16-bit data bus: DAC 0 is on D0–D7 and DAC 1 is on
D8–D15. Both get the same write strobe. The channel is selected by the halfword address
(A1, A2), which must be wired straight from the bus to the DACs' address pins, since the
CPLD doesn't drive them. A 16-bit write to halfword *n* loads channel *n* of DAC 0 and
channel *n* of DAC 1, which gives the firmware's channel order (`Ch2Index`: channels 0–3
in the low bytes, 4–7 in the high bytes).

One sample is 4 halfword writes (8 bytes). The DMA writes them as two 32-bit words, and
the SMC splits each into two 16-bit cycles.

### Sample pacing (DMA mode)

The SAM3X DMA copies memory to memory as fast as it can. The CPLD holds it to one sample
per sample clock using the SMC `NWAIT` input. The firmware turns on wait states with
`Parallel.setMode(0, 0x20)`.

1. Writes 0, 1 and 2 of a sample complete normally, loading the DACs' input registers.
2. When write 2 (A2 = 1, A1 = 0) finishes, the rising edge of `NWE` sets Q13, which drives
   `NWAIT` low.
3. Write 3 starts and is held by the SMC, with `NWE` held low.
4. `LDAC` goes low, either from the internal or the external clock (see below). That clears
   Q13, releasing `NWAIT`.
5. Write 3 completes while `LDAC` is low, and the DACs update all 8 outputs. The firmware
   timing assumes the DAC registers pass data through while `LDAC` is low.
6. The DMA moves on to the next sample and stops again at its write 3.

### Internal clock (`MODE` = 0)

`LDAC = TIOA0`. `SetFrequency()` / `SetEnable()` program timer 0 with
`setTIOAeffect(clkdiv - 2, ACPA_CLEAR | ACPC_SET)`. That makes `TIOA0` a short low pulse
(2 timer counts, about 48 ns at 42 MHz) once per sample period, and that pulse is the
DAC update window. `EXTCLKOUT` exports `TIOA0`.

### External clock (`MODE` = 1)

The falling edge of `EXTCLK` sets Q36, but only while a write is being held (Q13 set and
`NWE` low). Q36 drives `LDAC` low, which releases `NWAIT`. The write completes, `NWE`
goes high, and that clears Q36, ending the `LDAC` pulse. The pulse times itself: it starts
at the clock edge and ends when the held write completes. `EXTCLKOUT` passes `EXTCLKIN`
through, and `EXTSELOUT` follows `EXTSELIN`.

`SetFrequency()` sets `MODE` high while it reprograms the timer. That keeps glitches on
`TIOA0` from reaching `LDAC`, as a side effect of switching to the external path.

### Interrupt-driven mode

Below `MINDMAFREQ` the firmware turns off wait states and holds `TIOA0` low. `LDAC` then
stays low, the DACs pass every write straight through, and `NWAIT` is ignored.

## Firmware that depends on the CPLD

- `Parallel` setup and the `CPLD` / `XPtiming` options in `setup()`: SMC cycle timing for the
  CPLD logic.
- `Parallel.setMode(...)` in `SetEnable()` / `SetDisable()`: turns `NWAIT` wait states on
  and off.
- `setTIOAeffect(...)` in `SetFrequency()` / `SetEnable()`: shapes the `LDAC` pulse.
- `ClockMode` / `ExtClockSel` pins, `SEXTCLK` / `SEXTSRC` and `TWI_SET_EXT_CLOCK` /
  `TWI_SET_SEXTSRC`: drive `MODE` and `EXTSELIN`.
- `JTAGplay()`, the `JTAG` command, `lib/JTAG`, and the JTAG pin table in `Hardware.cpp`:
  in-system programming of the CPLD.

## Open questions (need the board schematic)

1. **DAC part number and `LDAC` behaviour.** Are the registers transparent while `LDAC` is
   low, or do they update on an edge? What is the minimum `LDAC` pulse width?
2. **How `EXTCLK` (pin 43) relates to `EXTCLKIN` (pin 1) and `EXTCLKOUT` (pin 42).** For
   example, does `EXTCLKOUT` go out to the clock adapter or backplane and return as
   `EXTCLK`? What does `EXTSELOUT` drive?
3. **Is `NWAIT` connected to anything other than the SAM3X?**
