# Midscale glitch test procedure

A narrow positive glitch, about one step tall, shows on every output channel at the same
point of each channel's sine: on the downward slope. It doesn't change with waveform
frequency. Seen in TWAVE mode, SIN waveform, ppp = 32, CPLD hardware.

This procedure decides between two causes:

1. **The DAC's own midscale glitch.** The AD7305 specifies a 15 nV·s typical DAC glitch,
   and its Figure 25 "Midscale Transition Glitch" shows the 0x80 → 0x7F transition. That
   transition happens at the downward zero crossing, where all 8 bits flip. If this is the
   cause, the fix is analog (an output filter or deglitch stage), not firmware.
2. **Bus or `LDAC` timing that misses the AD7305 minimums**, which makes the glitch
   worse. A marginal write hurts most when all 8 bits change at once.

## Background: our timing against the AD7305 datasheet

The AD7305's `WR` and `LDAC` inputs are level-sensitive. The DAC registers are transparent
while `LDAC` is low, and the input register is transparent while `WR` is low (datasheet
Table 6). One SMC count is 11.9 ns (84 MHz). One timer count is 23.8 ns (42 MHz).

| Parameter | AD7305 min, 5 V (3 V) | XPT preset | CPLD preset |
|---|---|---|---|
| Write width tWR | 50 ns (60) | 3 counts = **36 ns** (fails) | 5 counts = 60 ns |
| Data setup tDS | 40 ns (60) | ≤ 36 ns (fails) | ≤ 60 ns |
| `LDAC` pulse width tLDW | 50 ns (60) | 2 timer counts = **48 ns** (short) | same |

If the DAC supply (VDD) is 3.3 V, the 3 V column applies, and the CPLD preset is only just
at the limit.

`setup()` applies the bus presets ([src/ARB2.cpp](../src/ARB2.cpp), the `Parallel` setup
after `dmac_enable()`). **`XPtiming` defaults to TRUE and takes priority over `CPLD`**, so a
board with `CPLD` = TRUE may still be running the XPT timing. There is no command that
reads `XPT` back, so set it explicitly in every test.

The firmware's maximum TWAVE rate is 2.56 MHz/ppp (80 kHz at ppp = 32), or 390 ns per
sample. With the CPLD preset, the 4 writes per sample take about 4 × 71 = 286 ns, so turning
off XPT should not reduce the usable frequency range. Check this in Test 2.

## Equipment and setup

**Firmware:** use a build that includes the GAA-modified Parallel library in `lib/Parallel`
(commit bf7ff7f, or `firmware/ARB2-V2.27.bin` from that commit or later). Earlier
PlatformIO builds forced the SMC to an 8-bit bus, which splits each DAC write into byte
cycles, so the timing analysis above doesn't apply to them. Run `GVER` and note the
version. The glitch has been seen on every build, including the original Arduino IDE
builds that always used the 16-bit library, so the 8-bit bus problem is not its cause.

- Scope with at least 200 MHz bandwidth. Probe one output channel: the DAC output if you
  can reach it, otherwise the amplified channel output.
- A second probe on `LDAC` (the CPLD's `LDAC` output pin, or the AD7305's `LDAC` pin) for Test 3.
- Serial terminal on the native USB port. Commands end with `\n` or `;`. ACK is 0x06.

Base waveform for every test:

```
SMODE,TWAVE
SWFRM,SIN
SPPP,32
SWFREQ,20000
SWFENA
```

Trigger on the channel and zoom in on the downward zero crossing. Write down the range,
offset and DAC reference (`GWFVRNG`, `GWFVOFF`, `GDACREF`) so the conditions can be
repeated.

### How to measure the glitch

At the glitch, record:

- **Height** H (V), measured from the step it sits on.
- **Width** W (ns) at half height.
- **Step height** S (V), the normal sample-to-sample step at that point.
- **Effective width** = (½ × H × W) / S, in ns. The output gain cancels out, so this
  compares directly with the datasheet.

The expected effective width for the DAC's own glitch is 15 nV·s divided by the step
voltage at the DAC: `step_counts × DACref / 256`. For example, a 25-count step with a 3.0 V
reference gives 25 × 11.7 mV = 293 mV, and 15 nV·s / 0.293 V ≈ **50 ns**.

## Test 1: does the glitch follow the midscale code?

This is the decisive test, and it needs no firmware change.

1. With the base waveform running, record where the glitch sits. Is it exactly at the
   downward zero crossing? Measure the glitch as above.
2. Look closely at the **upward** zero crossing. Record any glitch there: size and polarity.
   A smaller glitch, a negative one, or none at all is consistent with a midscale glitch.
3. Move the code crossing away from the waveform's zero point. Use either method:
   - Add a DC offset: `SWFVOFF,<v>`, large enough to move the zero crossing by several
     samples. Then return to the original value.
   - Or reduce the amplitude: `SWFVRNG,<v>` at about half the original value.
4. Watch where the glitch goes:
   - **It follows the point where the output crosses midscale (code 128 → 127):** it's
     the DAC's own glitch. Go on to Test 2 to see how much timing adds.
   - **It stays at the same point in the period:** it's not the midscale glitch. Stop here
     and report the position. The next suspect is the DMA buffer wrap.

## Test 2: bus write timing (XPT off)

1. Select the CPLD preset (60 ns write pulse) and reboot so `setup()` applies it:
   ```
   XPT,FALSE
   CPLD,TRUE
   SAVE
   RESET
   ```
2. Run the base waveform again and measure the glitch at the same point.
3. Check the top of the range: `SWFREQ,80000`. Confirm the waveform is clean and that
   `GWFREQ` reports the expected frequency.
4. If you use external clock mode, check it now: `SEXTCLK,TRUE` with a clock applied. The
   XPT preset was added for external clock operation (8/21/18), so this is the setting most
   likely to break.
5. To go back to XPT:
   ```
   XPT,TRUE
   SAVE
   RESET
   ```

## Test 3: `LDAC` pulse width (needs a firmware build)

The current pulse is 2 timer counts (48 ns). The AD7305 needs 50 ns (60 ns at 3 V).

**Caution:** the registers are transparent while `LDAC` is low. A wider pulse can overlap
the next sample's write 0. That would show the next value early on channels 0 and 4 (output
1 on each DAC). Scope `LDAC` against the DAC `WR` (or SMC `NWE`) before and after the change.

1. Before changing anything, capture `LDAC` and `WR` together. Measure:
   - the `LDAC` low width
   - the time from `LDAC` going low to the end of the held write 3
   - the time from `LDAC` going low to the start of the next write 0 (`WR` going low)
2. In [src/ARB2.cpp](../src/ARB2.cpp), change both calls (one in `SetFrequency()`, one in
   `SetEnable()`):
   ```cpp
   DMAclk.setTIOAeffect(clkdiv - 2, TC_CMR_ACPA_CLEAR | TC_CMR_ACPC_SET);
   ```
   to
   ```cpp
   DMAclk.setTIOAeffect(clkdiv - 3, TC_CMR_ACPA_CLEAR | TC_CMR_ACPC_SET);   // 71 ns LDAC
   ```
3. Build, upload, and repeat the measurements from step 1 and the glitch measurement.
4. Check that the next write 0 still starts **after** `LDAC` returns high. If it starts
   while `LDAC` is low, the wider pulse can't be used without changing the bus timing too.
   Check channels 0 and 4 for an early step.
5. Run Tests 1 and 2 in both XPT settings with the new width if time allows.

## Results

| Test | XPT | `LDAC` width | Glitch H | Glitch W | Step S | Effective width | Position / notes |
|---|---|---|---|---|---|---|---|
| 1 base | TRUE | 48 ns | | | | | |
| 1 offset moved | TRUE | 48 ns | | | | | |
| 1 upward crossing | TRUE | 48 ns | | | | | |
| 2 | FALSE | 48 ns | | | | | |
| 2 at 80 kHz | FALSE | 48 ns | | | | | |
| 3 | TRUE | 71 ns | | | | | |
| 3 | FALSE | 71 ns | | | | | |

## Interpreting the results

- **The glitch follows midscale, and the effective width is near the expected value
  (about 50 ns) in every timing setting:** it's the AD7305's own glitch. Fix it with an RC
  low-pass on each output, with the corner well below 1/(glitch width) and well above the
  highest waveform harmonic you need, or with a deglitch / sample-and-hold stage.
  Keep the timing settings that meet the datasheet.
- **The glitch follows midscale, but shrinks clearly with XPT off or a wider `LDAC`:**
  timing was making it worse. Make the compliant setting the default (`XPtiming` and/or
  the `LDAC` width), then decide whether what's left needs filtering.
- **The glitch does not follow midscale:** it's not the DAC glitch. Report its position in
  the period and whether it changes with `SPPP`. The next suspect is the DMA buffer wrap
  in `DMAC_Handler` ([src/Hardware.cpp](../src/Hardware.cpp)).
