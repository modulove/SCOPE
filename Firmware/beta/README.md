# SCOPE beta firmware

Firmware for testers, before it is released. Each folder is a complete sketch and builds
like the released firmware (same boards, libraries and flags). The `.hex` files are
attached to every release as `<folder>.<board>.hex`; the main download page does not
offer them.

To go back, flash the released firmware for your PCB at
[dl.modulove.io/scope](https://dl.modulove.io/scope/).

## SCOPEv2_beta: v4.6 beta b1

For SCOPE v2 and v2.5 (Nano, Nano with the old bootloader, LGT8F328P). The start screen
shows "beta b1".

**SPEC: spectrum analyzer.** An input mode after TUNER; it needs no DAC.

- 63 bars over linear frequency, levels in dB (0.75 dB per pixel); the dotted lines mark
  a quarter, half and three quarters of the range. The strongest bar is labelled with
  its frequency.
- Param 1: range in six steps, the top frequency is shown in the parameter bar
  (about 0.7 kHz to 22 kHz; the exact values depend on the board's ADC).
- Param 2: gain G:1 to G:8 in 6 dB steps.
- Ranges 1 to 3 switch in the input low-pass against aliasing.
- No library: `SpectrumFFT.h` computes a 128-sample FFT in the capture buffer.

**Display driver.** `ScopeOLED.h` replaces the Adafruit SSD1306 library: SPI only
(hardware SPI on v2.5, bit-banged on v2), the same commands and the same 8 MHz on the
wire. It leaves out the I2C code the library pulled in, which makes room for SPEC on
the LGT8F.

**Fixes**

- Changing the mode saved the current settings into the mode being entered, so every
  mode took over the settings of the previous one.
- The first moment after power-up counted as an encoder step: the cursor moved, or the
  module started one mode back when the settings had been saved while the mode was
  being changed.

**Settings** are kept in the same places as in `Firmware/SCOPEv2`, so switching between
the beta and the release keeps them. SPEC has a slot of its own.
