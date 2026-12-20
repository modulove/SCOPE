// SpectrumFFT.h - 128-sample real FFT in 256 bytes, no library.
//
// The 128 real samples are packed as 64 complex values (even sample = real,
// odd sample = imaginary), run through a 64-point radix-2 FFT (int16, halved
// at every stage so nothing can overflow) and split into the 64 bins of the
// 128-point real transform. Everything happens in place in the caller's
// 256-byte buffer, so the spectrum needs no RAM beyond the capture buffer.
//
// specCompute(buf): buf[0..127] = 8-bit ADC samples in, buf[1..63] = levels
// out, 4 per octave of power (0.75 dB per step): a full-scale sine reads ~83,
// a sine 6 dB lower ~75. buf[0] (DC) is set to 0. DC is removed and a Hann
// window applied first.
//
// Written for size on AVR: every product goes through specMul(), helpers are
// not inlined. Integer widths are spelled out so a PC build computes the same
// as the 16-bit-int AVR.
#pragma once
#include <stdint.h>

#ifndef SPEC_PROGMEM
  #include <avr/pgmspace.h>
  #define SPEC_PROGMEM PROGMEM
  #define SPEC_RD(p) ((int16_t)pgm_read_word(p))
#endif
#define SPEC_NOINLINE __attribute__((noinline))

// cos(2*pi*k/128) * 16384, k = 0..32 (a quarter period)
const int16_t specCosQ[33] SPEC_PROGMEM = {
  16384, 16364, 16305, 16207, 16069, 15893, 15679, 15426,
  15137, 14811, 14449, 14053, 13623, 13160, 12665, 12140,
  11585, 11003, 10394,  9760,  9102,  8423,  7723,  7005,
   6270,  5520,  4756,  3981,  3196,  2404,  1606,   804,
      0
};

// cos(2*pi*n/128) in Q14 for any n (taken mod 128). sin(x) = cos(x - 32).
static SPEC_NOINLINE int16_t specCos(uint8_t n) {
  n &= 127;
  if (n > 64) n = 128 - n;                 // cos is even
  if (n > 32) return -SPEC_RD(&specCosQ[64 - n]);
  return SPEC_RD(&specCosQ[n]);
}

// a*b / 2^15, rounded: a Q14 factor times a value, halved
static SPEC_NOINLINE int16_t specMul(int16_t a, int16_t b) {
  uint32_t p = (uint32_t)((int32_t)a * b + 16384);
  return (int16_t)(uint16_t)((p << 1) >> 16);
}

// Power to level: about 4*log2(re^2 + im^2) - 4
static SPEC_NOINLINE uint8_t specLevel(int16_t re, int16_t im) {
  uint32_t p = (uint32_t)((int32_t)re * re) + (uint32_t)((int32_t)im * im);
  uint8_t h = 0;
  while (p >= 8) { p >>= 1; h += 4; }      // p ends in 0..7: 4..7 = mantissa
  return h + (uint8_t)p;
}

static void specCompute(uint8_t *buf) {
  int16_t *z = (int16_t *)buf;             // z[2m] = re, z[2m+1] = im, m = 0..63
  uint8_t n;

  // DC removal: mean of the 128 samples
  uint16_t sum = 64;
  n = 0;
  do sum += buf[n]; while (++n < 128);
  uint8_t mean = sum >> 7;

  // Widen to int16 back to front (z[n] covers bytes 2n..2n+1 >= n) with a
  // Hann window (1 - cos) / 2. +/-255 << 6 fits int16; the window halves it,
  // so later sums of two values still fit.
  n = 128;
  do { n--; z[n] = specMul((int16_t)((int16_t)buf[n] - mean) << 6, 8192 - (specCos(n) >> 1)); } while (n);

  // 64-point complex FFT: bit-reverse, then 6 radix-2 stages, each halved
  uint8_t j = 0;
  for (uint8_t i = 1; i < 64; i++) {
    uint8_t bit = 32;
    while (j & bit) { j ^= bit; bit >>= 1; }
    j |= bit;
    if (i < j) {
      uint32_t *a = (uint32_t *)&z[2*i], *b = (uint32_t *)&z[2*j], t = *a;
      *a = *b; *b = t;
    }
  }
  for (uint8_t len = 1, tw = 64; len < 64; len <<= 1, tw >>= 1) {
    for (uint8_t m = 0; m < len; m++) {
      int16_t wr = specCos(m * tw);        // W = exp(-j 2 pi m / (2 len))
      int16_t wi = -specCos(m * tw - 32);
      for (uint8_t a = m; a < 64; a += len << 1) {
        int16_t *pa = &z[2*a], *pb = pa + 2 * len;
        int16_t tr = specMul(wr, pb[0]) - specMul(wi, pb[1]);
        int16_t ti = specMul(wr, pb[1]) + specMul(wi, pb[0]);
        int16_t ar = pa[0] >> 1, ai = pa[1] >> 1;
        pb[0] = ar - tr; pb[1] = ai - ti;
        pa[0] = ar + tr; pa[1] = ai + ti;
      }
    }
  }

  // Split: X[k] = E + W^k O and X[64-k] = conj(E - W^k O), with
  // E = (Z[k] + conj Z[64-k]) / 2, O = -j (Z[k] - conj Z[64-k]) / 2,
  // W^k = exp(-j 2 pi k / 128). O is kept doubled; specMul halves it.
  for (uint8_t k = 1; k <= 32; k++) {
    int16_t *pk = &z[2*k], *pm = &z[2*(64 - k)];
    int16_t er = (pk[0] + pm[0]) >> 1, ei = (pk[1] - pm[1]) >> 1;
    int16_t orr = pk[1] + pm[1], oi = pm[0] - pk[0];
    int16_t c = specCos(k), s = specCos(k - 32);
    int16_t tr = specMul(c, orr) + specMul(s, oi);
    int16_t ti = specMul(c, oi) - specMul(s, orr);
    uint8_t lm = specLevel(er - tr, ei - ti);
    uint8_t lk = specLevel(er + tr, ei + ti);
    pm[0] = lm;                            // 64-k first: k = 32 pairs with itself
    pk[0] = lk;
  }
  // Compact the levels to bytes: buf[k] <- z[2k] (byte k < 4k, read ahead of write)
  buf[0] = 0;
  for (uint8_t k = 1; k < 64; k++) buf[k] = (uint8_t)z[2*k];
}
