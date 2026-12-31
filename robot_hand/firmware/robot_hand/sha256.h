// Small SHA-256 and HMAC, shared by the hand and the test simulator.
#pragma once
#include <stdint.h>
#include <string.h>

struct Sha256 {
  uint32_t h[8]; uint8_t buf[64]; uint64_t total; size_t n;
  static uint32_t rr(uint32_t x, int k) { return (x >> k) | (x << (32 - k)); }
  Sha256() {
    static const uint32_t iv[8] = {0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19};
    memcpy(h, iv, sizeof h); total = 0; n = 0;
  }
  void block(const uint8_t *p) {
    static const uint32_t k[64] = {
      0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
      0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
      0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
      0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2};
    uint32_t w[64], s[8];
    for (int i = 0; i < 16; i++) w[i] = (uint32_t)p[4*i] << 24 | (uint32_t)p[4*i+1] << 16 | (uint32_t)p[4*i+2] << 8 | p[4*i+3];
    for (int i = 16; i < 64; i++)
      w[i] = w[i-16] + w[i-7] + (rr(w[i-15],7) ^ rr(w[i-15],18) ^ (w[i-15] >> 3)) + (rr(w[i-2],17) ^ rr(w[i-2],19) ^ (w[i-2] >> 10));
    memcpy(s, h, sizeof s);
    for (int i = 0; i < 64; i++) {
      uint32_t t1 = s[7] + (rr(s[4],6) ^ rr(s[4],11) ^ rr(s[4],25)) + ((s[4] & s[5]) ^ (~s[4] & s[6])) + k[i] + w[i];
      uint32_t t2 = (rr(s[0],2) ^ rr(s[0],13) ^ rr(s[0],22)) + ((s[0] & s[1]) ^ (s[0] & s[2]) ^ (s[1] & s[2]));
      memmove(s + 1, s, 7 * sizeof s[0]); s[4] += t1; s[0] = t1 + t2;
    }
    for (int i = 0; i < 8; i++) h[i] += s[i];
  }
  void add(const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data; total += len;
    while (len--) { buf[n++] = *p++; if (n == 64) { block(buf); n = 0; } }
  }
  void done(uint8_t out[32]) {
    uint64_t bits = total * 8; uint8_t c = 0x80; add(&c, 1); c = 0;
    while (n != 56) add(&c, 1);
    uint8_t l[8]; for (int i = 0; i < 8; i++) l[i] = bits >> (56 - 8 * i);
    add(l, 8);
    for (int i = 0; i < 32; i++) out[i] = h[i/4] >> (24 - 8 * (i % 4));
  }
};

// First 16 hex digits of HMAC-SHA256(key, msg). Keys are cut to 64 bytes.
inline void signature(const char *key, const char *msg, size_t len, char out[17]) {
  uint8_t pad[64], inner[32], full[32]; size_t k = strlen(key); if (k > 64) k = 64;
  memset(pad, 0x36, 64); for (size_t i = 0; i < k; i++) pad[i] ^= key[i];
  Sha256 a; a.add(pad, 64); a.add(msg, len); a.done(inner);
  memset(pad, 0x5c, 64); for (size_t i = 0; i < k; i++) pad[i] ^= key[i];
  Sha256 b; b.add(pad, 64); b.add(inner, 32); b.done(full);
  static const char *hex = "0123456789abcdef";
  for (int i = 0; i < 8; i++) { out[2*i] = hex[full[i] >> 4]; out[2*i+1] = hex[full[i] & 15]; }
  out[16] = 0;
}
