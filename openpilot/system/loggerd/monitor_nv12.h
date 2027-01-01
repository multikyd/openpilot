#pragma once

#include <cstdint>

// Raylib exposes bottom-up RGBA. Convert directly into a padded Qualcomm NV12 buffer.
// BT.601 limited range; average chroma over each 2x2 block to keep coloured text legible.
inline void monitor_nv12(const uint8_t *src, int w, int h, uint8_t *y, uint8_t *uv, int stride) {
  for (int row = 0; row < h; row += 2) {
    const uint8_t *a = src + (h - 1 - row) * w * 4;
    const uint8_t *b = a - w * 4;
    for (int col = 0; col < w; ++col) {
      const auto luma = [](const uint8_t *p) {
        return (66*p[0] + 129*p[1] + 25*p[2] + 4224) >> 8;
      };
      y[col] = luma(a + 4*col);
      y[stride + col] = luma(b + 4*col);
    }
    for (int col = 0; col < w; col += 2) {
      const auto sum = [&](int offset) {
        int k = 4*col + offset;
        return a[k] + a[k+4] + b[k] + b[k+4];
      };
      int r = sum(0), g = sum(1), blue = sum(2);
      uv[col] = (131584 - 38*r - 74*g + 112*blue) >> 10;
      uv[col+1] = (131584 + 112*r - 94*g - 18*blue) >> 10;
    }
    y += 2*stride;
    uv += stride;
  }
}
