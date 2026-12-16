// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include "detector.h"

// Upright picture directions, snapped to the nearest quarter turn.
static void snap(float* ux, float* uy) {
  if (std::fabs(*ux) > std::fabs(*uy)) { *ux = *ux > 0 ? 1 : -1; *uy = 0; }
  else { *uy = *uy > 0 ? 1 : -1; *ux = 0; }
}

void prepareInput(const ColourImage& c, float ux, float uy, std::vector<uint8_t>* rgb, float from, float to) {
  snap(&ux, &uy);
  const int n = kModelSize;
  rgb->resize(size_t(n) * n * 3);
  float across = ux == 0 ? c.width : c.height, down = ux == 0 ? c.height : c.width;
  for (int j = 0; j < n; j++)
    for (int i = 0; i < n; i++) {
      float a = ((i + 0.5f) / n - 0.5f) * across, b = (from + (to - from) * (j + 0.5f) / n - 0.5f) * down;
      int x = int(c.width * 0.5f - uy * a - ux * b), y = int(c.height * 0.5f + ux * a - uy * b);
      x = std::min(c.width - 2, std::max(0, x));
      y = std::min(c.height - 2, std::max(0, y));
      const uint8_t* p = c.y + y * c.yStride + x;
      int Y = (p[0] + p[1] + p[c.yStride] + p[c.yStride + 1]) / 4;
      size_t k = size_t(y / 2) * c.uvStride + size_t(x / 2) * c.uvStep;
      float U = c.u[k] - 128.f, V = c.v[k] - 128.f;
      auto put = [](float v) { return uint8_t(std::min(255.f, std::max(0.f, v + 0.5f))); };
      uint8_t* o = &(*rgb)[(size_t(j) * n + i) * 3];
      o[0] = put(Y + 1.402f * V);
      o[1] = put(Y - 0.344f * U - 0.714f * V);
      o[2] = put(Y + 1.772f * U);
    }
}

void boxToCamera(const float q[4], int w, int h, float ux, float uy, Detection* d, float from, float to) {
  snap(&ux, &uy);
  float across = ux == 0 ? w : h, down = ux == 0 ? h : w;
  auto at = [&](float i, float j, float* x, float* y) {
    float a = (i - 0.5f) * across, b = (from + (to - from) * j - 0.5f) * down;
    *x = w * 0.5f - uy * a - ux * b;
    *y = h * 0.5f + ux * a - uy * b;
  };
  float x0, y0, x1, y1;
  at(q[1], q[0], &x0, &y0);
  at(q[3], q[2], &x1, &y1);
  d->x0 = std::min(x0, x1); d->x1 = std::max(x0, x1);
  d->y0 = std::min(y0, y1); d->y1 = std::max(y0, y1);
}
