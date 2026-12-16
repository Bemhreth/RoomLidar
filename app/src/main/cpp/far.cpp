// SPDX-License-Identifier: Apache-2.0
#include "far.h"
#include <algorithm>

float sideways(const M4& a, const M4& b) {
  V3 d{b.m[12] - a.m[12], b.m[13] - a.m[13], b.m[14] - a.m[14]}, z{a.m[8], a.m[9], a.m[10]};
  return length(d - z * dot(d, z));
}
void pixelColour(const FarFrame& f, int x, int y, uint8_t rgb[3]) {
  float Y = f.y[size_t(y) * f.g.stride + x], U = 0, V = 0;
  size_t k = size_t(y / 2) * (f.g.width / 2) + x / 2;
  if (k < f.u.size()) { U = f.u[k] - 128.f; V = f.v[k] - 128.f; }
  auto c = [](float v) { return uint8_t(std::min(255.f, std::max(0.f, v))); };
  rgb[0] = c(Y + 1.402f * V); rgb[1] = c(Y - 0.344f * U - 0.714f * V); rgb[2] = c(Y + 1.772f * U);
}

namespace {
constexpr int R = 3, N = (2 * R + 1) * (2 * R + 1);
struct View { const GrayImage* g; M4 fromA; };  // a's camera space -> this camera space

// Where a's pixel at depth z appears in the other picture.
bool project(const GrayImage& a, const View& o, float x, float y, float z, float* u, float* v) {
  V3 p = transform(o.fromA, {(x - a.cx) / a.fx * z, (a.cy - y) / a.fy * z, -z});
  if (p.z > -0.5f) return false;
  *u = o.g->cx - p.x / p.z * o.g->fx;
  *v = o.g->cy + p.y / p.z * o.g->fy;
  return *u > R + 2 && *v > R + 2 && *u < o.g->width - R - 3 && *v < o.g->height - R - 3;
}
// Similarity (-1..1) of the patch around a's pixel with the place it would have at depth z.
float similar(const GrayImage& a, const float* ref, const View& o, int x, int y, float z) {
  float u, v, ux, vx, uy, vy;
  if (!project(a, o, float(x), float(y), z, &u, &v) || !project(a, o, float(x + R), float(y), z, &ux, &vx) ||
      !project(a, o, float(x), float(y + R), z, &uy, &vy)) return -1;
  ux = (ux - u) / R; vx = (vx - v) / R; uy = (uy - u) / R; vy = (vy - v) / R;
  float s[N], sum = 0, sq = 0, cross = 0;
  int n = 0;
  for (int j = -R; j <= R; j++)
    for (int i = -R; i <= R; i++) {
      float X = u + ux * i + uy * j, Y = v + vx * i + vy * j;
      int xi = int(X), yi = int(Y);
      if (xi < 0 || yi < 0 || xi >= o.g->width - 1 || yi >= o.g->height - 1) return -1;
      const uint8_t* p = o.g->px + yi * o.g->stride + xi;
      float fx = X - xi, fy = Y - yi;
      s[n] = (p[0] * (1 - fx) + p[1] * fx) * (1 - fy) + (p[o.g->stride] * (1 - fx) + p[o.g->stride + 1] * fx) * fy;
      sum += s[n++];
    }
  sum /= N;
  for (int i = 0; i < N; i++) { float d = s[i] - sum; sq += d * d; cross += d * ref[i]; }
  return sq < N * 9.f ? -1 : cross / std::sqrt(sq);
}
}  // namespace

std::vector<FarPoint> measureFar(const FarFrame& A, const FarFrame& B, const FarFrame& C, float nearest, float farthest) {
  std::vector<FarPoint> out;
  const GrayImage& a = A.g;
  M4 back = A.pose;
  View b{&B.g, mul(rigidInverse(B.pose), back)}, c{&C.g, mul(rigidInverse(C.pose), back)};
  const float base = sideways(A.pose, B.pose);
  if (base < 0.3f) return out;
  // Strongest detail in each 12-pixel tile.
  const int tile = 12;
  for (int ty = 8; ty + tile < a.height - 8; ty += tile)
    for (int tx = 8; tx + tile < a.width - 8; tx += tile) {
      int bx = 0, by = 0, best = 0;
      for (int y = ty; y < ty + tile; y++)
        for (int x = tx; x < tx + tile; x++) {
          const uint8_t* p = a.px + y * a.stride + x;
          int g = std::abs(p[1] - p[-1]) + std::abs(p[a.stride] - p[-a.stride]);
          if (g > best) { best = g; bx = x; by = y; }
        }
      if (best < 24) continue;
      float ref[N], sum = 0, sq = 0;
      int n = 0;
      for (int j = -R; j <= R; j++) for (int i = -R; i <= R; i++) sum += ref[n++] = a.px[(by + j) * a.stride + bx + i];
      for (float& r : ref) { r -= sum / N; sq += r * r; }
      if (sq < N * 30) continue;
      sq = 1 / std::sqrt(sq);
      for (float& r : ref) r *= sq;

      // Walk along the line in picture b where this point must be, one pixel at a time.
      float u0, v0, u1, v1;
      float lo = 1 / farthest, hi = 1 / nearest;
      if (!project(a, b, float(bx), float(by), farthest, &u0, &v0)) continue;
      while (hi > lo * 1.5f && !project(a, b, float(bx), float(by), 1 / hi, &u1, &v1)) hi *= 0.8f;
      if (!project(a, b, float(bx), float(by), 1 / hi, &u1, &v1)) continue;
      int steps = int(std::hypot(u1 - u0, v1 - v0));
      if (steps < 4) continue;
      steps = std::min(steps, 400);
      std::vector<float> score(size_t(steps) + 1);
      int at = 0;
      for (int i = 0; i <= steps; i++) {
        score[size_t(i)] = similar(a, ref, b, bx, by, 1 / (lo + (hi - lo) * i / steps));
        if (score[size_t(i)] > score[size_t(at)]) at = i;
      }
      if (at < 1 || at >= steps || score[size_t(at)] < 0.85f) continue;
      float second = -1;  // repeated patterns, such as fences, fit in several places
      for (int i = 0; i <= steps; i++) if (std::abs(i - at) > 3) second = std::max(second, score[size_t(i)]);
      if (second > score[size_t(at)] - 0.08f) continue;
      float l = score[size_t(at) - 1], m = score[size_t(at)], r = score[size_t(at) + 1], den = l - 2 * m + r;
      float shift = den < -1e-6f ? 0.5f * (l - r) / den : 0;
      float inv = lo + (hi - lo) * (at + std::min(0.5f, std::max(-0.5f, shift))) / steps, z = 1 / inv;
      // The third picture must agree. This also removes people and cars that moved.
      float step = (hi - lo) / steps, top = -1;
      int off = 9;
      for (int i = -4; i <= 4; i++) {
        float s = similar(a, ref, c, bx, by, 1 / std::max(1e-4f, inv + step * i));
        if (s > top) { top = s; off = i; }
      }
      if (top < 0.8f || std::abs(off) > 3) continue;
      float error = z * z * 0.4f / (a.fx * base);
      if (error > 0.03f * z + 0.02f) continue;
      FarPoint p;
      p.p = transform(A.pose, {(bx + 0.5f - a.cx) / a.fx * z, (a.cy - by - 0.5f) / a.fy * z, -z});
      p.error = error;
      uint8_t rgb[3];
      pixelColour(A, bx, by, rgb);
      p.r = rgb[0]; p.gr = rgb[1]; p.b = rgb[2];
      out.push_back(p);
    }
  return out;
}
