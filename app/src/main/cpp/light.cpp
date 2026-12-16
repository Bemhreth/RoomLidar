// SPDX-License-Identifier: Apache-2.0
#include "light.h"
#include <algorithm>

V3 sunDirection(double unixSeconds, double lat, double lon) {
  const double rad = M_PI / 180, d = unixSeconds / 86400 - 10957.5;  // days since J2000
  double g = (357.529 + 0.98560028 * d) * rad, q = 280.459 + 0.98564736 * d;
  double L = (q + 1.915 * std::sin(g) + 0.020 * std::sin(2 * g)) * rad, e = (23.439 - 0.00000036 * d) * rad;
  double ra = std::atan2(std::cos(e) * std::sin(L), std::cos(L)), dec = std::asin(std::sin(e) * std::sin(L));
  double h = (280.46061837 + 360.98564736629 * d + lon) * rad - ra, p = lat * rad;
  return {float(-std::cos(dec) * std::sin(h)),
          float(std::sin(dec) * std::cos(p) - std::cos(dec) * std::sin(p) * std::cos(h)),
          float(std::sin(dec) * std::sin(p) + std::cos(dec) * std::cos(p) * std::cos(h))};
}

V3 turned(V3 d, float a) {
  float c = std::cos(a), s = std::sin(a);
  return {c * d.x + s * d.z, d.y, -s * d.x + c * d.z};
}

static V3 pixelRay(const GrayImage& g, const M4& pose, float x, float y) {
  V3 p = transform(pose, {(x - g.cx) / g.fx, (g.cy - y) / g.fy, -1});
  return normalize(p - V3{pose.m[12], pose.m[13], pose.m[14]});
}
static bool toPixel(const GrayImage& g, const M4& pose, V3 dir, int* x, int* y) {
  V3 c{dot(dir, {pose.m[0], pose.m[1], pose.m[2]}), dot(dir, {pose.m[4], pose.m[5], pose.m[6]}),
       dot(dir, {pose.m[8], pose.m[9], pose.m[10]})};
  if (c.z > -0.05f) return false;
  *x = int(g.cx - c.x / c.z * g.fx);
  *y = int(g.cy + c.y / c.z * g.fy);
  return *x >= 0 && *y >= 0 && *x < g.width && *y < g.height;
}

std::vector<Spot> findSpots(const GrayImage& g, const M4& pose) {
  std::vector<Spot> out;
  if (!g.px) return out;
  const int w = g.width / 2, h = g.height / 2;
  auto at = [&](int x, int y) { return int(g.px[2 * y * g.stride + 2 * x]); };
  std::vector<uint8_t> seen(size_t(w) * h, 0);
  std::vector<int> todo;
  const float perPixel = 2 / g.fx * 57.3f;
  for (int i = 0; i < w * h; i++) {
    if (seen[i] || at(i % w, i / w) < 235) continue;
    todo.assign(1, i);
    seen[i] = 1;
    int x0 = w, x1 = 0, y0 = h, y1 = 0, n = 0;
    double sx = 0, sy = 0;
    while (!todo.empty()) {
      int k = todo.back(), x = k % w, y = k / w;
      todo.pop_back();
      n++; sx += x; sy += y;
      x0 = std::min(x0, x); x1 = std::max(x1, x); y0 = std::min(y0, y); y1 = std::max(y1, y);
      const int nb[4][2] = {{x - 1, y}, {x + 1, y}, {x, y - 1}, {x, y + 1}};
      for (auto& q : nb) {
        if (q[0] < 0 || q[1] < 0 || q[0] >= w || q[1] >= h) continue;
        int j = q[1] * w + q[0];
        if (!seen[j] && at(q[0], q[1]) >= 235) { seen[j] = 1; todo.push_back(j); }
      }
    }
    int bw = x1 - x0 + 1, bh = y1 - y0 + 1;
    if (n < 2 || std::max(bw, bh) * perPixel > 9 || std::max(bw, bh) > 2.5f * std::min(bw, bh) + 2) continue;
    // The surroundings must be clearly darker, or it is just part of a bright area.
    int ring = 0, m = 0, r = std::max(bw, bh) / 2 + 4, cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
    for (int a = 0; a < 16; a++) {
      int x = cx + int(1.8f * r * std::cos(a * 0.3927f)), y = cy + int(1.8f * r * std::sin(a * 0.3927f));
      if (x >= 0 && y >= 0 && x < w && y < h) { ring += at(x, y); m++; }
    }
    if (m < 8 || ring / m > 190) continue;
    out.push_back({pixelRay(g, pose, float(2 * sx / n + 1), float(2 * sy / n + 1)),
                   perPixel * 2 * std::sqrt(n / 3.1416f)});
  }
  return out;
}

std::vector<Spot> lampReflections(const GrayImage& off, const M4& offPose, const GrayImage& on, const M4& onPose) {
  std::vector<Spot> out, before = findSpots(off, offPose);
  for (auto& s : findSpots(on, onPose)) {
    bool ours = true;
    for (auto& b : before) ours &= dot(b.dir, s.dir) < 0.9976f;  // was there before, within 4 degrees
    int x, y;
    if (!toPixel(off, offPose, s.dir, &x, &y)) continue;         // not in both pictures
    if (off.px[y * off.stride + x] > 215) ours = false;
    if (ours) out.push_back(s);
  }
  return out;
}

static constexpr float kFloorCell = 0.05f;

V3 SunFloor::world(int a, int b) const {
  float c = std::cos(box_.yaw), s = std::sin(box_.yaw);
  float A = box_.a0 + (a + 0.5f) * kFloorCell, B = box_.b0 + (b + 0.5f) * kFloorCell;
  return {c * A - s * B, box_.y0, s * A + c * B};
}

void SunFloor::look(const GrayImage& g, const DepthFrame& d, const M4& pose, const Box& r, int id, double now) {
  int na = int(r.length() / kFloorCell), nb = int(r.width() / kFloorCell);
  if (!g.px || na < 4 || nb < 4 || na > 600 || nb > 600) return;
  // Start again for another room, or after four minutes, when the sun has moved a degree.
  if (id != id_ || now - since_ > 240 || std::abs(na - na_) > 1 || std::abs(nb - nb_) > 1 ||
      length(r.centre() - box_.centre()) > 0.04f) {
    id_ = id; since_ = now; na_ = na; nb_ = nb; box_ = r;
    lit_.assign(size_t(na) * nb, 0);
  }
  M4 view = rigidInverse(pose);
  std::vector<std::pair<int, int>> seen;  // cell, brightness
  std::vector<int> hist(256, 0);
  for (int b = 0; b < nb_; b++)
    for (int a = 0; a < na_; a++) {
      V3 p = transform(view, world(a, b));
      float z = -p.z;
      if (z < 0.4f || z > 5) continue;
      int x = int(g.cx + p.x / z * g.fx), y = int(g.cy - p.y / z * g.fy);
      if (x < 4 || y < 4 || x >= g.width - 4 || y >= g.height - 4) continue;
      int u = int(d.cx + p.x / z * d.fx), v = int(d.cy - p.y / z * d.fy);
      if (u >= 0 && v >= 0 && u < d.width && v < d.height && d.confidence(u, v) >= ReconMap::kMinConfidence &&
          d.mm(u, v) > 0 && d.mm(u, v) * 0.001f < z * 0.93f - 0.1f) continue;  // something stands in front
      int q = g.px[y * g.stride + x];
      seen.push_back({b * na_ + a, q});
      hist[q]++;
    }
  const int n = int(seen.size());
  if (n < 200) return;
  // Best split into dark and bright (Otsu). Direct sun is many times brighter than shade.
  double all = 0, sum = 0, best = 0, dark = 0, light = 0;
  for (int i = 0; i < 256; i++) all += double(i) * hist[i];
  int cut = 0, w0 = 0;
  for (int i = 0; i < 255; i++) {
    w0 += hist[i];
    sum += double(i) * hist[i];
    if (!w0 || w0 == n) continue;
    double m0 = sum / w0, m1 = (all - sum) / (n - w0), v = double(w0) * (n - w0) * (m1 - m0) * (m1 - m0);
    if (v > best) { best = v; cut = i; dark = m0; light = m1; }
  }
  bool contrast = light >= 190 && light >= dark * 1.5;
  if (!contrast && all / n > 170) return;  // evenly bright: cannot tell
  for (auto& q : seen) {
    int8_t& l = lit_[size_t(q.first)];
    l = int8_t(std::min(6, std::max(-6, l + (contrast && q.second > cut ? 1 : -1))));
  }
}

std::vector<std::vector<V3>> SunFloor::patches(bool* partial) const {
  *partial = false;
  std::vector<std::vector<V3>> out;
  std::vector<uint8_t> done(lit_.size(), 0);
  for (size_t i = 0; i < lit_.size(); i++) {
    if (done[i] || lit_[i] <= 0) continue;
    std::vector<size_t> todo{i};
    std::vector<V3> patch;
    int edge = 0, unseen = 0;
    done[i] = 1;
    while (!todo.empty()) {
      size_t k = todo.back();
      todo.pop_back();
      int a = int(k % na_), b = int(k / na_);
      patch.push_back(world(a, b));
      const int nb[4][2] = {{a - 1, b}, {a + 1, b}, {a, b - 1}, {a, b + 1}};
      for (auto& q : nb) {
        bool out_ = q[0] < 0 || q[1] < 0 || q[0] >= na_ || q[1] >= nb_;
        size_t j = out_ ? 0 : size_t(q[1]) * na_ + q[0];
        if (!out_ && lit_[j] > 0) { if (!done[j]) { done[j] = 1; todo.push_back(j); } continue; }
        edge++;
        unseen += out_ || lit_[j] == 0;
      }
    }
    bool complete = unseen * 12 < edge;
    if (complete && patch.size() >= 60) out.push_back(std::move(patch));
    else if (!complete && patch.size() >= 20) *partial = true;
  }
  return out;
}

bool traceToWindow(const std::vector<V3>& patch, V3 sun, float maxTurn, const Wall& w, SunWindow* out) {
  if (sun.y < 0.08f || patch.size() < 40) return false;
  bool found = false;
  out->fill = 0;
  float bestScore = 0;
  for (float t = -maxTurn; t <= maxTurn + 1e-4f; t += 0.0087f) {
    V3 s = turned(sun, t);
    float toWall = -dot(s, w.n);
    if (toWall < 0.12f) continue;  // the sun is not on that side
    std::vector<float> us, vs;
    for (V3 p : patch) {
      V3 h = p + s * (dot(p - w.o, w.n) / toWall) - w.o;
      us.push_back(dot(h, w.u));
      vs.push_back(h.y);
    }
    // Each 5 cm floor cell covers this area on the wall.
    float covered = patch.size() * 0.0025f * s.y / toWall;
    std::sort(us.begin(), us.end());
    std::sort(vs.begin(), vs.end());
    size_t k = us.size() / 50;
    float u0 = us[k], u1 = us[us.size() - 1 - k], v0 = vs[k], v1 = vs[vs.size() - 1 - k];
    float fill = covered / std::max(0.01f, (u1 - u0) * (v1 - v0));
    float score = std::min(fill, 1.1f) - 0.1f * std::fabs(t) / std::max(maxTurn, 0.01f);
    if (u0 < -0.15f || u1 > w.length + 0.15f || v0 < -0.1f || v1 > w.height + 0.15f) continue;
    if (score > bestScore) {
      bestScore = score;
      *out = {u0, u1, v0, v1, fill, t};
      found = true;
    }
  }
  return found && out->fill > 0.82f && out->u1 - out->u0 > 0.25f && out->v1 - out->v0 > 0.25f;
}
