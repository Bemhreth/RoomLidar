// SPDX-License-Identifier: Apache-2.0
// Surface reconstruction with depth as bad as a real phone's: wrong scale in every picture,
// wavy errors, smeared edges, missing areas and slowly drifting tracking.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <random>
#include "fusion.h"

struct Solid { V3 lo, hi; uint8_t c[3]; };
static const float FL = -1.4f, CE = 1.3f;
static const std::vector<Solid> kRoom = {
    {{-3, FL - .2f, -3}, {3, FL, 3}, {150, 110, 70}}, {{-3, CE, -3}, {3, CE + .2f, 3}, {235, 235, 230}},
    {{-2.7f, FL, -2.2f}, {-2.5f, CE, 2.2f}, {200, 90, 80}}, {{2.5f, FL, -2.2f}, {2.7f, CE, 2.2f}, {90, 150, 200}},
    {{-2.7f, FL, -2.2f}, {2.7f, CE, -2}, {220, 215, 190}}, {{-2.7f, FL, 2}, {2.7f, CE, 2.2f}, {120, 180, 120}},
    {{-1.8f, FL, -1.9f}, {-0.6f, FL + .75f, -1.1f}, {110, 70, 40}},   // chest
    {{1.9f, FL, 0.6f}, {2.5f, FL + 1.9f, 1.8f}, {60, 60, 90}},        // cupboard
    {{-0.3f, FL, 1.1f}, {0.2f, FL + .45f, 1.6f}, {200, 170, 40}}};    // stool
static float cast(V3 o, V3 d, int* which, int without = -1) {
  float best = 50;
  const float *O = &o.x, *D = &d.x;
  for (int s = 0; s < int(kRoom.size()); s++) {
    if (s == without) continue;
    float t0 = 1e-4f, t1 = best;
    const float *A = &kRoom[size_t(s)].lo.x, *B = &kRoom[size_t(s)].hi.x;
    for (int i = 0; i < 3 && t0 < t1; i++) {
      float q = 1 / D[i], a = (A[i] - O[i]) * q, c = (B[i] - O[i]) * q;
      t0 = std::max(t0, std::min(a, c)); t1 = std::min(t1, std::max(a, c));
    }
    if (t0 < t1 && t0 > 1e-3f) { best = t0; *which = s; }
  }
  return best;
}
static float offSurface(V3 p) {  // distance to the nearest real surface
  float best = 9;
  for (auto& s : kRoom) {
    float out = 0, in = -9;
    const float *P = &p.x, *A = &s.lo.x, *B = &s.hi.x;
    for (int i = 0; i < 3; i++) {
      float d = std::max(A[i] - P[i], P[i] - B[i]);
      in = std::max(in, d);
      out += d > 0 ? d * d : 0;
    }
    best = std::min(best, in > 0 ? std::sqrt(out) : -in);
  }
  return best;
}
struct Score { double mean = 0, p90 = 0, wild = 0, cover = 0; size_t n = 0; };
// The start of tracking is arbitrary, so maps are first laid over the real room as a whole.
static std::vector<V3> laidOver(std::vector<V3> pts) {
  float x[4] = {}, step = 0.03f;
  auto place = [&](V3 p) {
    float c = std::cos(x[3]), s = std::sin(x[3]);
    return V3{c * p.x + s * p.z + x[0], p.y + x[1], -s * p.x + c * p.z + x[2]};
  };
  auto cost = [&] { double t = 0; for (size_t i = 0; i < pts.size(); i += pts.size() / 4000 + 1) t += std::min(0.15f, offSurface(place(pts[i]))); return t; };
  double best = pts.empty() ? 0 : cost();
  while (step > 0.0008f) {
    bool better = false;
    for (int k = 0; k < 8; k++) {
      float old = x[k / 2];
      x[k / 2] += (k & 1 ? -1 : 1) * step * (k / 2 == 3 ? 0.4f : 1);
      double c = cost();
      if (c < best) { best = c; better = true; } else x[k / 2] = old;
    }
    if (!better) step /= 2;
  }
  for (V3& p : pts) p = place(p);
  return pts;
}
static std::unordered_map<uint64_t, std::pair<V3, int>> looked;  // real surface spots the camera saw
static Score judge(const std::vector<V3>& raw) {
  const std::vector<V3> pts = laidOver(raw);
  Score s;
  std::vector<float> e;
  std::unordered_set<uint64_t> cells;
  for (V3 p : pts) {
    float d = offSurface(p);
    e.push_back(d);
    s.mean += d / pts.size();
    s.wild += double(d > 0.08f) / pts.size();
    if (d < 0.06f) for (int i = 0; i < 27; i++) cells.insert(gridKey(p + V3{float(i % 3 - 1), float(i / 3 % 3 - 1), float(i / 9 - 1)} * 0.05f, 0.05f));
  }
  s.n = pts.size();
  if (e.empty()) return s;
  std::sort(e.begin(), e.end());
  s.p90 = e[e.size() * 9 / 10];
  // How much of what the camera saw a few times was rebuilt?
  int hit = 0, all = 0;
  for (auto& q : looked) {
    if (q.second.second < 15) continue;
    all++;
    hit += cells.count(gridKey(q.second.first, 0.05f));
  }
  s.cover = double(hit) / all;
  return s;
}

static int fails = 0;
static void ok(const char* what, bool good, const char* fmt = "", double a = 0, double b = 0, double c = 0) {
  printf("%-46s %s  ", what, good ? "ok  " : "FAIL");
  printf(fmt, a, b, c);
  puts("");
  fails += !good;
}

int main() {
  std::mt19937 rng(21);
  std::normal_distribution<float> n(0, 1);
  const int W = 160, H = 90;
  const float F = 125;
  ReconMap dots;            // the old way
  Fusion solid, loose;      // with and without lining pictures up
  V3 shift{};
  float turn = 0;
  double tFuse = 0, tMesh = 0, worst = 0;
  int frames = 0, aligned = 0;
  M4 fix{{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}};
  std::vector<uint16_t> depth(W * H);
  std::vector<uint8_t> conf(W * H);
  auto scan = [&](int count, int without) {
    for (int k = 0; k < count; k++, frames++) {
      float a = frames * 2 * float(M_PI) / 110;
      static const float tilt[5] = {0, -0.6f, 0.5f, -0.25f, -0.9f};
      float t = tilt[frames / 110 % 5] + 0.1f * std::sin(frames * 0.2f);
      V3 eye{0.6f * std::cos(a) + 0.2f, 0.1f * std::sin(a * 2), 0.5f * std::sin(a)};
      M4 pose = cameraPose(eye, eye + V3{std::cos(a) * std::cos(t), std::sin(t), std::sin(a) * std::cos(t)}, {0, 1, 0});
      // Depth: 2.5 % wrong scale, 2 % waves, 1 % speckle, smeared edges, blotchy gaps.
      float scale = 1 + 0.025f * n(rng), wave[7][12], gap[7][12];
      for (auto& r : wave) for (float& x : r) x = 0.02f * n(rng);
      for (auto& r : gap) for (float& x : r) x = n(rng);
      auto field = [&](const float g[7][12], int u, int v) {
        float x = u / 16.f, y = v / 16.f;
        int i = int(x), j = int(y);
        x -= i; y -= j;
        return (g[j][i] * (1 - x) + g[j][i + 1] * x) * (1 - y) + (g[j + 1][i] * (1 - x) + g[j + 1][i + 1] * x) * y;
      };
      std::vector<float> z(W * H);
      FarFrame c;
      c.y.resize(W * H); c.u.resize(W / 2 * (H / 2)); c.v.resize(W / 2 * (H / 2));
      for (int v = 0; v < H; v++)
        for (int u = 0; u < W; u++) {
          float x = (u + .5f - W / 2) / F, y = (H / 2 - v - .5f) / F;
          int s = 0;
          z[size_t(v) * W + u] = cast(eye, {pose.m[0] * x + pose.m[4] * y - pose.m[8], pose.m[1] * x + pose.m[5] * y - pose.m[9], pose.m[2] * x + pose.m[6] * y - pose.m[10]}, &s, without);
          const uint8_t* q = kRoom[size_t(s)].c;
          float Y = 0.299f * q[0] + 0.587f * q[1] + 0.114f * q[2];
          c.y[size_t(v) * W + u] = uint8_t(Y);
          if (u % 2 == 0 && v % 2 == 0) { c.u[size_t(v / 2) * (W / 2) + u / 2] = uint8_t(128 + 0.564f * (q[2] - Y)); c.v[size_t(v / 2) * (W / 2) + u / 2] = uint8_t(128 + 0.713f * (q[0] - Y)); }
        }
      for (int v = 0; v < H; v++)
        for (int u = 0; u < W; u++) {
          size_t i = size_t(v) * W + u;
          float s = z[i];
          if (u > 1 && u < W - 2 && rng() % 3 == 0) s = (z[i - 2] + z[i + 2]) / 2;  // edges smear
          depth[i] = uint16_t(std::min(60.f, s * scale * (1 + field(wave, u, v) + 0.01f * n(rng))) * 1000);
          conf[i] = field(gap, u, v) > 0.55f ? 10 : 200;
          if (without < 0 && conf[i] > 100 && z[i] < 4) {
            float x = (u + .5f - W / 2) / F, y = (H / 2 - v - .5f) / F;
            V3 p = eye + V3{pose.m[0] * x + pose.m[4] * y - pose.m[8], pose.m[1] * x + pose.m[5] * y - pose.m[9], pose.m[2] * x + pose.m[6] * y - pose.m[10]} * z[i];
            auto& q = looked[gridKey(p, 0.05f)];
            q.first = p;
            q.second++;
          }
        }
      DepthFrame f;
      f.depth = (uint8_t*)depth.data(); f.depthRowStride = W * 2; f.conf = conf.data(); f.confRowStride = W;
      f.width = W; f.height = H; f.fx = f.fy = F; f.cx = W / 2; f.cy = H / 2;
      c.g = {c.y.data(), W, H, W, F, F, W / 2, H / 2};
      // Tracking drifts a little with every picture.
      shift = shift + V3{n(rng), 0.5f * n(rng), n(rng)} * 0.003f + V3{0.0001f, 0, 0.00005f};
      turn += 0.0009f * n(rng);
      M4 drift{{std::cos(turn), 0, -std::sin(turn), 0, 0, 1, 0, 0, std::sin(turn), 0, std::cos(turn), 0, shift.x, shift.y, shift.z, 1}};
      M4 seen = mul(drift, pose);

      dots.integrate(f, seen);
      CleanDepth d = cleanDepth(f, DepthFrame(), seen, {});
      loose.integrate(d, seen, 1, nullptr);
      auto t0 = std::chrono::steady_clock::now();
      M4 p = mul(fix, seen), step;
      float s = 1;
      if (solid.align(d, p, &step, &s)) { fix = mul(step, fix); p = mul(fix, seen); aligned++; }
      c.pose = p;
      solid.integrate(d, p, s, frames % 3 == 0 ? &c : nullptr);
      auto t1 = std::chrono::steady_clock::now();
      solid.remesh(3, eye);
      auto t2 = std::chrono::steady_clock::now();
      double x = std::chrono::duration<double, std::milli>(t1 - t0).count(), y = std::chrono::duration<double, std::milli>(t2 - t1).count();
      tFuse += x; tMesh += y;
      worst = std::max(worst, x + y);
    }
  };
  scan(550, -1);
  solid.remesh(100000, {});
  loose.remesh(100000, {});
  auto vertices = [](const Fusion& f) {
    std::vector<V3> v;
    for (auto& c : f.chunks()) for (auto& q : c.second.v) v.push_back({q.x, q.y, q.z});
    return v;
  };
  std::vector<V3> old;
  for (auto& p : dots.points()) if (p.hits >= 3) old.push_back({p.x, p.y, p.z});
  Score a = judge(old), b = judge(vertices(loose)), c = judge(vertices(solid));
  auto show = [](const char* t, const Score& s) {
    printf("%-26s mean error %.1f cm, 90 %% within %.1f cm, %4.1f %% far off, %3.0f %% rebuilt, %zu points\n", t, s.mean * 100, s.p90 * 100, s.wild * 100, s.cover * 100, s.n);
  };
  printf("drift at the end: %.1f cm, %.2f degrees\n", length(shift) * 100, turn * 57.3);
  show("dots (before)", a);
  show("surface", b);
  show("surface, pictures aligned", c);
  ok("surface is far more exact than dots", c.mean < a.mean * 0.5, "%.1f -> %.1f cm", a.mean * 100, c.mean * 100);
  ok("hardly anything far off", c.wild < 0.02, "%.1f %%", c.wild * 100);
  ok("room rebuilt", c.cover > 0.9, "%.0f %%", c.cover * 100);
  double colour = 0;
  size_t m = 0;
  for (auto& q : solid.chunks())
    for (auto& v : q.second.v) {
      const V3 p{v.x, v.y, v.z};
      if (std::fabs(p.x + 2.5f) < 0.08f && std::fabs(p.z) < 1.5f && std::fabs(p.y) < 1) { colour += std::abs(v.c[0] - 200) + std::abs(v.c[1] - 90) + std::abs(v.c[2] - 80); m += 3; }
    }
  ok("red wall has its real colour", m && colour / m < 15, "%.1f of 255 off", m ? colour / m : 0);
  ok("triangles face the viewer", [&] {
    size_t good = 0, all = 0;
    for (auto& q : solid.chunks())
      for (size_t i = 0; i + 2 < q.second.i.size(); i += 3) {
        auto g = [&](int k) { auto& v = q.second.v[q.second.i[i + k]]; return V3{v.x, v.y, v.z}; };
        good += dot(cross(g(1) - g(0), g(2) - g(0)), V3{} - g(0)) > 0; all++;
      }
    return good > all * 0.9;
  }());
  V3 hit;
  bool tapped = solid.pick({0, 0, 0}, {-1, 0, 0}, &hit);
  ok("tap lands on the wall", tapped && std::fabs(hit.x + 2.5f) < 0.06f, "%.3f m, really 2.500", -hit.x);
  scan(660, 8);  // the stool is taken away; the camera looks down there twice
  solid.remesh(100000, {});
  size_t left = 0;
  for (V3 p : vertices(solid)) left += p.x > -0.25f && p.x < 0.15f && p.z > 1.15f && p.z < 1.55f && p.y > FL + 0.2f && p.y < FL + 0.6f;
  ok("removed stool disappears", left < 10, "%.0f vertices left", left);
  FILE* f = fopen("surface.bin", "wb+");
  bool io = f && solid.write(f);
  if (f) { rewind(f); Fusion again; io = io && again.read(f); again.remesh(100000, {}); io = io && again.triangles() == solid.triangles(); printf("saved size %.1f MB\n", ftell(f) / 1e6); fclose(f); }
  ok("saved and loaded unchanged", io);
  M4 move{{std::cos(0.7f), 0, -std::sin(0.7f), 0, 0, 1, 0, 0, std::sin(0.7f), 0, std::cos(0.7f), 0, 1.3f, 0.2f, -0.6f, 1}};
  Fusion joined;
  joined.absorb(solid, move);
  joined.remesh(100000, {});
  std::vector<V3> back;
  for (V3 p : vertices(joined)) back.push_back(transform(rigidInverse(move), p));
  Score j = judge(back);
  ok("joined into another map", j.mean < c.mean + 0.006 && j.cover > 0.88, "%.1f cm, %.0f %% rebuilt", j.mean * 100, j.cover * 100);
  f = fopen("room_mesh.ply", "wb");
  {  // a wall with a blank middle: smoothed depth fills it, but says 20 cm too far
    std::vector<uint16_t> raw(W * H), soft(W * H);
    std::vector<uint8_t> sure(W * H, 200);
    for (int v = 0; v < H; v++) for (int u = 0; u < W; u++) { bool blank = std::abs(u - 80) < 25 && std::abs(v - 45) < 20; raw[size_t(v) * W + u] = blank ? 0 : 2000; soft[size_t(v) * W + u] = blank ? 2000 : 2200; }
    DepthFrame r, q;
    r.depth = (uint8_t*)raw.data(); r.depthRowStride = W * 2; r.conf = sure.data(); r.confRowStride = W;
    r.width = W; r.height = H; r.fx = r.fy = F; r.cx = W / 2; r.cy = H / 2;
    q = r; q.depth = (uint8_t*)soft.data(); q.conf = nullptr;
    FarFrame c;
    c.y.assign(W * H, 180); c.u.assign(W * H / 4, 128); c.v.assign(W * H / 4, 128);
    c.g = {c.y.data(), W, H, W, F, F, W / 2, H / 2};
    M4 at = cameraPose({0, 0, 0}, {0, 0, -1}, {0, 1, 0});
    c.pose = at;
    Fusion wall;
    for (int i = 0; i < 40; i++) wall.integrate(cleanDepth(r, q, at, {}), at, 1, &c);
    wall.remesh(1000, {});
    int middle = 0, marked = 0, sides = 0, wrong = 0;
    for (auto& k : wall.chunks()) for (auto& v : k.second.v) {
      bool in = std::fabs(v.x) < 0.3f && std::fabs(v.y) < 0.25f;
      middle += in; marked += in && v.c[3] < 200;
      sides += !in && v.c[3] == 255; wrong += std::fabs(v.z + 2) > 0.03f;
    }
    ok("blank area filled and marked as a guess", middle > 100 && marked == middle && sides > 500 && wrong == 0, "%.0f filled, %.0f marked, %.0f misplaced", middle, marked, wrong);
  }
  ok("exported", f && solid.writePly(f, 1), "%.0f triangles", solid.triangles());
  if (f) fclose(f);
  printf("%d of %d pictures aligned; fuse %.1f ms, mesh %.1f ms, worst %.0f ms; %zu blocks\n", aligned, frames, tFuse / frames, tMesh / frames, worst, solid.blocks());
  puts(fails ? "SURFACE FAILED" : "SURFACE PASSED");
  return fails != 0;
}
