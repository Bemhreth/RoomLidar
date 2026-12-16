// SPDX-License-Identifier: Apache-2.0
// Walking mode on simulated streets: path correction, long-range measuring and exports.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <random>
#include "far.h"
#include "survey.h"

static int fails = 0;
static void ok(const char* what, bool good, const char* fmt = "", double a = 0, double b = 0, double c = 0) {
  printf("%-48s %s  ", what, good ? "ok  " : "FAIL");
  printf(fmt, a, b, c);
  puts("");
  fails += !good;
}
static double ms(std::chrono::steady_clock::time_point t) {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count();
}

// --- a 600 m walk, one and a half times around a block, with realistic drift and GPS ---
static void walkTest(bool loops, bool rtk, int known, double* mean, double* worst, double* said, double* tookMs, float* check) {
  std::mt19937 rng(5);
  std::normal_distribution<double> n(0, 1);
  Track t;
  const double side = 100;
  auto truth = [&](double s) {
    s = std::fmod(s, 4 * side);
    if (s < side) return D3{s, 0.02 * s, 0};
    if (s < 2 * side) return D3{side, 2, s - side};
    if (s < 3 * side) return D3{3 * side - s, 0.02 * (3 * side - s), side};
    return D3{0, 0, 4 * side - s};
  };
  double drift = 0.7, gx = 2.5, gz = -2, gy = 4;  // session is turned 40 degrees; GPS starts 3 m off
  V3 at{0, 0, 0};
  D3 last = truth(0);
  std::vector<D3> real;
  int i = 0;
  for (double s = 0; s <= 600; s += 1.5, i++) {
    D3 p = truth(s);
    // Tracking: heading slowly turns, steps are 1 % too long.
    drift += 0.00035 * 1.5 + 0.0006 * n(rng);
    double dx = (p.x - last.x) * 1.01, dy = p.y - last.y, dz = (p.z - last.z) * 1.01;
    at = at + V3{float(std::cos(drift) * dx - std::sin(drift) * dz), float(dy + 0.003 * n(rng)), float(std::sin(drift) * dx + std::cos(drift) * dz)};
    last = p;
    Track::Node k{};
    k.at = at; k.time = s / 1.2; k.walked = float(s);
    t.nodes.push_back(k);
    real.push_back(p);
    double a = std::exp(-1.25 / 40);  // GPS error wanders with a 40 s memory
    double size = rtk ? 0.015 : 3;
    gx = a * gx + size * std::sqrt(1 - a * a) * n(rng); gz = a * gz + size * std::sqrt(1 - a * a) * n(rng);
    gy = a * gy + 1.5 * size * std::sqrt(1 - a * a) * n(rng);
    if (i == 0 && rtk) gx = gz = gy = 0;
    if (!rtk && i == 150) t.fixes.push_back({i, at, {p.x + 60, p.y, p.z - 45}, 4, 8, false});  // one wild reading
    t.fixes.push_back({i, at, {p.x + gx, p.y + gy, p.z + gz}, rtk ? 0.02f : 3.5f, rtk ? 0.03f : 6.f, false});
  }
  if (loops)
    for (int b = 270; b < 400; b += 20) {  // second time along the first street
      int a = int(std::lround((b * 1.5 - 400) / 1.5));
      double yawA = std::atan2(1, 1), yawB = yawA;
      (void)yawA; (void)yawB;
      // The same wall corner, 4 m to the side, seen from both passes.
      auto seen = [&](int k) {
        D3 w{real[size_t(k)].x, real[size_t(k)].y, real[size_t(k)].z};
        // recover the session rotation used at k from neighbouring nodes
        V3 d = t.nodes[size_t(k + 1)].at - t.nodes[size_t(k)].at;
        double yaw = std::atan2(double(d.z), double(d.x)) - std::atan2(real[size_t(k + 1)].z - w.z, real[size_t(k + 1)].x - w.x);
        return yaw;
      };
      double ya = seen(a), yb = seen(b), ox = 1, oz = -4;
      D3 corner{real[size_t(a)].x + ox, real[size_t(a)].y + 1, real[size_t(a)].z + oz};
      auto local = [&](int k, double y) {
        double dx = corner.x - real[size_t(k)].x, dz = corner.z - real[size_t(k)].z;
        return t.nodes[size_t(k)].at + V3{float(std::cos(y) * dx - std::sin(y) * dz), float(corner.y - real[size_t(k)].y), float(std::sin(y) * dx + std::cos(y) * dz)};
      };
      t.loops.push_back({a, b, local(b, yb), local(a, ya), float(yb - ya)});
    }
  for (int k = 0; k < known; k++) {
    int j = 30 + k * 110;
    t.fixes.push_back({j, t.nodes[size_t(j)].at, real[size_t(j)], 0.02f, 0.03f, true});
  }
  t.norths.push_back({0, 1.1f});
  auto t0 = std::chrono::steady_clock::now();
  t.solve();
  *tookMs = ms(t0);
  *mean = *worst = *said = 0;
  for (size_t k = 0; k < real.size(); k++) {
    double e = std::hypot(t.nodes[k].p.x - real[k].x, t.nodes[k].p.z - real[k].z);
    *mean += e / real.size();
    *worst = std::max(*worst, e);
    *said += t.error(int(k)) / real.size();
  }
  *check = known ? t.checkError(t.fixes.size() - 1) : 0;
}

// --- a street with house fronts 8 to 30 m away ---
static uint32_t hash3(int x, int y, int z) {
  uint32_t h = 9 + uint32_t(x) * 374761393u + uint32_t(y) * 668265263u + uint32_t(z) * 2147483647u;
  h = (h ^ (h >> 13)) * 1274126177u;
  return h ^ (h >> 16);
}
static double street(V3 o, V3 d, double moved, float* value) {
  struct Box { double x0, x1, y0, y1, z0, z1; };
  const Box b[] = {{-40, -1, -2, 7, -14, -9}, {-12, 2, -2, 5, -30, -21}, {2, 8, -2, 9, -20, -15}, {8, 45, -2, 6, -38, -32},
                   {-4 + moved, -1.5 + moved, -1.5, 0, -7.5, -6.5}};  // a passing car
  double best = 1e9;
  int hit = -1;
  for (int k = 0; k < 5; k++) {
    double t0 = 0, t1 = 1e9;
    const double lo[3] = {b[k].x0, b[k].y0, b[k].z0}, hi[3] = {b[k].x1, b[k].y1, b[k].z1};
    const double O[3] = {o.x, o.y, o.z}, D[3] = {d.x, d.y, d.z};
    for (int i = 0; i < 3; i++) {
      double a = (lo[i] - O[i]) / D[i], c = (hi[i] - O[i]) / D[i];
      t0 = std::max(t0, std::min(a, c)); t1 = std::min(t1, std::max(a, c));
    }
    if (t0 < t1 && t0 > 0 && t0 < best) { best = t0; hit = k; }
  }
  double ground = d.y < 0 ? (-1.5 - o.y) / d.y : 1e9;
  if (ground < best) { best = ground; hit = 9; }
  if (best > 200) { *value = 230; return 1e9; }
  V3 p = o + d * float(best);
  float s = hit == 4 ? float(moved) : 0;
  auto q = [](float v, float k) { return int(std::floor(v / k + 0.013f)); };
  *value = 40 + 0.5f * (hash3(q(p.x - s, .31f), q(p.y, .27f), q(p.z, .31f) + hit * 50) % 180) +
           0.5f * (hash3(q(p.x - s, 1.3f), q(p.y, 1.1f), q(p.z, 1.3f) + hit * 99) % 180);
  return best;
}
static FarFrame photo(V3 eye, V3 dir, double moved, std::mt19937& rng) {
  FarFrame f;
  const int W = 960, H = 540;
  std::normal_distribution<float> n(0, 3);
  f.pose = cameraPose(eye, eye + dir, {0, 1, 0});
  f.y.resize(W * H);
  for (int v = 0; v < H; v++)
    for (int u = 0; u < W; u++) {
      float s = 0;
      for (int k = 0; k < 4; k++) {  // smooth edges, as a lens does
        float x = (u + 0.25f + 0.5f * (k & 1) - W / 2) / 720, y = (H / 2 - v - 0.25f - 0.5f * (k >> 1)) / 720, val;
        const M4& p = f.pose;
        street(eye, {p.m[0] * x + p.m[4] * y - p.m[8], p.m[1] * x + p.m[5] * y - p.m[9], p.m[2] * x + p.m[6] * y - p.m[10]}, moved, &val);
        s += val / 4;
      }
      f.y[size_t(v) * W + u] = uint8_t(std::min(255.f, std::max(0.f, s + n(rng))));
    }
  f.g = {nullptr, W, H, W, 720, 720, W / 2, H / 2};
  f.g.px = f.y.data();
  return f;
}

int main(int argc, char** argv) {
  double mean, worst, said, took;
  float check;
  walkTest(false, false, 0, &mean, &worst, &said, &took, &check);
  ok("phone GPS only", mean < 3, "mean %.2f m, worst %.2f m, app expects %.2f m", mean, worst, said);
  ok("expected error is honest", said > mean * 0.6 && said < mean * 3);
  walkTest(true, false, 0, &mean, &worst, &said, &took, &check);
  ok("with loops", mean < 3, "mean %.2f m, worst %.2f m, %.0f ms", mean, worst, took);
  walkTest(true, false, 3, &mean, &worst, &said, &took, &check);
  ok("with 3 known points", mean < 0.5, "mean %.2f m, worst %.2f m, app expects %.2f m", mean, worst, said);
  ok("left-out known point agrees", check < 1.5, "%.2f m off", check);
  walkTest(false, true, 0, &mean, &worst, &said, &took, &check);
  ok("with RTK receiver", mean < 0.05, "mean %.3f m, worst %.3f m, app expects %.3f m", mean, worst, said);

  std::mt19937 rng(2);
  // Walking along the street, looking across it. Tracking error between pictures: 1 cm.
  std::vector<FarFrame> f;
  for (int i = 0; i < 3; i++) {
    f.push_back(photo({i * 1.5f, 0.02f * i, 0.05f * i}, normalize({0.04f * i, 0.06f, -1}), i * 2.5, rng));
    f.back().g.px = f.back().y.data();
    f.back().pose.m[12] += i == 1 ? 0.01f : 0;
  }
  auto t0 = std::chrono::steady_clock::now();
  auto pts = measureFar(f[2], f[0], f[1], 3, 60);
  took = ms(t0);
  double err[4] = {}, count[4] = {}, wrong = 0;
  V3 eye{3, 0.04f, 0.1f};
  for (auto& p : pts) {
    float v;
    V3 d = p.p - eye;
    double real = street(eye, d, 5, &v), z = length(d), e = std::fabs(real - 1) * z;
    if (e > 0.1 * z) { wrong++; continue; }
    int k = z < 12 ? 0 : z < 18 ? 1 : z < 27 ? 2 : 3;
    err[k] += e; count[k]++;
  }
  ok("long-range points found", pts.size() > 400, "%.0f points in %.0f ms", pts.size(), took);
  ok("wrong points under 2 %", wrong < pts.size() * 0.02, "%.0f of %.0f", wrong, pts.size());
  const char* names[4] = {"error up to 12 m", "error 12 to 18 m", "error 18 to 27 m", "error beyond 27 m"};
  const double limit[4] = {0.06, 0.15, 0.3, 0.8};
  for (int k = 0; k < 4; k++) ok(names[k], count[k] > 10 && err[k] / count[k] < limit[k], "%.2f m, %.0f points", err[k] / std::max(1., count[k]), count[k]);
  // A complete small walk around a 60 x 40 m block, written to files.
  Survey s;
  const char* dir = argc > 1 ? argv[1] : "/tmp/walk_test";
  std::string cmd = std::string("mkdir -p ") + dir + "/photos";
  if (system(cmd.c_str())) return 2;
  s.begin(dir, 1797338340, 1000);
  LocalFrame earth;
  earth.set({9.0107, 38.7612, 2330});
  const double turn = -0.8;  // the session's axes are turned against north
  auto session = [&](D3 p) { return V3{float(std::cos(turn) * p.x - std::sin(turn) * p.z), float(p.y), float(std::sin(turn) * p.x + std::cos(turn) * p.z)}; };
  std::normal_distribution<double> n(0, 1);
  double gx = 2, gz = 1, now = 1000;
  D3 bump{}, left{}, right{};
  uint8_t grey[3] = {120, 110, 90};
  for (double w = 0; w < 200; w += 0.4, now += 0.33) {
    D3 p = w < 60 ? D3{w, 1.4, 0} : w < 100 ? D3{60, 1.4, w - 60} : w < 160 ? D3{160 - w, 1.4, 40} : D3{0, 1.4, 200 - w};
    M4 m = cameraPose(session(p), session({p.x + 1, p.y, p.z + 0.2}), {0, 1, 0});
    s.pose(m, now);
    s.north(session({1, 0, 0}) * 0.9f + V3{0.15f, 0, 0.1f});
    gx = 0.98 * gx + 0.5 * n(rng); gz = 0.98 * gz + 0.5 * n(rng);
    s.gps(earth.toEarth({p.x + gx, p.y + 2, p.z + gz}), 3, 5, false, now - 0.2);
    for (int k = 0; k < 30; k++) s.add(session({p.x + n(rng) * 2, 0, p.z + n(rng) * 2}), s.node(), grey, 0.03f, true);
    V3 hit;
    float e;
    if (std::fabs(w - 20) < 0.1) {
      bump = {23, 0, 0.5};
      bool found = s.hitGround(session(p), normalize(session(bump) - session(p)), &hit, &e);
      ok("ground under a tap", found && length(hit - session(bump)) < 0.1f, "expects +-%.2f m", e);
      s.tag(tBump, hit, e, now);
      s.photo({"p1.jpg", s.node(), session(p), 0, 0, now, 6, true, {}, {}});
    }
    if (std::fabs(w - 40) < 0.1) {
      left = {41, 0, -3}; right = {41, 0, 4};
      ok("width asks for a second tap", s.tag(tWidth, session(left), 0.05f, now) < 0 && s.awaitingSecond());
      s.tag(tWidth, session(right), 0.05f, now);
      s.surface(2);
    }
    if (std::fabs(w - 120) < 0.1) { int i = s.tag(tShop, session({40, 0, 43}), 0.1f, now); s.tags[size_t(i)].name = "Abebe \"Suk\" \xe1\x88\xb1\xe1\x89\x85"; }
    for (int k = 0; k < 2; k++)
      if (std::fabs(w - (k ? 150 : 10)) < 0.1) {
        D3 c = k ? D3{8, 0, 41} : D3{11, 0, 1};
        int i = s.tag(tKnown, session(c), 0.02f, now);
        s.knownPoint(i, earth.toEarth(c), true, true);
      }
    if (std::fabs(w - 90) < 0.1) { int i = s.tag(tKnown, session({61, 0, 31}), 0.02f, now); s.knownPoint(i, earth.toEarth({61, 0, 31}), true, false); }
  }
  Yuv picture;
  picture.width = 64; picture.height = 48;
  picture.y.assign(64 * 48, 100); picture.u.assign(32 * 24, 128); picture.v.assign(32 * 24, 128);
  auto jpg = encodeJpeg(picture, PhotoInfo());
  FILE* out = fopen((std::string(dir) + "/photos/p1.jpg").c_str(), "wb");
  fwrite(jpg.data(), 1, jpg.size(), out);
  fclose(out);
  s.track.solve();
  D3 b = s.track.toEarth(s.tags[1].node, s.tags[1].at);
  LatLon g = s.frame.toEarth(b);
  D3 q = earth.toLocal(g);
  ok("speed bump on the map", std::hypot(q.x - bump.x, q.z - bump.z) < 0.6, "%.2f m off", std::hypot(q.x - bump.x, q.z - bump.z));
  ok("road width 7.00 m", std::fabs(length(s.tags[2].at - s.tags[2].at2) - 7) < 0.02);
  ok("files written", s.write(true));
  puts(s.summary().c_str());
  puts(fails ? "WALK FAILED" : "WALK PASSED");
  return fails != 0;
}
