// SPDX-License-Identifier: Apache-2.0
// A simulated two-room house: checks place recognition, rooms, objects, scan memory,
// vanished furniture, joining of places, and that a different house is not "recognised".
#include <sys/stat.h>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <random>
#include "autopilot.h"
#include "mapper.h"

struct Solid { V3 lo, hi; };
struct House { std::vector<Solid> s; uint32_t seed; };
static const float FL = -1.4f, CE = 1.3f;

static House house(uint32_t seed, bool table, bool mirrored = false) {
  House h;
  h.seed = seed;
  float t = 0.15f;
  h.s = {{{-3, FL - t, -3}, {7, FL, 3}}, {{-3, CE, -3}, {7, CE + t, 3}},              // floor, ceiling
         {{-2.5f - t, FL, -2.2f}, {-2.5f, CE, 2.2f}}, {{6.15f, FL, -2.2f}, {6.15f + t, CE, 2.2f}},
         {{-2.7f, FL, -2 - t}, {6.4f, CE, -2}}, {{-2.7f, FL, 2}, {6.4f, CE, 2 + t}},
         {{2.5f, FL, -2}, {2.65f, CE, 0.6f}}, {{2.5f, FL, 1.5f}, {2.65f, CE, 2}},        // wall with door
         {{2.5f, FL + 2.05f, 0.6f}, {2.65f, CE, 1.5f}}};
  if (table) h.s.push_back({{-1.8f, FL, -1.2f}, {-0.6f, FL + 0.75f, -0.4f}});
  if (mirrored) h.s.push_back({{0.5f, FL, -1.9f}, {1.2f, FL + 1.2f, -1.2f}});
  return h;
}
static float hitDistance(const House& h, V3 o, V3 d) {
  float best = 50;
  const float *O = &o.x, *D = &d.x;
  for (auto& b : h.s) {
    float t0 = 1e-4f, t1 = best;
    const float *A = &b.lo.x, *B = &b.hi.x;
    for (int i = 0; i < 3 && t0 < t1; i++) {
      float q = 1 / D[i], a = (A[i] - O[i]) * q, c = (B[i] - O[i]) * q;
      t0 = std::max(t0, std::min(a, c));
      t1 = std::min(t1, std::max(a, c));
    }
    if (t0 < t1 && t0 > 1e-3f) best = t0;
  }
  return best;
}
static uint32_t hash3(int x, int y, int z, uint32_t s) {
  uint32_t h = s + uint32_t(x) * 374761393u + uint32_t(y) * 668265263u + uint32_t(z) * 2147483647u;
  h = (h ^ (h >> 13)) * 1274126177u;
  return h ^ (h >> 16);
}
// Mostly plain walls, with some patterned patches (pictures, shelves, rugs).
static float shade(V3 p, uint32_t seed) {
  auto q = [](float v, float s) { return int(std::floor(v / s + 0.013f)); };
  if (hash3(q(p.x, .7f), q(p.y, .7f), q(p.z, .7f), seed) % 100 >= 45) return 170;
  return 30 + hash3(q(p.x, .11f), q(p.y, .09f), q(p.z, .11f), seed + 1) % 190;
}

struct Sim {
  std::mt19937 rng{11};
  static const int DW = 160, DH = 90, GW = 640, GH = 480;
  std::vector<uint16_t> depth = std::vector<uint16_t>(DW * DH);
  std::vector<uint8_t> conf = std::vector<uint8_t>(DW * DH), gray = std::vector<uint8_t>(GW * GH);
  double now = 100;
  float ms = 0, worstMs = 0;
  int frames = 0;

  // session = where this run's coordinate origin lies in the real house
  void step(Mapper& m, const House& h, V3 eye, V3 dir, const M4& session) {
    std::normal_distribution<float> n(0, 1);
    M4 pose = cameraPose(eye, eye + dir, {0, 1, 0});
    auto ray = [&](float x, float y) {
      return V3{pose.m[0] * x + pose.m[4] * y - pose.m[8], pose.m[1] * x + pose.m[5] * y - pose.m[9],
                pose.m[2] * x + pose.m[6] * y - pose.m[10]};
    };
    const float F = 125, GF = 480;
    for (int v = 0; v < DH; v++)
      for (int u = 0; u < DW; u++) {
        float z = hitDistance(h, eye, ray((u + .5f - DW / 2) / F, (DH / 2 - v - .5f) / F)) * (1 + 0.015f * n(rng));
        depth[v * DW + u] = uint16_t(std::min(z, 60.f) * 1000);
        conf[v * DW + u] = rng() % 10 ? 220 : 20;
      }
    bool picture = frames % 3 == 0;
    if (picture)
      for (int v = 0; v < GH; v++)
        for (int u = 0; u < GW; u++) {
          V3 d = ray((u + .5f - GW / 2) / GF, (GH / 2 - v - .5f) / GF);
          float s = shade(eye + d * hitDistance(h, eye, d), h.seed) + 4 * ((int(rng() & 255) - 128) / 128.f);
          gray[v * GW + u] = uint8_t(std::min(255.f, std::max(0.f, s)));
        }
    DepthFrame f;
    f.depth = (uint8_t*)depth.data(); f.depthRowStride = DW * 2;
    f.conf = conf.data(); f.confRowStride = DW;
    f.width = DW; f.height = DH; f.fx = f.fy = F; f.cx = DW / 2; f.cy = DH / 2;
    GrayImage g;
    if (picture) g.px = gray.data();
    g.width = GW; g.height = GH; g.stride = GW; g.fx = g.fy = GF; g.cx = GW / 2; g.cy = GH / 2;
    auto t0 = std::chrono::steady_clock::now();
    m.onFrame(f, g, mul(rigidInverse(session), pose), now);
    float took = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
    ms += took;
    worstMs = std::max(worstMs, took);
    now += 0.1;
    frames++;
  }
  // Turn around on a small circle, looking down, level and up.
  void lookAround(Mapper& m, const House& h, V3 c, const M4& s, int turns = 4, float from = 0) {
    for (int i = 0; i < turns * 90; i++) {
      float a = from + i * 2 * float(M_PI) / 90;
      static const float tilt[4] = {0, -0.6f, 0.55f, -0.25f};
      float t = tilt[i / 90 % 4];
      step(m, h, c + V3{0.5f * cosf(a), 0.05f * sinf(3 * a), 0.5f * sinf(a)},
           {cosf(a) * cosf(t), sinf(t), sinf(a) * cosf(t)}, s);
    }
  }
  void walk(Mapper& m, const House& h, V3 a, V3 b, const M4& s) {
    int n = int(length(b - a) / 0.05f);
    V3 d = normalize(b - a);
    for (int i = 0; i <= n; i++) step(m, h, a + d * (i * 0.05f), normalize(d + V3{0, -0.15f, 0}), s);
  }
};
static M4 origin(float yaw, V3 p) {
  return {{cosf(yaw), 0, -sinf(yaw), 0, 0, 1, 0, 0, sinf(yaw), 0, cosf(yaw), 0, p.x, p.y, p.z, 1}};
}
static int fails = 0;
static void ok(const char* what, bool good, const char* fmt = "", double a = 0, double b = 0, double c = 0) {
  printf("%-46s %s  ", what, good ? "ok  " : "FAIL");
  printf(fmt, a, b, c);
  puts("");
  fails += !good;
}
static bool nearly(float a, float b, float t) { return std::fabs(a - b) <= t; }
static bool sized(const Box& b, float l, float w, float h, float t) {
  return nearly(std::max(b.length(), b.width()), l, t) && nearly(std::min(b.length(), b.width()), w, t) &&
         nearly(b.height(), h, t);
}
// How far a saved map is off, given where its first session started.
static float mapError(const Mapper& m, const M4& firstSession, const M4& session, V3 at) {
  V3 inSession = transform(rigidInverse(session), at);
  return length(transform(firstSession, transform(m.toMap, inSession)) - at);
}

int main() {
  char dir1[] = "/tmp/placesXXXXXX", dir2[] = "/tmp/placesXXXXXX";
  if (!mkdtemp(dir1) || !mkdtemp(dir2)) return 2;
  House h = house(5, true), moved = house(5, false), other = house(99, true, true);
  const V3 A{0.3f, 0, 0.5f}, doorA{1.6f, 0, 1.05f}, doorB{3.6f, 0, 1.05f}, B{4.3f, 0, 0.1f};
  M4 s1 = origin(0.4f, {0.3f, 0.1f, 0.5f}), s2 = origin(-2.1f, {-0.5f, -0.2f, 0.2f}), s3 = origin(1.3f, {4, 0, 0});
  Sim sim;
  {
    puts("-- first visit: living room only");
    Mapper m;
    m.open(dir1);
    m.beginSession();
    sim.lookAround(m, h, A, s1);
    const Room* r = m.room();
    ok("room found", r && m.world.rooms.size() == 1, "%.0f rooms", m.world.rooms.size());
    if (r) ok("room size 5.00 x 4.00 x 2.70", sized(r->box, 5, 4, 2.7f, 0.1f), "%.2f %.2f %.2f", r->box.length(), r->box.width(), r->box.height());
    ok("one object (the table)", m.world.items.size() == 1, "%.0f", m.world.items.size());
    if (!m.world.items.empty()) {
      const Box& b = m.world.items[0].box;
      ok("table size 1.20 x 0.80 x 0.75", sized(b, 1.2f, 0.8f, 0.75f, 0.12f), "%.2f %.2f %.2f", b.length(), b.width(), b.height());
    }
    m.renameRoom("Living room");
    ok("saved", m.save(), "%.0f views, %.0f points", m.world.views.size(), m.world.map.points().size());
  }
  size_t before = 0;
  {
    puts("-- second visit: new start point, then on to the next room");
    Mapper m;
    m.open(dir1);
    m.beginSession();
    double t0 = sim.now;
    for (int i = 0; i < 120 && !m.recognised; i++) {
      float a = 2 + i * 0.04f;
      sim.step(m, h, A + V3{0.3f, 0.1f, -0.3f}, {cosf(a), -0.1f, sinf(a)}, s2);
    }
    ok("place recognised", m.recognised, "after %.1f s", sim.now - t0);
    float e = mapError(m, s1, s2, A);
    ok("position error under 5 cm", e < 0.05f, "%.3f m", e);
    sim.lookAround(m, h, A, s2, 1);
    ok("knows the room by name", m.room() && m.room()->name == "Living room");
    auto inside = [&] {  // points of the living room itself, not what shows through the door
      size_t n = 0;
      for (auto& p : m.world.map.points())
        n += p.hits >= ReconMap::kMinHits && m.world.rooms[0].box.contains({p.x, p.y, p.z}, 0.1f);
      return n;
    };
    size_t n0 = inside();
    float share[3];
    for (float& x : share) {
      sim.lookAround(m, h, A, s2, 2);
      x = 0;
      for (int i = 0; i < 20; i++) {  // the sides without the door
        float a = 1.2f + i * 0.2f;
        sim.step(m, h, A, {cosf(a), 0, sinf(a)}, s2);
        x += m.knownShare / 20;
      }
    }
    ok("already-scanned share grows to over 90 %", share[2] >= share[0] && share[2] > 0.9f, "%.0f, %.0f, %.0f %%", share[0] * 100, share[1] * 100, share[2] * 100);
    size_t n1 = inside();
    ok("rescan adds almost nothing", n1 < n0 * 1.06, "%.0f -> %.0f points", n0, n1);
    sim.walk(m, h, A, doorA, s2);
    sim.walk(m, h, doorA, doorB, s2);
    sim.walk(m, h, doorB, B, s2);
    sim.lookAround(m, h, B, s2);
    const Room* r = m.room();
    ok("second room is a new room", r && m.world.rooms.size() == 2 && r->name.empty(), "%.0f rooms", m.world.rooms.size());
    if (r) ok("second room 4.00 x 3.50 x 2.70", sized(r->box, 4, 3.5f, 2.7f, 0.1f), "%.2f %.2f %.2f", r->box.length(), r->box.width(), r->box.height());
    ok("saved into the same place", m.save() && m.savedPlaces() == 0);
    before = m.world.map.trusted();
  }
  {
    puts("-- third visit: starts in room 2, and the table has been taken away");
    Mapper m;
    m.open(dir1);
    m.beginSession();
    double t0 = sim.now;
    for (int i = 0; i < 150 && !m.recognised; i++) {
      float a = -1 + i * 0.04f;
      sim.step(m, moved, B, {cosf(a), -0.1f, sinf(a)}, s3);
    }
    ok("recognised from room 2", m.recognised, "after %.1f s", sim.now - t0);
    sim.lookAround(m, moved, B, s3, 1);
    ok("is in room 2", m.room() && m.room()->id == 2);
    sim.walk(m, moved, B, doorB, s3);
    sim.walk(m, moved, doorB, doorA, s3);
    sim.walk(m, moved, doorA, A, s3);
    sim.lookAround(m, moved, A, s3);
    sim.lookAround(m, moved, A, s3);
    ok("back in the living room", m.room() && m.room()->name == "Living room");
    int left = 0;
    for (auto& i : m.world.items) left += i.room == 1;
    for (auto& i : m.world.items) {
      V3 c = transform(s1, i.box.centre());
      printf("   object %d: at %.2f %.2f %.2f, %.2f x %.2f x %.2f\n", i.id, c.x, c.y - FL, c.z, i.box.length(), i.box.width(), i.box.height());
    }
    ok("missing table was forgotten", left == 0, "%.0f objects left", left);
    ok("rest of the map is intact", m.world.map.trusted() > before * 0.85, "%.0f -> %.0f points", before, m.world.map.trusted());
    float e = mapError(m, s1, s3, A);
    ok("position error under 6 cm", e < 0.06f, "%.3f m", e);
  }
  {
    puts("-- a different house with the same floor plan");
    Mapper m;
    m.open(dir1);
    m.beginSession();
    sim.lookAround(m, other, A, s2, 3);
    ok("not mistaken for the first house", !m.recognised && m.savedPlaces() == 1);
  }
  {
    puts("-- two places saved separately turn out to be connected");
    for (int i = 0; i < 2; i++) {
      Mapper m;
      if (i == 0) m.open(dir2); else { m.open("/nonexistent"); }
      m.beginSession();
      sim.lookAround(m, h, i ? B : A, i ? s3 : s1);
      m.renameRoom(i ? "Kitchen" : "Living room");
      if (i) m.world.file = std::string(dir2) + "/2.place";
      m.save();
    }
    Mapper m;
    m.open(dir2);
    ok("two places remembered", m.savedPlaces() == 2, "%.0f", m.savedPlaces());
    m.beginSession();
    sim.lookAround(m, h, A, s2, 1);
    sim.walk(m, h, A, doorA, s2);
    sim.walk(m, h, doorA, doorB, s2);
    sim.walk(m, h, doorB, B, s2);
    sim.lookAround(m, h, B, s2, 2);
    ok("joined into one place", m.savedPlaces() == 0 && m.world.rooms.size() == 2, "%.0f left, %.0f rooms", m.savedPlaces(), m.world.rooms.size());
    ok("both names kept", m.room() && m.room()->name == "Kitchen");
    m.save();
    Mapper again;
    again.open(dir2);
    ok("one file on disk", again.savedPlaces() == 1, "%.0f", again.savedPlaces());
  }
  {
    puts("-- automatic tool choice");
    Autopilot a;
    Autopilot::In in;
    int switches = 0;
    bool last = false;
    auto run = [&](double secs) {
      for (double t = 0; t < secs; t += 0.1) {
        in.now += 0.1;
        a.update(in);
        switches += a.out.light != last;
        last = a.out.light;
      }
    };
    in.brightness = 120; run(5);
    ok("normal room: depth only", !a.out.light && !a.out.sound && !a.out.sparse);
    in.brightness = 15; run(3);
    ok("dark: light on", a.out.light);
    in.brightness = 90; run(30);  // the lamp itself brightens the picture
    ok("light does not flicker", a.out.light && switches == 1, "%.0f switches", switches);
    in.brightness = 170; run(20);
    ok("daylight: light off", !a.out.light);
    in.wall = 1.5f; in.wallSteady = 1; run(1);
    ok("still at a wall: sound on", a.out.sound);
    in.soundDone = true; run(1);
    ok("distances checked: sound off", !a.out.sound);
    in.depthShare = 0.05f; run(1);
    ok("no usable depth: sparse points", a.out.sparse);
  }
  printf("average %.1f ms per frame, worst %.1f ms\n", sim.ms / sim.frames, sim.worstMs);
  puts(fails ? "HOUSE FAILED" : "HOUSE PASSED");
  return fails != 0;
}
