// SPDX-License-Identifier: Apache-2.0
// A simulated room with a mirror, a sunlit window, a door, furniture and a plain wall area
// without depth. Checks that each is recognised and that reflections leave the map.
#include <sys/stat.h>
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <random>
#include "detector.h"
#include "mapper.h"

static const float FL = -1.4f, CE = 1.3f;
struct Solid { V3 lo, hi; };
static std::vector<Solid> solids;
static V3 SUN;
struct Rect { float x0, x1, y0, y1; };
static const Rect MIR{-1.2f, 0, FL + 0.5f, FL + 1.9f}, WIN{0.2f, 1.6f, FL + 0.9f, FL + 2.0f};  // on z = 2 / z = -2
static const Rect BLANK{-1, 1, FL + 0.6f, FL + 2.0f};                                           // on x = -2.5 (z, y)

static void build() {
  float t = 0.15f;
  solids = {{{-3, FL - t, -2.15f}, {7, FL, 3}}, {{-3, CE, -2.15f}, {7, CE + t, 3}},
            {{-2.65f, FL, -2.15f}, {-2.5f, CE, 2.15f}}, {{6.1f, FL, -2.15f}, {6.25f, CE, 2.15f}},
            {{-2.65f, FL, 2}, {6.25f, CE, 2.15f}},
            {{-2.65f, FL, -2.15f}, {WIN.x0, CE, -2}}, {{WIN.x1, FL, -2.15f}, {6.25f, CE, -2}},   // window wall
            {{WIN.x0, FL, -2.15f}, {WIN.x1, WIN.y0, -2}}, {{WIN.x0, WIN.y1, -2.15f}, {WIN.x1, CE, -2}},
            {{2.5f, FL, -2}, {2.65f, CE, 0.6f}}, {{2.5f, FL, 1.5f}, {2.65f, CE, 2}},              // door wall
            {{2.5f, FL + 2.05f, 0.6f}, {2.65f, CE, 1.5f}},
            {{-40, FL - 1.1f, -40}, {40, FL - 1, -2.2f}}, {{-30, FL - 1, -13}, {30, 8, -12}},     // outside
            {{-1.9f, FL + 0.70f, -1.3f}, {-0.7f, FL + 0.75f, -0.5f}}};                           // table top
  for (float x : {-1.9f, -0.76f}) for (float z : {-1.3f, -0.56f})
    solids.push_back({{x, FL, z}, {x + 0.06f, FL + 0.7f, z + 0.06f}});
  solids.push_back({{-1.9f, FL + 0.42f, 0.6f}, {-1.45f, FL + 0.47f, 1.05f}});                    // chair
  solids.push_back({{-1.9f, FL + 0.47f, 0.6f}, {-1.85f, FL + 0.92f, 1.05f}});
  for (float x : {-1.9f, -1.5f}) for (float z : {0.6f, 1.0f})
    solids.push_back({{x, FL, z}, {x + 0.05f, FL + 0.42f, z + 0.05f}});
}
static float cast(V3 o, V3 d, V3* normal = nullptr) {
  float best = 100;
  const float *O = &o.x, *D = &d.x;
  for (auto& b : solids) {
    float t0 = 1e-4f, t1 = best;
    int ax = -1;
    const float *A = &b.lo.x, *B = &b.hi.x;
    for (int i = 0; i < 3 && t0 < t1; i++) {
      float q = 1 / D[i], a = (A[i] - O[i]) * q, c = (B[i] - O[i]) * q;
      if (std::min(a, c) > t0) { t0 = std::min(a, c); ax = i; }
      t1 = std::min(t1, std::max(a, c));
    }
    if (t0 < t1 && t0 > 1e-3f) {
      best = t0;
      if (normal) *normal = {ax == 0 ? (D[0] > 0 ? -1.f : 1.f) : 0, ax == 1 ? (D[1] > 0 ? -1.f : 1.f) : 0, ax == 2 ? (D[2] > 0 ? -1.f : 1.f) : 0};
    }
  }
  return best;
}
static bool in(const Rect& r, float x, float y) { return x > r.x0 && x < r.x1 && y > r.y0 && y < r.y1; }
static bool onMirror(V3 h) { return std::fabs(h.z - 2) < 0.01f && in(MIR, h.x, h.y); }
static uint32_t hash3(int x, int y, int z) {
  uint32_t h = 5 + uint32_t(x) * 374761393u + uint32_t(y) * 668265263u + uint32_t(z) * 2147483647u;
  h = (h ^ (h >> 13)) * 1274126177u;
  return h ^ (h >> 16);
}
static float albedo(V3 p) {
  auto q = [](float v, float s) { return int(std::floor(v / s + 0.013f)); };
  if (p.y < FL + 0.01f || std::fabs(p.x + 2.5f) < 0.01f) return 0.45f;  // plain floor and plain wall
  if (hash3(q(p.x, .7f), q(p.y, .7f), q(p.z, .7f)) % 100 >= 50) return 0.5f;
  return 0.1f + 0.6f * (hash3(q(p.x, .11f), q(p.y, .09f), q(p.z, .11f)) % 100) / 100;
}
// What a ray sees: total distance and brightness (0..1, before the picture curve).
static float see(V3 o, V3 d, bool lamp, float* light) {
  V3 n{}, from = o;
  float t = cast(o, d, &n), path = t;
  V3 h = o + d * t;
  if (t < 99 && onMirror(h)) {
    d.z = -d.z;
    o = h + d * 1e-3f;
    t = cast(o, d, &n);
    path += t;
    h = o + d * t;
  }
  if (light) {
    if (t > 99) { *light = 1; return path; }
    float l = 0.12f;
    V3 off = h + n * 2e-3f;
    if (h.z < -2.2f) l = 1.6f;
    else if (dot(n, SUN) > 0 && cast(off, SUN) > 99) l += 4 * dot(n, SUN);
    if (lamp) { float c = -dot(d, n) / length(d); l += 0.5f * std::max(0.f, c) / (path * path * dot(d, d)); }
    *light = std::min(1.f, l * albedo(h));
  }
  (void)from;
  return path;
}

static std::mt19937 rng(4);
static double now_ = 50;
struct Shot { std::vector<uint8_t> px; GrayImage g; M4 pose; };
static const int GW = 640, GH = 480, DW = 160, DH = 90;

static V3 pixelDir(const M4& p, float x, float y) {
  return {p.m[0] * x + p.m[4] * y - p.m[8], p.m[1] * x + p.m[5] * y - p.m[9], p.m[2] * x + p.m[6] * y - p.m[10]};
}
static Shot photo(const M4& pose, const M4& session, bool lamp) {
  Shot s;
  s.px.resize(GW * GH);
  V3 eye{pose.m[12], pose.m[13], pose.m[14]};
  const float F = 480;
  struct Glint { V3 d; float cosine; };
  std::vector<Glint> glints;
  if (lamp) {
    if (in(MIR, eye.x, eye.y)) glints.push_back({{0, 0, 1}, cosf(2.3f / 57.3f)});
    if (in(WIN, eye.x, eye.y)) glints.push_back({{0, 0, -1}, cosf(0.7f / 57.3f)});
  }
  for (int v = 0; v < GH; v++)
    for (int u = 0; u < GW; u++) {
      V3 d = pixelDir(pose, (u + .5f - GW / 2) / F, (GH / 2 - v - .5f) / F);
      float l;
      see(eye, d, lamp, &l);
      float b = 255 * powf(l, 1 / 2.2f) + (int(rng() & 7) - 3);
      for (auto& g : glints) if (dot(normalize(d), g.d) > g.cosine) b = 255;
      s.px[v * GW + u] = uint8_t(std::min(255.f, std::max(0.f, b)));
    }
  s.g.width = GW; s.g.height = GH; s.g.stride = GW; s.g.fx = s.g.fy = F; s.g.cx = GW / 2; s.g.cy = GH / 2;
  s.pose = mul(rigidInverse(session), pose);
  return s;
}
static int blinks = 0, echoes = 0, asked = 0, hinted = 0;
static void step(Mapper& m, V3 eye, V3 dir, const M4& session, bool probe = true) {
  std::normal_distribution<float> n(0, 1);
  M4 pose = cameraPose(eye, eye + dir, {0, 1, 0});
  static std::vector<uint16_t> depth(DW * DH), soft(DW * DH);
  static std::vector<uint8_t> conf(DW * DH);
  const float F = 125;
  for (int v = 0; v < DH; v++)
    for (int u = 0; u < DW; u++) {
      V3 d = pixelDir(pose, (u + .5f - DW / 2) / F, (DH / 2 - v - .5f) / F);
      float t = cast(eye, d), z = see(eye, d, false, nullptr);
      V3 h = eye + d * t;
      bool blank = std::fabs(h.x + 2.5f) < 0.01f && h.z > BLANK.x0 && h.z < BLANK.x1 && h.y > BLANK.y0 && h.y < BLANK.y1;
      depth[v * DW + u] = blank ? 0 : uint16_t(std::min(60.f, z * (1 + 0.012f * n(rng))) * 1000);
      conf[v * DW + u] = blank || rng() % 10 == 0 ? 0 : 220;
      soft[v * DW + u] = uint16_t(std::min(60.f, z * (1 + 0.03f * n(rng))) * 1000);
    }
  DepthFrame f, s;
  f.depth = (uint8_t*)depth.data(); f.depthRowStride = DW * 2; f.conf = conf.data(); f.confRowStride = DW;
  f.width = DW; f.height = DH; f.fx = f.fy = F; f.cx = DW / 2; f.cy = DH / 2;
  s = f;
  s.depth = (uint8_t*)soft.data(); s.conf = nullptr;
  static int k = 0;
  Shot g;
  g.pose = mul(rigidInverse(session), pose);
  if (k++ % 4 == 0) { g = photo(pose, session, false); g.g.px = g.px.data(); }
  m.onFrame(f, g.g, g.pose, now_, s);
  now_ += 0.12;
  if (probe && k % 6 == 0 && m.wantsBlink()) {
    // The hand moves a little between the two pictures.
    Shot a = photo(pose, session, false);
    V3 e2 = eye + V3{0.01f, 0.005f, -0.01f};
    Shot b = photo(cameraPose(e2, e2 + normalize(dir) + V3{0.02f, 0.01f, 0}, {0, 1, 0}), session, true);
    a.g.px = a.px.data(); b.g.px = b.px.data();
    m.onBlink(a.g, a.pose, b.g, b.pose);
    blinks++;
  }
  if (probe && k % 2 == 0) {
    float d = m.echoTarget();
    if (d > 0) {
      V3 face = normalize(dir);
      bool mirror = face.z > 0.9f && in({MIR.x0 + .2f, MIR.x1 - .2f, MIR.y0 + .2f, MIR.y1 - .2f}, eye.x, eye.y);
      bool glass = face.z < -0.9f && in({WIN.x0 + .2f, WIN.x1 - .2f, WIN.y0 + .2f, WIN.y1 - .2f}, eye.x, eye.y);
      m.onEcho(mirror ? 2 - eye.z : glass ? eye.z + 2 : 0, true);
      echoes++;
    }
  }
  if (m.question() > 0) asked++;
  if (m.sunPatchCut()) hinted++;
}
static void turns(Mapper& m, V3 c, const M4& s, int n, bool probe = true) {
  static const float tilt[5] = {0, -0.65f, 0.55f, -0.3f, -0.95f};
  for (int i = 0; i < n * 90; i++) {
    float a = i * 2 * float(M_PI) / 90, t = tilt[i / 90 % 5];
    step(m, c + V3{0.45f * cosf(a), 0.05f * sinf(3 * a), 0.45f * sinf(a)}, {cosf(a) * cosf(t), sinf(t), sinf(a) * cosf(t)}, s, probe);
  }
}
static void walk(Mapper& m, V3 a, V3 b, V3 look, const M4& s) {
  int n = int(length(b - a) / 0.04f) + 1;
  for (int i = 0; i <= n; i++) step(m, a + (b - a) * (float(i) / n), normalize(look.y > 5 ? b - a : look), s);
}
static int fails = 0;
static void ok(const char* what, bool good, const char* fmt = "", double a = 0, double b = 0, double c = 0) {
  printf("%-44s %s  ", what, good ? "ok  " : "FAIL");
  printf(fmt, a, b, c);
  puts("");
  fails += !good;
}
static const Opening* at(const Mapper& m, const M4& first, V3 where) {
  V3 p = transform(rigidInverse(first), where);
  for (auto& o : m.world.surf.openings) {
    V3 c = (o.corner(0) + o.corner(3)) * 0.5f;
    if (length(c - p) < 0.45f) return &o;
  }
  return nullptr;
}
static void show(const Mapper& m, const M4& first) {
  for (auto& o : m.world.surf.openings) {
    V3 c = transform(first, (o.corner(0) + o.corner(3)) * 0.5f);
    printf("   %-8s %.2f at %.2f %.2f %.2f size %.2f x %.2f copy %.2f/%d echo %d/%d spots g%d m%d none%d sun %d stray %d walk %d\n",
           kindName(o.kind), o.sure, c.x, c.y - FL, c.z, o.w.length, o.w.height, o.copy, o.copied, o.echo, o.silent,
           o.glassSpot, o.mirrorSpot, o.noSpot, o.sunPatch, o.strayPatch, o.walked);
  }
  for (auto& i : m.world.items) {
    V3 c = transform(first, i.box.centre());
    printf("   item %d: %s %.2f at %.2f %.2f, %.2f x %.2f x %.2f\n", i.id, labelName(i.label), i.sure, c.x, c.z, i.box.length(), i.box.width(), i.box.height());
  }
}

int main() {
  build();
  const float el = 42 / 57.3f, az = 0.25f;  // the sun stands behind the window wall
  SUN = normalize({sinf(az) * cosf(el), sinf(el), -cosf(az) * cosf(el)});

  // Astronomy: solar noon in Addis Ababa on 15 December 2026, about 09:20 UTC.
  V3 s = sunDirection(1797326400.0, 9.03, 38.74);
  float high = asinf(s.z) * 57.3f;  // s is (east, north, up)
  ok("sun at noon in Addis Ababa", std::fabs(high - 57.7f) < 1 && s.y < 0 && std::fabs(s.x) < 0.06f, "%.1f degrees high", high);

  float yaw = 0.6f;
  M4 first{{cosf(yaw), 0, -sinf(yaw), 0, 0, 1, 0, 0, sinf(yaw), 0, cosf(yaw), 0, 0.2f, 0, 0.1f, 1}};
  V3 trueSun = transform(rigidInverse(first), SUN) - transform(rigidInverse(first), V3{0, 0, 0});
  char dir[] = "/tmp/lightXXXXXX";
  if (!mkdtemp(dir)) return 2;
  Mapper m;
  m.open(dir);
  m.beginSession();
  m.setSun(turned(trueSun, 0.25f));  // the compass is 14 degrees off

  const V3 C{0.3f, 0, 0.1f};
  turns(m, C, first, 2, false);
  size_t ghosts = 0;
  auto countGhosts = [&] {
    size_t n = 0;
    for (auto& p : m.world.map.points()) {
      V3 w = transform(first, {p.x, p.y, p.z});
      n += p.hits >= 3 && w.z > 2.3f;
    }
    return n;
  };
  ghosts = countGhosts();
  ok("room found", m.room() != nullptr);
  turns(m, C, first, 3);
  for (int i = 0; i < 60; i++) {  // so the person points the phone at it
    V3 e{0.2f + 0.6f * sinf(i * 0.1f), 0.1f, 0.9f};
    step(m, e, normalize(V3{0.5f + 0.4f * cosf(i * 0.23f), FL, -0.45f + 0.4f * sinf(i * 0.31f)} - e), first);
  }
  walk(m, C, {0.9f, 0, -0.6f}, {0, 0, -1}, first);       // face the window
  for (int i = 0; i < 50; i++) step(m, {0.9f + 0.1f * sinf(i * 0.3f), 0.03f * cosf(i * 0.2f), -0.6f}, {0.05f * sinf(i * 0.4f), 0, -1}, first);
  walk(m, {0.9f, 0, -0.6f}, {-0.6f, 0, 0.5f}, {0, 0, 1}, first);  // face the mirror
  for (int i = 0; i < 50; i++) step(m, {-0.6f + 0.1f * sinf(i * 0.3f), 0.03f * cosf(i * 0.2f), 0.5f}, {0.05f * sinf(i * 0.4f), 0, 1}, first);
  walk(m, {-0.6f, 0, 0.5f}, {-0.8f, 0, 0}, {-1, 0, 0}, first);    // face the plain wall
  for (int i = 0; i < 40; i++) step(m, {-0.8f, 0, 0.3f * sinf(i * 0.2f)}, {-1, 0.15f * cosf(i * 0.3f), 0}, first);
  turns(m, {-0.2f, 0.1f, -0.1f}, first, 5);
  walk(m, {0, 0, 0}, {1.5f, 0, 1.05f}, {0, 9, 0}, first);
  walk(m, {1.5f, 0, 1.05f}, {3.6f, 0, 1.05f}, {1, 0, 0}, first);
  walk(m, {3.6f, 0, 1.05f}, {1.2f, 0, 1.0f}, {0, 9, 0}, first);
  turns(m, C, first, 2);
  show(m, first);

  ok("asked to see the whole patch of sunlight", hinted > 0, "%.0f frames", hinted);
  const Opening *mir = at(m, first, {-0.6f, FL + 1.2f, 2}), *win = at(m, first, {0.9f, FL + 1.45f, -2}), *door = at(m, first, {2.5f, FL + 1.02f, 1.05f});
  ok("mirror recognised", mir && mir->kind == kMirror, "%.0f %% sure", mir ? mir->sure * 100 : 0);
  if (mir) ok("mirror size 1.20 x 1.40", std::fabs(mir->w.length - 1.2f) < 0.16f && std::fabs(mir->w.height - 1.4f) < 0.16f, "%.2f x %.2f", mir->w.length, mir->w.height);
  size_t left = countGhosts();
  ok("reflected room removed from the map", ghosts > 2000 && left < ghosts / 50, "%.0f -> %.0f points", ghosts, left);
  m.world.solid.remesh(1 << 20, {});
  size_t bad = 0, kept = 0;
  for (auto& c : m.world.solid.chunks())
    for (auto& v : c.second.v) {
      V3 w = transform(first, {v.x, v.y, v.z});
      bad += w.z > 2.3f;
      kept += w.z <= 2.1f;
    }
  ok("reflected room removed from the surface", bad * 200 < kept, "%.0f of %.0f vertices", bad, kept);
  ok("window recognised", win && win->kind == kWindow, "%.0f %% sure", win ? win->sure * 100 : 0);
  if (win) ok("window size 1.40 x 1.10", std::fabs(win->w.length - 1.4f) < 0.12f && std::fabs(win->w.height - 1.1f) < 0.12f, "%.2f x %.2f", win->w.length, win->w.height);
  ok("window traced from the sun patch", win && win->sunPatch > 0 && m.sunChecked(), "%.0f times", win ? win->sunPatch : 0);
  ok("door recognised", door && door->kind == kDoor, "%.0f %% sure", door ? door->sure * 100 : 0);
  ok("nothing else taken for an opening", m.world.surf.openings.size() <= 4, "%.0f openings", m.world.surf.openings.size());
  int fill = 0, wrong = 0, cells = 0;
  for (float z = BLANK.x0 + 0.05f; z < BLANK.x1; z += 0.1f)
    for (float y = BLANK.y0 + 0.05f; y < BLANK.y1; y += 0.1f) {
      V3 c = transform(rigidInverse(first), V3{-2.5f, y, z});
      bool hit = m.world.map.measured(c, transform(rigidInverse(first), V3{-1.5f, y, z}) - c);
      hit |= m.world.solid.covers(c);  // the surface fills plain areas from smoothed depth
      for (V3 p : m.estimated) hit |= length(p - c) < 0.08f;
      cells++;
      fill += hit;
    }
  for (V3 p : m.estimated) {
    V3 w = transform(first, p);
    if ((std::fabs(w.z + 2) < 0.08f && in(WIN, w.x, w.y)) || (std::fabs(w.z - 2) < 0.08f && in(MIR, w.x, w.y))) wrong++;
  }
  ok("plain wall area filled in", fill > 0.9f * cells, "%.0f %%", 100.0 * fill / cells);
  ok("mirror and window not filled in", wrong == 0, "%.0f points", wrong);
  auto item = [&](V3 p) {
    for (auto& i : m.world.items) if (length(transform(first, i.box.centre()) - p) < 0.35f) return &i;
    return (Item*)nullptr;
  };
  Item *tab = item({-1.3f, FL + 0.37f, -0.9f}), *cha = item({-1.67f, FL + 0.46f, 0.82f});
  ok("table named from its shape", tab && tab->label == lTable, "%.0f %% sure", tab ? tab->sure * 100 : 0);
  ok("chair named from its shape", cha && cha->label == lChair, "%.0f %% sure", cha ? cha->sure * 100 : 0);

  // The camera model agrees with the shape, then strongly disagrees about an unknown thing.
  if (cha) {
    float before = cha->sure;
    float shape[kLabels] = {};
    Item odd;
    odd.seen = 5;
    odd.votes[lPlant] = 3.5f;
    decideLabel(shape, &odd);
    ok("camera model alone can name a plant", odd.label == lPlant, "%.0f %% sure", odd.sure * 100);
    Item both = *cha;
    both.seen = 4;
    both.votes[lChair] = 2.8f;
    decideLabel(both.shape, &both);
    ok("both together are more certain", both.label == lChair && both.sure > before, "%.0f %%", both.sure * 100);
    Item none;
    decideLabel(shape, &none);
    ok("no evidence, no name", none.label == lNone);
  }

  // Marking by hand: four taps on the wall at x = -2.5, then "window".
  walk(m, C, C, {-1, 0, 0}, first);
  m.startMarking();
  V3 eye = transform(m.toMap, transform(rigidInverse(first), C));
  for (V3 c : {V3{-2.5f, FL + 0.3f, -1.8f}, V3{-2.5f, FL + 0.3f, -1.3f}, V3{-2.5f, FL + 1, -1.3f}, V3{-2.5f, FL + 1, -1.8f}})
    m.markAt(eye, normalize(transform(m.toMap, transform(rigidInverse(first), c)) - eye));
  ok("asks what was marked", m.question() == -1, "%.0f corners", m.marks());
  m.answer(-1, kWindow);
  const Opening* own = at(m, first, {-2.5f, FL + 0.65f, -1.55f});
  ok("marked window 0.50 x 0.70", own && own->user && own->kind == kWindow && std::fabs(own->w.length - 0.5f) < 0.05f && std::fabs(own->w.height - 0.7f) < 0.05f, "%.2f x %.2f", own ? own->w.length : 0, own ? own->w.height : 0);

  size_t count = m.world.surf.openings.size();
  ok("saved", m.save());
  Mapper again;
  again.open(dir);
  again.beginSession();
  M4 second{{cosf(-1.f), 0, -sinf(-1.f), 0, 0, 1, 0, 0, sinf(-1.f), 0, cosf(-1.f), 0, -0.4f, 0.1f, 0.3f, 1}};
  for (int i = 0; i < 150 && !again.recognised; i++) {
    float a = i * 0.05f + 4.2f;
    step(again, C, {cosf(a), -0.1f, sinf(a)}, second, false);
  }
  ok("place recognised again", again.recognised);
  const Opening* mir2 = at(again, first, {-0.6f, FL + 1.2f, 2});
  again.world.solid.remesh(1 << 20, {});
  ok("surface remembered", again.world.solid.triangles() * 10 > m.world.solid.triangles() * 9, "%.0f of %.0f triangles", again.world.solid.triangles(), m.world.solid.triangles());
  ok("mirror, window, door remembered", mir2 && mir2->kind == kMirror && again.world.surf.openings.size() == count, "%.0f openings", again.world.surf.openings.size());
  Item* t2 = nullptr;
  for (auto& i : again.world.items) if (i.label == lTable) t2 = &i;
  ok("table remembered by name", t2 != nullptr);

  // Picture preparation for the camera model: turning there and back must agree.
  Detection d{};
  float q[4] = {0.1f, 0.2f, 0.4f, 0.6f};  // a box in the upright picture of a phone held upright
  boxToCamera(q, 640, 480, -1, 0, &d);
  ok("boxes turn back to camera pixels", (std::fabs(d.x0 - 64) < 1 && std::fabs(d.x1 - 256) < 1) || std::fabs(d.x0 - 384) < 1, "%.0f %.0f %.0f", d.x0, d.x1, d.y0);
  printf("%d blinks, %d echoes, %d frames with a question open\n", blinks, echoes, asked);
  puts(fails ? "LIGHT FAILED" : "LIGHT PASSED");
  return fails != 0;
}
