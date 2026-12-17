// SPDX-License-Identifier: Apache-2.0
// Runs the real reconstruction and drawing code on a PC against a simulated room
// (5.00 x 4.00 x 2.70 m, rotated 25 degrees, with a table), then checks the numbers.
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <random>
#include "scene.h"

static const float L = 5.0f, W = 4.0f, H = 2.7f, FLOOR = -1.4f, YAW = 25 * M_PI / 180;
static V3 rotY(V3 p, float a) {
  return {cosf(a) * p.x - sinf(a) * p.z, p.y, sinf(a) * p.x + cosf(a) * p.z};
}
static float slab(V3 o, V3 d, V3 lo, V3 hi, bool inside) {
  float t0 = -1e9f, t1 = 1e9f;
  const float *O = &o.x, *D = &d.x, *A = &lo.x, *B = &hi.x;
  for (int i = 0; i < 3; i++) {
    float a = (A[i] - O[i]) / D[i], b = (B[i] - O[i]) / D[i];
    t0 = std::max(t0, std::min(a, b));
    t1 = std::min(t1, std::max(a, b));
  }
  if (inside) return t1;
  return t0 < t1 && t0 > 0 ? t0 : 1e9f;
}
static float trace(V3 o, V3 d) {  // distance to the nearest surface
  o = rotY(o, -YAW); d = rotY(d, -YAW);
  float t = slab(o, d, {-L / 2, FLOOR, -W / 2}, {L / 2, FLOOR + H, W / 2}, true);
  return std::min(t, slab(o, d, {0.6f, FLOOR, -0.4f}, {1.8f, FLOOR + 0.75f, 0.4f}, false));
}
static int fails = 0;
static void check(const char* what, float got, float want, float tol) {
  bool ok = fabsf(got - want) <= tol;
  printf("%-26s got %.3f  expected %.3f  (+-%.2f)  %s\n", what, got, want, tol, ok ? "ok" : "FAIL");
  fails += !ok;
}
static void save(const char* name, int w, int h) {
  std::vector<uint8_t> px(w * h * 4);
  glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
  FILE* f = fopen(name, "wb");
  if (!f) return;
  fprintf(f, "P6\n%d %d\n255\n", w, h);
  for (int y = h - 1; y >= 0; y--)
    for (int x = 0; x < w; x++) fwrite(&px[(y * w + x) * 4], 1, 3, f);
  fclose(f);
}

int main() {
  auto getDisplay = (PFNEGLGETPLATFORMDISPLAYEXTPROC)eglGetProcAddress("eglGetPlatformDisplayEXT");
  EGLDisplay dpy = getDisplay(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, nullptr);
  if (!eglInitialize(dpy, nullptr, nullptr)) { puts("no EGL"); return 2; }
  eglBindAPI(EGL_OPENGL_ES_API);
  EGLint ca[] = {EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT,
                 EGL_RED_SIZE, 8, EGL_DEPTH_SIZE, 24, EGL_NONE}, n;
  EGLConfig cfg;
  eglChooseConfig(dpy, ca, &cfg, 1, &n);
  const int SW = 1080, SH = 2340;
  EGLint pa[] = {EGL_WIDTH, SW, EGL_HEIGHT, SH, EGL_NONE}, xa[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
  EGLSurface surf = eglCreatePbufferSurface(dpy, cfg, pa);
  eglMakeCurrent(dpy, surf, surf, eglCreateContext(dpy, cfg, EGL_NO_CONTEXT, xa));

  Scene s;
  World world;
  s.world = &world;
  if (!s.initGl()) { puts("shader failure"); return 2; }
  s.resize(SW, SH);

  // Depth sensor: 160x90 with 1.5 % noise, 2 % wild outliers, some low-confidence pixels.
  const int DW = 160, DH = 90;
  const float F = 125;
  std::mt19937 rng(7);
  std::normal_distribution<float> noise(0, 0.015f);
  std::uniform_real_distribution<float> uni(0, 1);
  std::vector<uint16_t> depth(DW * DH);
  std::vector<uint8_t> conf(DW * DH);
  M4 pose{};
  float trueCentre = 0, integrateMs = 0;
  const int FRAMES = 500;
  for (int i = 0; i < FRAMES; i++) {
    float a = i * 2 * M_PI / 100;  // five turns at different tilts
    V3 eye = rotY({-0.6f + 0.5f * cosf(a), 0.1f, 0.5f * sinf(a)}, YAW);
    float tilt = -0.75f + 1.5f * (i / 100) / 4;
    V3 dir{cosf(a) * cosf(tilt), sinf(tilt), sinf(a) * cosf(tilt)};
    pose = cameraPose(eye, eye + dir, {0, 1, 0});
    for (int v = 0; v < DH; v++)
      for (int u = 0; u < DW; u++) {
        V3 c{(u + 0.5f - DW / 2) / F, (DH / 2 - v - 0.5f) / F, -1};
        V3 d{pose.m[0] * c.x + pose.m[4] * c.y + pose.m[8] * c.z,
             pose.m[1] * c.x + pose.m[5] * c.y + pose.m[9] * c.z,
             pose.m[2] * c.x + pose.m[6] * c.y + pose.m[10] * c.z};
        float z = trace(eye, d);  // |c.z| = 1, so the ray parameter is the depth itself
        z *= 1 + noise(rng);
        if (uni(rng) < 0.02f) z = 0.3f + uni(rng) * 6;
        depth[v * DW + u] = uint16_t(z * 1000);
        conf[v * DW + u] = uni(rng) < 0.1f ? 30 : 220;
      }
    trueCentre = trace(eye, dir);
    DepthFrame f;
    f.depth = (uint8_t*)depth.data(); f.depthRowStride = DW * 2;
    f.conf = conf.data(); f.confRowStride = DW;
    f.width = DW; f.height = DH; f.fx = f.fy = F; f.cx = DW / 2; f.cy = DH / 2;
    auto t0 = std::chrono::steady_clock::now();
    world.map.integrate(f, pose);
    FarFrame c;  // colour picture: a pattern fixed to the room
    c.y.resize(DW * DH); c.u.assign(DW / 2 * DH / 2, 128); c.v.assign(DW / 2 * DH / 2, 128);
    for (int v = 0; v < DH; v++)
      for (int u = 0; u < DW; u++) {
        V3 q{(u + 0.5f - DW / 2) / F, (DH / 2 - v - 0.5f) / F, -1};
        V3 d{pose.m[0] * q.x + pose.m[4] * q.y + pose.m[8] * q.z, pose.m[1] * q.x + pose.m[5] * q.y + pose.m[9] * q.z, pose.m[2] * q.x + pose.m[6] * q.y + pose.m[10] * q.z};
        V3 p = rotY(eye + d * trace(eye, d), -YAW);
        bool table = p.y > FLOOR + 0.05f && p.y < FLOOR + 0.8f && p.x > 0.5f && p.x < 1.9f && std::fabs(p.z) < 0.5f, floor = p.y < FLOOR + 0.05f;
        c.y[v * DW + u] = uint8_t(table ? 90 : floor ? 120 + 25 * ((int(p.x * 3 + 99) + int(p.z * 3 + 99)) & 1) : 200);
        if (u % 2 == 0 && v % 2 == 0) { size_t k = v / 2 * (DW / 2) + u / 2; c.u[k] = table ? 95 : floor ? 110 : 125; c.v[k] = table ? 165 : floor ? 145 : 130; }
      }
    c.g = {c.y.data(), DW, DH, DW, F, F, DW / 2, DH / 2};
    c.pose = pose;
    world.solid.integrate(cleanDepth(f, DepthFrame(), pose, {}), pose, 1, i % 3 ? nullptr : &c);
    integrateMs += std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
    s.centre = centreDistance(f);
  }
  auto t0 = std::chrono::steady_clock::now();
  s.all = world.map.estimateRoom();
  float roomMs = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
  printf("points %zu, integrate %.2f ms/frame, room fit %.1f ms\n", world.map.points().size(),
         integrateMs / FRAMES, roomMs);

  check("crosshair distance", s.centre, trueCentre, 0.05f);
  check("room long side", std::max(s.all.length, s.all.width), L, 0.12f);
  check("room short side", std::min(s.all.length, s.all.width), W, 0.12f);
  check("room height", s.all.height, H, 0.12f);

  // Wall detector used by sound ranging: square-on wall, then a 30 degree angle.
  for (int tilted = 0; tilted < 2; tilted++) {
    for (int v = 0; v < DH; v++)
      for (int u = 0; u < DW; u++) {
        float x = (u + 0.5f - DW / 2) / F, z = 1.5f / (1 + (tilted ? 0.577f : 0.f) * x);
        depth[v * DW + u] = uint16_t(z * (1 + noise(rng)) * 1000);
        conf[v * DW + u] = 220;
      }
    DepthFrame f;
    f.depth = (uint8_t*)depth.data(); f.depthRowStride = DW * 2;
    f.conf = conf.data(); f.confRowStride = DW;
    f.width = DW; f.height = DH; f.fx = f.fy = F; f.cx = DW / 2; f.cy = DH / 2;
    check(tilted ? "angled wall rejected" : "square wall distance", facingWall(f), tilted ? 0 : 1.5f, 0.02f);
  }

  world.solid.remesh(1 << 20, {});
  // Through-the-camera view, then measure the table's long top edge by tapping it.
  V3 eye = rotY({-0.9f, 0.1f, -0.9f}, YAW), look = rotY({1.2f, FLOOR + 0.75f, 0}, YAW);
  M4 view = rigidInverse(cameraPose(eye, look, {0, 1, 0})), proj = perspective(1.2f, float(SW) / SH, 0.05f, 100);
  s.centre = trace(eye, normalize(look - eye));
  s.draw(view, proj, nullptr);
  V3 ends[2] = {rotY({0.65f, FLOOR + 0.75f, 0}, YAW), rotY({1.75f, FLOOR + 0.75f, 0}, YAW)};
  for (V3 e : ends) {
    float c[4];
    mulPoint(mul(proj, view), e, c);
    s.tap((c[0] / c[3] + 1) / 2 * SW, (1 - c[1] / c[3]) / 2 * SH);
  }
  float got = 0;
  sscanf(s.lastMeasure().c_str(), "Last measurement: %f", &got);
  check("tap-to-tap on table", got, 1.10f, 0.06f);
  // Single taps all over the picture should land on the true surface.
  float worst = 0, total = 0;
  int taps = 0;
  for (int gy = 1; gy < 8; gy++)
    for (int gx = 1; gx < 6; gx++) {
      float nx = gx / 3.f - 1, ny = 1 - gy / 4.f;
      V3 c{nx / proj.m[0], ny / proj.m[5], -1}, hit;
      M4 cam = rigidInverse(view);
      V3 d = normalize(V3{cam.m[0] * c.x + cam.m[4] * c.y + cam.m[8] * c.z,
                          cam.m[1] * c.x + cam.m[5] * c.y + cam.m[9] * c.z,
                          cam.m[2] * c.x + cam.m[6] * c.y + cam.m[10] * c.z});
      if (!world.map.pick(eye, d, &hit)) continue;  // part of the room never scanned
      float err = fabsf(length(hit - eye) - trace(eye, d));
      worst = std::max(worst, err);
      total += err;
      taps++;
    }
  printf("%d taps, worst error %.3f m\n", taps, worst);
  check("average tap error", total / std::max(taps, 1), 0, 0.03f);
  s.draw(view, proj, nullptr);
  save("scan.ppm", SW, SH);
  Room r;
  if (!findRoom(world.map, eye, &r)) { puts("room not found FAIL"); fails++; }
  r.id = s.here = 1;
  world.rooms.push_back(r);
  for (auto& b : findItems(world.map, r)) { Item i; i.id = 1; i.room = 1; i.box = b; world.items.push_back(i); }
  check("objects found", world.items.size(), 1, 0);
  // A tracking glitch can leave a few points far away. The 3D view must still show the room.
  for (int i = 0; i < 9000; i++)
    world.map.addPoint({300 + 3 * uni(rng), 2 * uni(rng), -200 + 3 * uni(rng)}, 5);
  s.all = world.map.estimateRoom();
  s.showCamera = false;
  s.draw(view, proj, nullptr);
  save("inside.ppm", SW, SH);
  s.showCamera = true;
  s.orbit = true;
  s.draw(view, proj, nullptr);
  save("room3d.ppm", SW, SH);
  auto coloured = [&] {
    std::vector<uint8_t> px(SW * SH * 4);
    glReadPixels(0, 0, SW, SH, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
    size_t n = 0;
    for (size_t i = 0; i < px.size(); i += 4) n += px[i] + px[i + 1] + px[i + 2] > 120;
    return float(n) / (SW * SH);
  };
  float share = coloured();
  printf("room fills %.0f %% of the 3D view\n", share * 100);
  if (share < 0.08f) { puts("3D view empty FAIL"); fails++; }

  FILE* f = fopen("room.ply", "wb");
  if (!f || !world.map.writePly(f)) { puts("ply FAIL"); fails++; }
  if (f) fclose(f);
  world.map.clear();
  s.clearMeasure();
  s.draw(view, proj, nullptr);
  GLenum e = glGetError();
  if (e) { printf("GL error %x\n", e); fails++; }
  puts(fails ? "FAILED" : "ALL PASSED");
  return fails != 0;
}
