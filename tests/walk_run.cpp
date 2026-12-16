// SPDX-License-Identifier: Apache-2.0
// Plays a short walk along a simulated street through the real walking controller,
// including its background thread and file writing.
#define main walk_sim_main
#include "walk_sim.cpp"
#undef main
#include <unistd.h>
#include "walk.h"

// Stand-in for the object model: reports one person in every picture strip.
static bool waiting_ = false;
static GrayImage lens_;
Detector::~Detector() {}
void Detector::submit(const ColourImage&, const GrayImage& g, const M4&, float, float) { waiting_ = true; lens_ = g; busy_ = true; }
bool Detector::poll(std::vector<Detection>* f, GrayImage* g, M4*) {
  if (!waiting_) return false;
  waiting_ = busy_ = false;
  f->assign(1, Detection{lPerson, 0.9f, 300, 100, 500, 420});
  *g = lens_;
  return true;
}
bool Detector::load(const void*, size_t) { return loaded_ = true; }

int main() {
  std::mt19937 rng(8);
  std::normal_distribution<float> n(0, 1);
  const char* dir = "/tmp/walk_run";
  if (system("rm -rf /tmp/walk_run; mkdir -p /tmp/walk_run/photos")) return 2;
  LocalFrame earth;
  earth.set({9.01, 38.76, 2300});
  Walk w;
  Detector model;
  model.load(nullptr, 0);
  ok("walk starts", w.start(dir, 1797338340, 0));
  double now = 0, slow = 0;
  for (int i = 0; i < 40; i++) {
    V3 eye{i * 0.35f - 5, 0.03f * std::sin(i * 0.9f), 0};
    FarFrame f = photo(eye, normalize({0.05f * std::sin(i * 0.4f), 0.04f, -1}), i * 0.9, rng);
    auto t0 = std::chrono::steady_clock::now();
    w.onPose(f.pose, now);
    w.survey.gps(earth.toEarth({eye.x + 0.3 * n(rng), eye.y, eye.z + 0.3 * n(rng)}), 3, 5, false, now);
    if (w.wantsPicture(now)) {
      CameraShot s;
      s.picture.width = 960; s.picture.height = 540;
      s.picture.y = f.y;
      s.picture.u.assign(480 * 270, 120); s.picture.v.assign(480 * 270, 135);
      s.lens = f.g;
      s.lens.px = nullptr;
      s.pose = f.pose;
      w.onPicture(std::move(s), DepthFrame(), now);
    }
    for (int k = 0; k < 8; k++) w.hidePeople(model);
    slow = std::max(slow, ms(t0));
    usleep(60000);
    now += 0.45;
  }
  ok("main thread stays quick", slow < 40, "worst %.0f ms", slow);
  size_t photos = w.survey.photos.size();
  w.finish();
  ok("nothing accepted while writing", !w.active() && !w.start(dir, 0, 0));
  std::string text;
  int waited = 0;
  bool done = false;
  size_t points = 0;
  while (!(done = w.finished()) && waited++ < 300) usleep(50000);
  points = w.survey.pointCount();
  ok("files finished in the background", done);
  ok("far points collected", points > 1500, "%.0f points", points);
  int files = 0, hidden = 0;
  for (auto& p : w.survey.photos) {
    files += access((std::string(dir) + "/photos/" + p.file).c_str(), R_OK) == 0;
    hidden += p.blurred;
  }
  ok("every photo on disk", photos >= 3 && files == int(w.survey.photos.size()), "%.0f photos", files);
  ok("people hidden in every photo", hidden == files);
  ok("map, points and report exist", access("/tmp/walk_run/walk.geojson", R_OK) == 0 && access("/tmp/walk_run/points.las", R_OK) == 0 && access("/tmp/walk_run/report.txt", R_OK) == 0);
  puts(fails ? "WALK RUN FAILED" : "WALK RUN PASSED");
  return fails != 0;
}
