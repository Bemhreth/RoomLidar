// SPDX-License-Identifier: Apache-2.0
#include "walk.h"
#include <algorithm>
#include <cstdio>

Walk::~Walk() {
  if (!thread_.joinable()) return;
  { std::lock_guard<std::mutex> l(lock_); quit_ = true; }
  wake_.notify_all();
  thread_.join();
}

void Walk::work(std::function<void()> job) {
  if (!thread_.joinable()) thread_ = std::thread(&Walk::run, this);
  { std::lock_guard<std::mutex> l(lock_); jobs_.push_back(std::move(job)); }
  wake_.notify_all();
}
void Walk::run() {
  std::unique_lock<std::mutex> l(lock_);
  for (;;) {
    wake_.wait(l, [&] { return quit_ || !jobs_.empty(); });
    if (jobs_.empty()) return;  // only when quitting: photos are finished first
    auto job = std::move(jobs_.front());
    jobs_.pop_front();
    running_ = 1;
    l.unlock();
    job();
    l.lock();
    running_ = 0;
    wake_.notify_all();
  }
}

bool Walk::start(const std::string& folder, double unixTime, double now) {
  if (finishing_) return false;
  survey.begin(folder, unixTime, now);
  last_.clear();
  pending_.clear();
  photoCount_ = 0;
  anyPhoto_ = photoWanted_ = false;
  nextPicture_ = nextLook_ = 0;
  nextSave_ = now + 60;
  return true;
}

void Walk::finish() {
  if (!active()) return;
  // Photos still waiting for the object model are dropped rather than saved with faces.
  for (auto& p : pending_) {
    auto& v = survey.photos;
    v.erase(std::remove_if(v.begin(), v.end(), [&](Survey::Photo& q) { return q.file == p.info.file; }), v.end());
  }
  pending_.clear();
  // From here on only the background thread touches the survey. Photos queued earlier are
  // written first, because jobs run in order.
  finishing_ = true;
  work([this] {
    survey.track.solve();
    survey.write(true);
    written_ = true;
  });
}

bool Walk::finished() {
  if (!written_) return false;
  written_ = false;
  survey.end();
  { std::lock_guard<std::mutex> l(lock_); found_.clear(); }
  finishing_ = false;
  return true;
}

void Walk::onPose(const M4& pose, double now) {
  pose_ = pose;
  survey.pose(pose, now);
  survey.search();
  std::vector<Found> found;
  { std::lock_guard<std::mutex> l(lock_); found.swap(found_); }
  for (auto& f : found) {
    if (size_t(f.node) >= survey.track.nodes.size()) continue;
    for (auto& p : f.points) {
      uint8_t rgb[3] = {p.r, p.gr, p.b};
      survey.add(p.p, f.node, rgb, p.error, true);
    }
  }
  if (now >= nextSave_) {  // so little is lost if the phone switches off
    nextSave_ = now + 60;
    survey.write(false);
  }
}

void Walk::onDepth(const DepthFrame& f, const M4& pose) {
  const FarFrame* colour = last_.empty() ? nullptr : last_.back().get();
  survey.depth(f, colour, pose);
}

void Walk::onPicture(CameraShot&& s, const DepthFrame& depth, double now) {
  const bool hot = heat_ >= 2, veryHot = heat_ >= 3;
  nextPicture_ = now + (hot ? 1.0 : 0.4);
  const int node = survey.node();
  if (node < 0) return;
  const V3 eye{s.pose.m[12], s.pose.m[13], s.pose.m[14]}, dir{-s.pose.m[8], -s.pose.m[9], -s.pose.m[10]};
  const int W = s.picture.width, H = s.picture.height;

  // A smaller copy for measuring: about 960 pixels wide.
  const int k = W > 1300 ? 2 : 1;
  auto f = std::make_shared<FarFrame>();
  f->pose = s.pose;
  f->node = node;
  f->g = s.lens;
  f->g.width = W / k / 2 * 2; f->g.height = H / k / 2 * 2; f->g.stride = f->g.width;
  f->g.fx /= k; f->g.fy /= k; f->g.cx /= k; f->g.cy /= k;
  f->y.resize(size_t(f->g.width) * f->g.height);
  for (int y = 0; y < f->g.height; y++)
    for (int x = 0; x < f->g.width; x++) {
      const uint8_t* p = &s.picture.y[size_t(y * k) * W + x * k];
      f->y[size_t(y) * f->g.width + x] = k == 1 ? *p : uint8_t((p[0] + p[1] + p[W] + p[W + 1] + 2) / 4);
    }
  const int cw = f->g.width / 2, ch = f->g.height / 2;
  f->u.resize(size_t(cw) * ch);
  f->v.resize(size_t(cw) * ch);
  for (int y = 0; y < ch; y++)
    for (int x = 0; x < cw; x++) {
      size_t q = size_t(y * k) * (W / 2) + x * k;
      f->u[size_t(y) * cw + x] = s.picture.u[q];
      f->v[size_t(y) * cw + x] = s.picture.v[q];
    }
  f->g.px = f->y.data();

  // Places seen before correct the path.
  if (now >= nextLook_ && depth.depth && length(eye - lastView_) > 0.4f) {
    nextLook_ = now + (hot ? 4 : 1.2);
    lastView_ = eye;
    survey.view(findFeatures(f->g, depth, s.pose, 8), s.pose);
  }

  // Keep pictures about 0.7 m apart and compare those 1 to 6 m apart.
  if (last_.empty() || length(V3{last_.back()->pose.m[12], last_.back()->pose.m[13], last_.back()->pose.m[14]} - eye) > 0.7f) {
    last_.push_back(f);
    while (last_.size() > 9) last_.pop_front();
    static const float kWanted = 3;
    std::shared_ptr<FarFrame> far, mid;
    float best = 0;
    for (auto& o : last_) {
      if (o == f) continue;
      float side = sideways(f->pose, o->pose), same = f->pose.m[8] * o->pose.m[8] + f->pose.m[9] * o->pose.m[9] + f->pose.m[10] * o->pose.m[10];
      float score = same < 0.9f || side < 0.8f ? 0 : side < kWanted ? side : kWanted * kWanted / side;
      if (score > best) { best = score; far = o; }
    }
    if (far) {
      float half = sideways(f->pose, far->pose) / 2, near = 1e9f;
      for (auto& o : last_)
        if (o != f && o != far) {
          float d = std::fabs(sideways(f->pose, o->pose) - half);
          if (d < near) { near = d; mid = o; }
        }
      if (near > half * 0.7f) mid.reset();
    }
    bool idle;
    { std::lock_guard<std::mutex> l(lock_); idle = jobs_.size() < 2; }
    if (far && mid && idle && !veryHot)
      work([this, f, far, mid] {
        float base = sideways(f->pose, far->pose);
        Found r;
        r.node = f->node;
        r.points = measureFar(*f, *far, *mid, std::max(2.5f, base * 1.5f), 60);
        std::lock_guard<std::mutex> l(lock_);
        found_.push_back(std::move(r));
      });
  }

  // A photo every 4 m, or after turning 35 degrees while moving.
  bool due = !anyPhoto_ || length(eye - lastPhoto_) > (hot ? 8.f : 4.f) ||
             (dot(dir, lastPhotoDir_) < 0.82f && length(eye - lastPhoto_) > 1 && now - lastPhotoAt_ > 1.5);
  if ((due && !veryHot) || photoWanted_) {
    if (pending_.size() >= 3) return;  // the model is behind; try again shortly
    photoWanted_ = false;
    anyPhoto_ = true;
    lastPhoto_ = eye;
    lastPhotoDir_ = dir;
    lastPhotoAt_ = now;
    Pending p;
    char name[32];
    snprintf(name, sizeof name, "%05d.jpg", ++photoCount_);
    float ux = s.pose.m[1], uy = -s.pose.m[5];  // picture direction that points up
    int turn = std::fabs(ux) > std::fabs(uy) ? (ux < 0 ? 6 : 8) : (uy < 0 ? 1 : 3);
    p.info = {name, node, eye, std::atan2(-dir.z, dir.x), std::asin(std::min(1.f, std::max(-1.f, dir.y))), now, turn, false, {s.lens.fx, s.lens.fy, s.lens.cx, s.lens.cy}, s.pose};
    p.lens = s.lens;
    p.lens.width = W; p.lens.height = H;
    p.pose = s.pose;
    p.since = now;
    p.picture = std::move(s.picture);
    survey.photo(p.info);
    pending_.push_back(std::move(p));
  }
}

void Walk::hidePeople(Detector& d) {
  if (pending_.empty()) return;
  Pending& p = pending_.front();
  static const float kStrip[3][2] = {{0, 0.5f}, {0.25f, 0.75f}, {0.5f, 1}};
  auto send = [&] {
    if (!d.ready()) return;
    ColourImage c;
    c.width = p.picture.width; c.height = p.picture.height;
    c.y = p.picture.y.data(); c.u = p.picture.u.data(); c.v = p.picture.v.data();
    c.yStride = c.width; c.uvStride = c.width / 2; c.uvStep = 1;
    d.submit(c, p.lens, p.pose, kStrip[p.strip][0], kStrip[p.strip][1]);
    p.sent = !d.ready();
  };
  bool checked = false, skip = !d.loaded();
  if (!skip && !p.sent) {
    send();
    // Looking straight down the model cannot run, and there is nobody to hide either.
    if (!p.sent && d.ready()) { skip = true; checked = true; }
  }
  if (p.sent) {
    std::vector<Detection> found;
    GrayImage g;
    M4 pose;
    if (!d.poll(&found, &g, &pose)) return;
    p.sent = false;
    for (auto& q : found) {
      if (q.label != lPerson && q.label != lVehicle) continue;
      int x0 = int(q.x0), y0 = int(q.y0), x1 = int(q.x1), y1 = int(q.y1), w = x1 - x0, h = y1 - y0;
      if (q.label == lPerson) {
        // The head is the top third, in the direction that points up in the picture.
        if (p.info.orientation == 6) x1 = x0 + w * 2 / 5;
        else if (p.info.orientation == 8) x0 = x1 - w * 2 / 5;
        else if (p.info.orientation == 1) y1 = y0 + h * 2 / 5;
        else y0 = y1 - h * 2 / 5;
      }
      pixelate(&p.picture, x0 - 8, y0 - 8, x1 + 8, y1 + 8);
    }
    if (++p.strip < 3) return;
    checked = true;
  } else if (!skip) {
    return;
  }
  p.info.blurred = checked;
  for (auto& q : survey.photos) if (q.file == p.info.file) q.blurred = checked;
  auto picture = std::make_shared<Yuv>(std::move(p.picture));
  PhotoInfo info = survey.photoInfo(p.info);
  std::string path = survey.folder() + "/photos/" + p.info.file;
  pending_.pop_front();
  work([picture, info, path] {
    auto jpg = encodeJpeg(*picture, info, 88);
    if (FILE* f = fopen(path.c_str(), "wb")) {
      fwrite(jpg.data(), 1, jpg.size(), f);
      fclose(f);
    }
  });
}
