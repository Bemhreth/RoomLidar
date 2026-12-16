// SPDX-License-Identifier: Apache-2.0
#include "survey.h"
#include <sys/stat.h>
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <ctime>

namespace {
constexpr size_t kTable = size_t(1) << 22, kMax = 2000000;
const char* kKeys[kTags] = {"speed_bump", "pothole", "road_width", "crossing", "junction", "traffic_light", "traffic_sign",
                            "street_light", "drain", "barrier", "bus_stop", "sidewalk", "entrance", "shop", "other", "known_point"};
const char* kSurface[] = {"unknown", "asphalt", "cobblestone", "concrete", "gravel", "dirt", "under_construction"};

std::string quoted(const std::string& s) {
  std::string o = "\"";
  for (unsigned char c : s) {
    if (c == '"' || c == '\\') { o += '\\'; o += char(c); }
    else if (c < 32) o += ' ';
    else o += char(c);
  }
  return o + "\"";
}
std::string stamp(double unixTime) {
  time_t t = time_t(unixTime);
  tm g{};
  gmtime_r(&t, &g);
  char b[32];
  strftime(b, sizeof b, "%Y-%m-%dT%H:%M:%SZ", &g);
  return b;
}
// Write to a temporary name first, so a crash never leaves half a file.
struct Out {
  std::string path;
  FILE* f;
  explicit Out(const std::string& p) : path(p), f(fopen((p + ".tmp").c_str(), "wb")) {}
  bool done() {
    if (!f) return false;
    bool ok = !ferror(f);
    ok = fclose(f) == 0 && ok;
    return ok && rename((path + ".tmp").c_str(), path.c_str()) == 0;
  }
};
}  // namespace

const char* tagKey(int k) { return k >= 0 && k < kTags ? kKeys[k] : "other"; }
bool tagHasName(int k) { return k == tSign || k == tEntrance || k == tShop || k == tOther; }

void Survey::begin(const std::string& folder, double unixTime, double now) {
  *this = Survey();
  folder_ = folder;
  startUnix_ = unixTime;
  startSteady_ = now;
  table_.assign(kTable, 0);
  surfaces.push_back({0, 0});
}

int Survey::pose(const M4& m, double now) {
  V3 eye{m.m[12], m.m[13], m.m[14]};
  auto& n = track.nodes;
  if (!broken_ && !trail_.empty() && now - trail_.back().first < 0.5 && length(eye - trail_.back().second) > 1.5f)
    broken_ = true;  // nobody moves that fast: tracking jumped
  if (broken_ || n.empty()) {
    Track::Node a{};
    a.at = eye;
    a.segment = n.empty() ? 0 : n.back().segment + 1;
    a.time = now;
    a.walked = n.empty() ? 0 : n.back().walked;
    if (!n.empty()) { a.p = n.back().p; a.yaw = n.back().yaw; }
    n.push_back(a);
    ground_.push_back(eye.y - 1.4f);
    broken_ = false;
    newSegment = true;
    east_ = V3{};
    trail_.clear();
  } else if (length(eye - n.back().at) > 1.5f) {
    Track::Node a{};
    const Track::Node b = n.back();
    a.at = eye; a.segment = b.segment; a.time = now;
    V3 d = eye - b.at;
    a.walked = b.walked + std::hypot(d.x, d.z);
    a.p = track.toEarth(node(), eye);
    a.yaw = b.yaw;
    n.push_back(a);
    ground_.push_back(ground_.back() + d.y * 0.5f);
  }
  eye_ = eye;
  trail_.push_back({now, eye});
  while (trail_.size() > 2 && now - trail_.front().first > 4) trail_.pop_front();
  if (now >= nextSolve_) solve(now);
  return node();
}

void Survey::gps(LatLon at, float h, float v, bool external, double when) {
  if (!active() || track.nodes.empty() || trail_.empty() || !(h > 0) || h > 25) return;
  lastError_ = h;
  externalGps_ = external;
  if (!frame.valid()) frame.set(at);
  // Where was the phone at that moment?
  if (when < trail_.front().first - 0.3 || when > trail_.back().first + 1) return;
  V3 q = trail_.back().second;
  for (size_t i = 1; i < trail_.size(); i++)
    if (trail_[i].first >= when) {
      double a = trail_[i - 1].first, b = trail_[i].first, k = b > a ? std::max(0.0, (when - a) / (b - a)) : 0;
      q = trail_[i - 1].second + (trail_[i].second - trail_[i - 1].second) * float(k);
      break;
    }
  // Standing still adds nothing new, so one reading per half metre or ten seconds is enough.
  if (!track.fixes.empty() && when - lastFix_ < 10 && track.fixes.back().node == node() &&
      !track.fixes.back().known && length(track.fixes.back().at - q) < 0.5f && h >= track.fixes.back().h * 0.8f) return;
  lastFix_ = when;
  track.fixes.push_back({node(), q, frame.toLocal(at), std::max(0.01f, h), v > 0 ? std::max(0.015f, v) : 2 * h, false});
}

void Survey::north(V3 east) {
  if (!active() || track.nodes.empty() || length(east) < 0.3f) return;
  bool first = length(east_) == 0;
  east_ = first ? east : east_ + (east - east_) * 0.05f;
  float yaw = std::atan2(east_.z, east_.x);
  int s = track.nodes.back().segment;
  for (auto& n : track.norths) if (n.segment == s) { n.yaw = yaw; return; }
  track.norths.push_back({s, yaw});
}

bool Survey::add(V3 p, int nd, const uint8_t rgb[3], float error, bool sure) {
  if (nd < 0 || !std::isfinite(p.x + p.y + p.z)) return false;
  // Finer cells for exact points, coarser ones for distant, rougher points. Segments must not
  // share cells, because their coordinates are unrelated.
  float cell = error < 0.06f ? 0.05f : error < 0.2f ? 0.12f : 0.25f;
  uint64_t key = gridKey(p, cell) * 4 + (cell < 0.1f ? 0 : cell < 0.2f ? 1 : 2) + uint64_t(track.nodes[size_t(nd)].segment) * 0x9E3779B97F4A7C15ULL;
  uint64_t h = key * 0xff51afd7ed558ccdULL;
  size_t at = size_t(h ^ (h >> 33)) & (kTable - 1);
  while (table_[at]) {
    uint32_t i = table_[at] - 1;
    if (keys_[i] == key) {
      Point& q = points_[i];
      if (q.hits == 255) return false;
      bool was = q.hits >= 2;
      q.hits = uint8_t(std::min(255, q.hits + (sure ? 2 : 1)));
      if (error < q.error) { q.off = p - track.nodes[size_t(nd)].at; q.node = nd; q.error = error; memcpy(q.rgb, rgb, 3); }
      if (!was) { trusted_++; fresh.push_back(p); }
      return !was;
    }
    at = (at + 1) & (kTable - 1);
  }
  if (points_.size() >= kMax) return false;
  Point q{p - track.nodes[size_t(nd)].at, nd, error, {rgb[0], rgb[1], rgb[2]}, uint8_t(sure ? 2 : 1)};
  points_.push_back(q);
  keys_.push_back(key);
  table_[at] = uint32_t(points_.size());
  if (sure) { trusted_++; fresh.push_back(p); }
  return sure;
}

void Survey::depth(const DepthFrame& f, const FarFrame* c, const M4& pose) {
  int nd = node();
  if (nd < 0) return;
  M4 toC{};
  if (c) toC = rigidInverse(c->pose);
  std::vector<float> low;
  for (int v = 1; v < f.height - 1; v += 2)
    for (int u = 1; u < f.width - 1; u += 2) {
      int mm = f.mm(u, v);
      float z = mm * 0.001f;
      if (z < 0.4f || z > 8 || f.confidence(u, v) < ReconMap::kMinConfidence) continue;
      int limit = 30 + mm / 12;
      auto jump = [&](int n) { return n != 0 && std::abs(n - mm) > limit; };
      if (jump(f.mm(u - 1, v)) || jump(f.mm(u + 1, v)) || jump(f.mm(u, v - 1)) || jump(f.mm(u, v + 1))) continue;
      V3 p = transform(pose, {(u + 0.5f - f.cx) * z / f.fx, (f.cy - v - 0.5f) * z / f.fy, -z});
      V3 d = p - eye_;
      if (d.y < -0.8f && d.y > -2.4f && d.x * d.x + d.z * d.z < 16) low.push_back(p.y);
      uint8_t rgb[3] = {150, 150, 150};
      if (c) {
        V3 q = transform(toC, p);
        if (q.z < -0.2f) {
          int x = int(c->g.cx - q.x / q.z * c->g.fx), y = int(c->g.cy + q.y / q.z * c->g.fy);
          if (x >= 0 && y >= 0 && x < c->g.width && y < c->g.height) pixelColour(*c, x, y, rgb);
        }
      }
      add(p, nd, rgb, 0.01f + 0.006f * z * z, false);
    }
  if (low.size() > 80) {  // the ground is the lowest level surface around the feet
    std::nth_element(low.begin(), low.begin() + long(low.size() / 4), low.end());
    float g = low[low.size() / 4];
    ground_.back() += (g - ground_.back()) * 0.3f;
  }
}

// ---------------------------------------------------------------- loops
void Survey::view(std::vector<Feature> f, const M4& pose) {
  if (node() < 0 || f.size() < 40) return;
  V3 eye{pose.m[12], pose.m[13], pose.m[14]}, dir{-pose.m[8], -pose.m[9], -pose.m[10]};
  bool known = false;
  for (size_t i = views_.size(); i-- > 0 && node() - views_[i].node < 4;)
    known |= track.nodes[size_t(views_[i].node)].segment == track.nodes.back().segment &&
             length(views_[i].k.eye - eye) < 2 && dot(views_[i].k.dir, dir) > 0.9f;
  if (!known && views_.size() < 6000) {
    View v;
    v.node = node();
    v.k.eye = eye; v.k.dir = dir;
    v.k.f = f;
    views_.push_back(std::move(v));
  }
  if (look_.active) return;
  look_.active = true;
  look_.f = std::move(f);
  look_.next = 0;
  look_.node = node();
  look_.eye = eye;
  look_.best = 0;
}

bool Survey::search() {
  if (!look_.active) return false;
  const auto& now = track.nodes[size_t(look_.node)];
  const bool here = track.located(look_.node);
  const float reach = 10 + 3 * std::min(30.f, track.error(look_.node));
  for (int budget = 6; budget > 0 && look_.next < views_.size(); look_.next++) {
    const View& v = views_[look_.next];
    const auto& then = track.nodes[size_t(v.node)];
    if (then.segment == now.segment && now.walked - then.walked < 25) continue;
    if (here && track.located(v.node) && std::hypot(then.p.x - now.p.x, then.p.z - now.p.z) > reach) continue;
    int m = countMatches(look_.f, v.k);
    budget--;
    if (m > look_.best) { look_.best = m; look_.at = look_.next; }
  }
  if (look_.next < views_.size()) return false;
  look_.active = false;
  if (look_.best < 14) return false;
  M4 t;
  const View& v = views_[look_.at];
  if (matchView(look_.f, v.k, &t) < 16) return false;
  // One good loop per place is enough.
  for (auto& l : track.loops) if (std::abs(l.b - look_.node) < 3 && std::abs(l.a - v.node) < 3) return false;
  track.loops.push_back({v.node, look_.node, look_.eye, transform(t, look_.eye), std::atan2(t.m[8], t.m[0])});
  nextSolve_ = 0;
  return true;
}

void Survey::solve(double now) {
  nextSolve_ = now + 15;
  if (track.fixes.size() == solvedFixes_ && track.loops.size() == solvedLoops_) return;
  solvedFixes_ = track.fixes.size();
  solvedLoops_ = track.loops.size();
  track.solve();
}

V3 Survey::toSession(D3 p) const {
  const auto& n = track.nodes.back();
  double x = p.x - n.p.x, z = p.z - n.p.z, c = std::cos(n.yaw), s = std::sin(n.yaw);
  return {n.at.x + float(c * x - s * z), n.at.y + float(p.y - n.p.y), n.at.z + float(s * x + c * z)};
}

// ---------------------------------------------------------------- tags
bool Survey::hitGround(V3 eye, V3 dir, V3* p, float* error) const {
  if (ground_.empty() || dir.y > -0.03f) return false;
  float t = (ground_.back() - eye.y) / dir.y;
  if (t <= 0 || t > 35) return false;
  *p = eye + dir * t;
  // Half a degree of tilt, and ground that is not quite level.
  float flat = std::hypot(p->x - eye.x, p->z - eye.z);
  *error = 0.05f + flat * flat * 0.009f / std::max(0.5f, eye.y - ground_.back()) + 0.02f * flat;
  return true;
}

int Survey::tag(int kind, V3 at, float error, double now) {
  if (node() < 0 || kind < 0 || kind >= kTags) return -1;
  if (kind == tWidth && !first_) { first_ = true; firstPoint_ = at; return -1; }
  Tag t{kind, node(), kind == tWidth ? firstPoint_ : at, at, error, now, ""};
  first_ = false;
  tags.push_back(t);
  return int(tags.size()) - 1;
}

void Survey::knownPoint(int i, LatLon g, bool hasHeight, bool use) {
  if (i < 0 || size_t(i) >= tags.size() || std::fabs(g.lat) > 90 || std::fabs(g.lon) > 180) return;
  Tag& t = tags[size_t(i)];
  if (!frame.valid()) frame.set(g);
  if (!hasHeight) g.alt = frame.toEarth(track.toEarth(t.node, t.at)).alt;
  t.truth = frame.toLocal(g);
  t.check = !use;
  if (use) {
    t.fix = int(track.fixes.size());
    track.fixes.push_back({t.node, t.at, t.truth, std::max(0.02f, t.error), hasHeight ? 0.05f : 20.f, true});
    nextSolve_ = 0;
  }
}

void Survey::undoTag() {
  if (first_) { first_ = false; return; }
  for (size_t i = tags.size(); i-- > 0;)
    if (!tags[i].gone) {
      tags[i].gone = true;
      if (tags[i].fix >= 0) {  // an entered known point no longer counts
        int f = tags[i].fix;
        track.fixes.erase(track.fixes.begin() + f);
        for (auto& t : tags) if (t.fix > f) t.fix--;
        tags[i].fix = -1;
        solvedFixes_ = 0;
        nextSolve_ = 0;
      }
      return;
    }
}

void Survey::surface(int kind) {
  if (node() < 0) return;
  const auto& n = track.nodes.back();
  float w = n.walked + std::hypot(eye_.x - n.at.x, eye_.z - n.at.z);
  if (!surfaces.empty() && w - surfaces.back().walked < 1) surfaces.back().kind = kind;
  else surfaces.push_back({w, kind});
}

// ---------------------------------------------------------------- files
PhotoInfo Survey::photoInfo(const Photo& p) const {
  PhotoInfo i;
  i.orientation = p.orientation;
  i.unixTime = startUnix_ + p.time - startSteady_;
  i.located = frame.valid() && track.located(p.node);
  if (!i.located) return i;
  i.at = frame.toEarth(track.toEarth(p.node, p.at));
  i.error = track.error(p.node);
  // p.heading is the direction in the session, measured like the earth angle below.
  double h = p.heading + track.nodes[size_t(p.node)].yaw;
  double x = std::cos(h), z = -std::sin(h);
  i.heading = std::fmod(std::atan2(x, -z) * 180 / M_PI + 360, 360);
  return i;
}

const char* Survey::source() const {
  int known = 0, exact = 0;
  for (auto& f : track.fixes) { known += f.known; exact += !f.known && f.h < 0.1f; }
  return known ? exact ? "rtk+known_points" : "gps+known_points" : exact > 10 ? "rtk" : "gps";
}

bool Survey::writeMap() const {
  Out o(folder_ + "/walk.geojson");
  if (!o.f) return false;
  fprintf(o.f, "{\"type\":\"FeatureCollection\",\"features\":[");
  bool comma = false;
  auto next = [&] { fputs(comma ? ",\n" : "\n", o.f); comma = true; };
  auto at = [&](int nd, V3 q) {
    LatLon g = frame.toEarth(track.toEarth(nd, q));
    char b[96];
    snprintf(b, sizeof b, "[%.8f,%.8f,%.2f]", g.lon, g.lat, g.alt);
    return std::string(b);
  };
  // The walked line, split where the surface changes or tracking was interrupted.
  const auto& n = track.nodes;
  size_t i = 0;
  while (i + 1 < n.size()) {
    int kind = 0;
    float end = 1e9f;
    for (size_t k = 0; k < surfaces.size(); k++)
      if (surfaces[k].walked <= n[i].walked + 0.75f) { kind = surfaces[k].kind; end = k + 1 < surfaces.size() ? surfaces[k + 1].walked : 1e9f; }
    size_t j = i;
    while (j + 1 < n.size() && n[j + 1].segment == n[i].segment && (j == i || n[j].walked < end - 0.75f)) j++;
    if (j > i && track.located(int(i))) {
      double len = 0, err = 0, rise = n[j].p.y - n[i].p.y;
      for (size_t k = i; k < j; k++) { len += std::hypot(n[k + 1].p.x - n[k].p.x, n[k + 1].p.z - n[k].p.z); err += track.error(int(k)) / double(j - i); }
      next();
      fprintf(o.f, "{\"type\":\"Feature\",\"properties\":{\"kind\":\"path\",\"surface\":\"%s\",\"length_m\":%.1f,\"slope_percent\":%.1f,"
                   "\"accuracy_m\":%.2f,\"start\":\"%s\",\"source\":\"%s\"},\"geometry\":{\"type\":\"LineString\",\"coordinates\":[",
              kSurface[std::min(6, std::max(0, kind))], len, len > 5 ? rise / len * 100 : 0, err,
              stamp(startUnix_ + n[i].time - startSteady_).c_str(), source());
      // On the ground, not at the height the phone was carried.
      for (size_t k = i; k <= j; k++) fprintf(o.f, "%s%s", k == i ? "" : ",", at(int(k), {n[k].at.x, ground_[k], n[k].at.z}).c_str());
      fprintf(o.f, "]}}");
    }
    i = j > i ? j : i + 1;
  }
  for (auto& t : tags) {
    if (t.gone || !track.located(t.node)) continue;
    const double err = std::hypot(double(track.error(t.node)), double(t.error));
    next();
    fprintf(o.f, "{\"type\":\"Feature\",\"properties\":{\"kind\":\"%s\",\"accuracy_m\":%.2f,\"time\":\"%s\",\"source\":\"%s\"",
            tagKey(t.kind), err, stamp(startUnix_ + t.time - startSteady_).c_str(), source());
    if (!t.name.empty()) fprintf(o.f, ",\"name\":%s", quoted(t.name).c_str());
    if (t.kind == tWidth) fprintf(o.f, ",\"width_m\":%.2f,\"width_accuracy_m\":%.2f", length(t.at2 - t.at), 1.4 * t.error);
    const Photo* near = nullptr;  // the photo taken closest to this moment
    for (auto& p : photos) if (!near || std::fabs(p.time - t.time) < std::fabs(near->time - t.time)) near = &p;
    if (near && std::fabs(near->time - t.time) < 15) fprintf(o.f, ",\"photo\":\"photos/%s\"", near->file.c_str());
    if (t.kind == tWidth)
      fprintf(o.f, "},\"geometry\":{\"type\":\"LineString\",\"coordinates\":[%s,%s]}}", at(t.node, t.at).c_str(), at(t.node, t.at2).c_str());
    else
      fprintf(o.f, "},\"geometry\":{\"type\":\"Point\",\"coordinates\":%s}}", at(t.node, t.at).c_str());
  }
  fprintf(o.f, "\n]}\n");
  return o.done();
}

bool Survey::writePhotos() const {
  Out o(folder_ + "/photos.csv");
  if (!o.f) return false;
  fprintf(o.f, "file,time,latitude,longitude,altitude_ellipsoid_m,accuracy_m,heading_deg,pitch_deg,people_and_vehicles_hidden,fx,fy,cx,cy,"
             "r11,r12,r13,tx,r21,r22,r23,ty,r31,r32,r33,tz\n");
  for (auto& p : photos) {
    PhotoInfo i = photoInfo(p);
    fprintf(o.f, "photos/%s,%s,", p.file.c_str(), stamp(i.unixTime).c_str());
    if (i.located) fprintf(o.f, "%.8f,%.8f,%.2f,%.2f,%.1f", i.at.lat, i.at.lon, i.at.alt, i.error, i.heading);
    else fprintf(o.f, ",,,,");
    fprintf(o.f, ",%.1f,%s,%.2f,%.2f,%.2f,%.2f", p.pitch * 57.29578f, p.blurred ? "yes" : "no", p.lens[0], p.lens[1], p.lens[2], p.lens[3]);
    for (int r = 0; r < 3; r++) fprintf(o.f, ",%.6f,%.6f,%.6f,%.4f", p.pose.m[r], p.pose.m[4 + r], p.pose.m[8 + r], p.pose.m[12 + r]);
    fprintf(o.f, "\n");
    // Put the corrected position into the picture itself.
    std::string path = folder_ + "/photos/" + p.file;
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) continue;
    std::vector<uint8_t> d;
    uint8_t buf[65536];
    for (size_t n; (n = fread(buf, 1, sizeof buf, f)) > 0;) d.insert(d.end(), buf, buf + n);
    fclose(f);
    if (d.size() < 64 || d[2] != 0xFF || d[3] != 0xE1) continue;
    size_t old = size_t(d[4] << 8 | d[5]);
    auto tag = exifBlock(i);
    Out w(path);
    if (!w.f) continue;
    uint8_t head[6] = {0xFF, 0xD8, 0xFF, 0xE1, uint8_t((tag.size() + 2) >> 8), uint8_t(tag.size() + 2)};
    fwrite(head, 1, 6, w.f);
    fwrite(tag.data(), 1, tag.size(), w.f);
    fwrite(&d[4 + old], 1, d.size() - 4 - old, w.f);
    w.done();
  }
  return o.done();
}

bool Survey::writeLas() const {
  if (!frame.valid()) return true;
  std::vector<uint8_t> located(track.nodes.size());
  for (size_t i = 0; i < located.size(); i++)
    located[i] = i && track.nodes[i].segment == track.nodes[i - 1].segment ? located[i - 1] : track.located(int(i));
  LatLon mid = frame.toEarth({0, 0, 0});
  const int zone = utmZone(mid.lon);
  double ox, oy;
  toUtm(mid, zone, &ox, &oy);
  ox = std::floor(ox / 1000) * 1000;
  oy = std::floor(oy / 1000) * 1000;
  Out o(folder_ + "/points.las");
  if (!o.f) return false;
#pragma pack(push, 1)
  struct Head {
    char sig[4] = {'L', 'A', 'S', 'F'};
    uint16_t source = 0, encoding = 0;
    uint8_t guid[16] = {}, major = 1, minor = 2;
    char system[32] = "Phone camera", software[32] = "Room Lidar";
    uint16_t day = 1, year = 1970, size = 227;
    uint32_t data = 227 + 54 + 32, records = 1;
    uint8_t format = 2;
    uint16_t length = 26;
    uint32_t count = 0, returns[5] = {};
    double scale[3] = {0.001, 0.001, 0.001}, offset[3] = {}, box[6] = {};
  } h;
  struct Vlr { uint16_t reserved = 0; char user[16] = "LASF_Projection"; uint16_t id = 34735, size = 32; char text[32] = "GeoKeys"; } vlr;
  struct P { int32_t x, y, z; uint16_t intensity; uint8_t flags, cls; int8_t angle; uint8_t user; uint16_t src, r, g, b; };
#pragma pack(pop)
  static_assert(sizeof(Head) == 227 && sizeof(Vlr) == 54 && sizeof(P) == 26, "LAS layout");
  time_t t = time_t(startUnix_);
  tm g{};
  gmtime_r(&t, &g);
  h.day = uint16_t(g.tm_yday + 1);
  h.year = uint16_t(g.tm_year + 1900);
  h.offset[0] = ox; h.offset[1] = oy;
  // The header is packed, so its numbers are not aligned: count in a normal array.
  double box[6] = {-1e30, 1e30, -1e30, 1e30, -1e30, 1e30};
  // Coordinate system: WGS84, UTM zone, metres.
  const uint16_t keys[16] = {1, 1, 0, 3, 1024, 0, 1, 1, 3072, 0, 1, uint16_t((mid.lat < 0 ? 32700 : 32600) + zone), 3076, 0, 1, 9001};
  fwrite(&h, sizeof h, 1, o.f);
  fwrite(&vlr, sizeof vlr, 1, o.f);
  fwrite(keys, 2, 16, o.f);
  for (auto& q : points_) {
    if (q.hits < 2 || !located[size_t(q.node)]) continue;
    const V3 s = track.nodes[size_t(q.node)].at + q.off;
    LatLon e = frame.toEarth(track.toEarth(q.node, s));
    double c[3] = {0, 0, e.alt};
    toUtm(e, zone, &c[0], &c[1]);
    P p{};
    p.x = int32_t(std::lround((c[0] - ox) * 1000)); p.y = int32_t(std::lround((c[1] - oy) * 1000)); p.z = int32_t(std::lround(c[2] * 1000));
    p.intensity = uint16_t((q.rgb[0] * 77 + q.rgb[1] * 150 + q.rgb[2] * 29) & 0xFFFF);
    p.flags = 0x09;
    p.cls = std::fabs(s.y - ground_[size_t(q.node)]) < 0.12f && q.error < 0.2f ? 2 : 1;  // ground or other
    p.user = uint8_t(std::min(255.f, q.error * 100));                                       // error in cm
    p.r = uint16_t(q.rgb[0] * 257); p.g = uint16_t(q.rgb[1] * 257); p.b = uint16_t(q.rgb[2] * 257);
    fwrite(&p, sizeof p, 1, o.f);
    h.count++;
    for (int i = 0; i < 3; i++) { box[2 * i] = std::max(box[2 * i], c[i]); box[2 * i + 1] = std::min(box[2 * i + 1], c[i]); }
  }
  if (h.count) memcpy(h.box, box, sizeof box);
  h.returns[0] = h.count;
  fseek(o.f, 0, SEEK_SET);
  fwrite(&h, sizeof h, 1, o.f);
  return o.done();
}

bool Survey::writeReport() const {
  Out o(folder_ + "/report.txt");
  if (!o.f || track.nodes.empty()) return false;
  int gps = 0, exact = 0, used = 0, kept = 0;
  for (auto& f : track.fixes) { if (f.known) used++; else if (f.h < 0.1f) exact++; else gps++; }
  for (auto& t : tags) kept += !t.gone;
  double mean = 0, worst = 0;
  int n = 0;
  for (size_t i = 0; i < track.nodes.size(); i++)
    if (track.located(int(i))) { double e = track.error(int(i)); mean += e; worst = std::max(worst, e); n++; }
  fprintf(o.f, "Walk of %s\n\nDistance: %.0f m in %d part(s)\nPhotos: %zu\nTags: %d\n3D points: %zu\n\n", stamp(startUnix_).c_str(),
          track.nodes.back().walked, track.nodes.back().segment + 1, photos.size(), kept, trusted_);
  fprintf(o.f, "Phone GPS readings: %d\nReadings better than 10 cm (RTK): %d\nLoops closed: %zu\nKnown points used: %d\n", gps, exact, track.loops.size(), used);
  if (n) fprintf(o.f, "Expected position error: %.2f m on average, %.2f m at worst\n", mean / n, worst);
  else fprintf(o.f, "This walk has no position on the map: no usable GPS reading was received.\n");
  fprintf(o.f, "\nMeasured checks against known points:\n");
  int checks = 0;
  for (auto& t : tags) {
    if (t.gone || t.kind != tKnown) continue;
    double off = -1;
    if (t.check && track.located(t.node)) { D3 p = track.toEarth(t.node, t.at); off = std::hypot(p.x - t.truth.x, p.z - t.truth.z); }
    else if (t.fix >= 0) off = track.checkError(size_t(t.fix));
    if (off < 0 || off > 1e6) continue;
    fprintf(o.f, "  %s %s: %.2f m off\n", t.name.empty() ? "point" : t.name.c_str(), t.check ? "(check only)" : "(if it had not been used)", off);
    checks++;
  }
  if (!checks) fprintf(o.f, "  none. Expected errors are estimates; only known points show the real error.\n");
  fprintf(o.f, "\nHeights are above the WGS84 ellipsoid, not above sea level.\nPoints: WGS84 / UTM zone %d%s (EPSG:%d). 'user data' holds each point's range error in cm.\n",
          frame.valid() ? utmZone(frame.toEarth({0, 0, 0}).lon) : 0, frame.valid() && frame.toEarth({0, 0, 0}).lat < 0 ? "S" : "N",
          frame.valid() ? (frame.toEarth({0, 0, 0}).lat < 0 ? 32700 : 32600) + utmZone(frame.toEarth({0, 0, 0}).lon) : 0);
  return o.done();
}

bool Survey::write(bool points) const {
  if (!active() || track.nodes.empty()) return false;
  bool ok = true;
  if (frame.valid()) ok = writeMap();
  if (points) { ok = writeLas() && ok; ok = writePhotos() && ok; ok = writeReport() && ok; }
  return ok;
}

std::string Survey::summary() const {
  char t[200];
  std::string s;
  if (track.nodes.empty()) return "Starting the walk: move slowly";
  int kept = 0, known = 0;
  for (auto& g : tags) kept += !g.gone;
  for (auto& f : track.fixes) known += f.known;
  snprintf(t, sizeof t, "Walked %.0f m, %zu photos, %d tags, %zuk points", track.nodes.back().walked, photos.size(), kept, trusted_ / 1000);
  s = t;
  if (track.fixes.empty()) s += "\nWaiting for GPS: stay under open sky";
  else if (track.located(node())) {
    snprintf(t, sizeof t, "\nMap position +-%.2f m (%s now +-%.2f m%s)", track.error(node()), externalGps_ ? "receiver" : "phone GPS", lastError_,
             known ? ", known points used" : "");
    s += t;
  } else s += "\nThis part has no position yet";
  if (!track.loops.empty()) { snprintf(t, sizeof t, "\n%zu loop%s closed", track.loops.size(), track.loops.size() == 1 ? "" : "s"); s += t; }
  else if (track.nodes.back().walked > 150) s += "\nTip: finish where you started, looking the same way";
  if (surfaces.back().kind) { s += "\nSurface: "; s += kSurface[std::min(6, surfaces.back().kind)]; }
  return s;
}
