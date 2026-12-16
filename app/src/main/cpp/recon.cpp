// SPDX-License-Identifier: Apache-2.0
#include "recon.h"
#include <algorithm>

uint64_t gridKey(V3 p, float size) {
  constexpr int kBias = 1 << 20;
  uint64_t x = uint64_t(int64_t(std::floor(p.x / size)) + kBias) & 0x1FFFFF;
  uint64_t y = uint64_t(int64_t(std::floor(p.y / size)) + kBias) & 0x1FFFFF;
  uint64_t z = uint64_t(int64_t(std::floor(p.z / size)) + kBias) & 0x1FFFFF;
  return x | (y << 21) | (z << 42);
}
V3 transform(const M4& m, V3 p) {
  float o[4];
  mulPoint(m, p, o);
  return {o[0], o[1], o[2]};
}

namespace {
constexpr size_t kTable = size_t(1) << 22;

uint64_t voxelKey(V3 p) { return gridKey(p, ReconMap::kVoxel); }
size_t hashKey(uint64_t k) {
  k ^= k >> 33; k *= 0xff51afd7ed558ccdULL;
  k ^= k >> 33; k *= 0xc4ceb9fe1a85ec53ULL;
  return size_t(k ^ (k >> 33)) & (kTable - 1);
}
// Low and high percentile of a list, ignoring stray points at both ends.
void extent(std::vector<float>& v, float* lo, float* hi) {
  size_t k = v.size() / 200;  // 0.5 %
  std::nth_element(v.begin(), v.begin() + k, v.end());
  *lo = v[k];
  std::nth_element(v.begin(), v.end() - 1 - k, v.end());
  *hi = v[v.size() - 1 - k];
}
// Direction in which a weighted set of points is thinnest (its plane normal).
// Power iteration on trace*I - C, whose largest eigenvector is C's smallest.
V3 smallestAxis(const std::vector<std::pair<V3, float>>& pts, V3 mean) {
  float xx = 0, yy = 0, zz = 0, xy = 0, xz = 0, yz = 0;
  for (auto& p : pts) {
    V3 q = p.first - mean;
    float w = p.second;
    xx += w * q.x * q.x; yy += w * q.y * q.y; zz += w * q.z * q.z;
    xy += w * q.x * q.y; xz += w * q.x * q.z; yz += w * q.y * q.z;
  }
  float tr = xx + yy + zz;
  V3 n = normalize({0.5f, 0.7f, 0.6f});
  for (int i = 0; i < 60; i++)
    n = normalize({(tr - xx) * n.x - xy * n.y - xz * n.z,
                   -xy * n.x + (tr - yy) * n.y - yz * n.z,
                   -xz * n.x - yz * n.y + (tr - zz) * n.z});
  return n;
}
}  // namespace

ReconMap::ReconMap() : table_(kTable, 0) { points_.reserve(1 << 16); }

void ReconMap::clear() {
  points_.clear();
  keys_.clear();
  dirty_.clear();
  cells_.clear();
  gone_.clear();
  std::fill(table_.begin(), table_.end(), 0u);
  pruneAt_ = 250000;
}

void ReconMap::addPoint(V3 p, float weight) {
  if (!std::isfinite(p.x + p.y + p.z)) return;
  uint64_t key = voxelKey(p);
  size_t h = hashKey(key);
  while (table_[h]) {
    uint32_t i = table_[h] - 1;
    if (keys_[i] == key) {
      MapPoint& q = points_[i];
      if (q.hits >= 64) return;  // settled: stop spending time on it
      q.hits += weight;
      float a = weight / q.hits;  // running mean inside the voxel
      q.x += (p.x - q.x) * a;
      q.y += (p.y - q.y) * a;
      q.z += (p.z - q.z) * a;
      dirty_[i / kBlock] = 1;
      return;
    }
    h = (h + 1) & (kTable - 1);
  }
  if (full()) return;
  points_.push_back({p.x, p.y, p.z, weight});
  keys_.push_back(key);
  table_[h] = uint32_t(points_.size());
  size_t block = (points_.size() - 1) / kBlock;
  if (block >= dirty_.size()) dirty_.resize(block + 1, 0);
  dirty_[block] = 1;
}

ReconMap::Seen ReconMap::integrate(const DepthFrame& f, const M4& pose) {
  Seen seen;
  if (points_.size() > pruneAt_) prune();
  V3 eye{pose.m[12], pose.m[13], pose.m[14]};
  for (int v = 1; v < f.height - 1; v++) {
    for (int u = 1; u < f.width - 1; u++) {
      int mm = f.mm(u, v);
      float z = mm * 0.001f;
      if (z < kMinRange || z > kMaxRange || f.confidence(u, v) < kMinConfidence) continue;
      // Skip pixels on a depth edge: they float between foreground and background.
      int limit = 30 + mm / 12;
      auto jump = [&](int n) { return n != 0 && std::abs(n - mm) > limit; };
      if (jump(f.mm(u - 1, v)) || jump(f.mm(u + 1, v)) ||
          jump(f.mm(u, v - 1)) || jump(f.mm(u, v + 1))) continue;
      // Pixel -> camera space -> world space.
      V3 p = transform(pose, {(u + 0.5f - f.cx) * z / f.fx, (f.cy - v - 0.5f) * z / f.fy, -z});
      bool behindPane = false;
      for (auto& q : panes) {
        float da = dot(eye - q.o, q.n), db = dot(p - q.o, q.n);
        if (da <= 0 || db > -0.06f) continue;
        V3 h = eye + (p - eye) * (da / (da - db)) - q.o;
        float x = dot(h, q.u);
        if (x > -0.05f && x < q.length + 0.05f && h.y > -0.05f && h.y < q.height + 0.05f) { behindPane = true; break; }
      }
      if (behindPane) continue;
      seen.valid++;
      // Depth noise lies along the line of sight, so look there for a finished surface.
      V3 ray = normalize(p - eye);
      float slack = 0.05f + 0.02f * z;
      if (known(p) || known(p + ray * slack) || known(p - ray * slack)) {
        seen.known++;
        continue;
      }
      addPoint(p, 1);
      // Near views are far more precise, so they finish a surface much sooner. A quick
      // look from across the room never blocks a better scan later.
      float w = 2 / z;
      cells_[gridKey(p, kCell)].quality += std::min(1.f, w * w);
    }
  }
  return seen;
}

bool ReconMap::known(V3 p) const {
  auto it = cells_.find(gridKey(p, kCell));
  return it != cells_.end() && it->second.quality >= kDone;
}
bool ReconMap::measured(V3 p, V3 n) const {
  for (float d : {0.f, 0.06f, -0.06f}) {
    auto it = cells_.find(gridKey(p + n * d, kCell));
    if (it != cells_.end() && it->second.quality > 12) return true;
  }
  return false;
}
bool ReconMap::near(V3 p) const {
  for (int i = 0; i < 27; i++) {
    V3 o{float(i % 3 - 1), float(i / 3 % 3 - 1), float(i / 9 - 1)};
    auto it = cells_.find(gridKey(p + o * kCell, kCell));
    if (it != cells_.end() && it->second.quality > 25) return true;
  }
  return false;
}

size_t ReconMap::removeVanished(const DepthFrame& f, const M4& pose, bool flush) {
  M4 view = rigidInverse(pose);
  constexpr int kBias = 1 << 20;
  for (auto& it : cells_) {
    uint64_t k = it.first;
    V3 c = transform(view, {(float(int(k & 0x1FFFFF) - kBias) + 0.5f) * kCell,
                            (float(int(k >> 21 & 0x1FFFFF) - kBias) + 0.5f) * kCell,
                            (float(int(k >> 42 & 0x1FFFFF) - kBias) + 0.5f) * kCell});
    float z = -c.z;
    if (z < 0.4f || z > 4) continue;
    int u = int(c.x / z * f.fx + f.cx), v = int(f.cy - c.y / z * f.fy);
    if (u < 2 || v < 2 || u >= f.width - 2 || v >= f.height - 2) continue;
    int through = 0, hit = 0;
    for (int y = v - 1; y <= v + 1; y++)
      for (int x = u - 1; x <= u + 1; x++) {
        if (f.confidence(x, y) < kMinConfidence) continue;
        float d = f.mm(x, y) * 0.001f;
        through += d > z * 1.05f + 0.12f;
        hit += std::fabs(d - z) < 0.07f + 0.03f * z;
      }
    if (hit) it.second.missing = 0;
    else if (through >= 7 && ++it.second.missing >= 6) gone_.push_back(k);
  }
  if (gone_.empty() || !flush) return 0;
  std::vector<uint64_t> gone;
  gone.swap(gone_);
  for (uint64_t k : gone) cells_.erase(k);
  std::sort(gone.begin(), gone.end());
  std::vector<uint8_t> drop(points_.size());
  size_t n = 0;
  for (size_t i = 0; i < points_.size(); i++) {
    V3 p{points_[i].x, points_[i].y, points_[i].z};
    drop[i] = std::binary_search(gone.begin(), gone.end(), gridKey(p, kCell));
    n += drop[i];
  }
  if (n) compact(drop);
  return n;
}

void ReconMap::absorb(const ReconMap& o, const M4& t) {
  for (auto& q : o.points_) {
    V3 p{q.x, q.y, q.z};
    if (q.hits < kMinHits) continue;
    bool done = o.known(p);
    V3 w = transform(t, p);
    if (known(w)) continue;  // this map already has that surface
    addPoint(w, q.hits);
    cells_[gridKey(w, kCell)].quality += 1;
    if (done) fresh_.push_back(w);
  }
  for (V3 w : fresh_) cells_[gridKey(w, kCell)].quality = kDone;
  fresh_.clear();
}

bool ReconMap::write(FILE* f) const {
  std::vector<MapPoint> keep;
  for (auto& p : points_) if (p.hits >= kMinHits) keep.push_back(p);
  uint32_t n[2] = {uint32_t(keep.size()), uint32_t(cells_.size())};
  fwrite(n, 4, 2, f);
  fwrite(keep.data(), sizeof(MapPoint), keep.size(), f);
  for (auto& c : cells_) {
    fwrite(&c.first, 8, 1, f);
    fwrite(&c.second.quality, 4, 1, f);
  }
  return !ferror(f);
}
bool ReconMap::read(FILE* f) {
  clear();
  uint32_t n[2];
  if (fread(n, 4, 2, f) != 2 || n[0] > kMaxPoints || n[1] > kMaxPoints) return false;
  std::vector<MapPoint> in(n[0]);
  if (fread(in.data(), sizeof(MapPoint), n[0], f) != n[0]) return false;
  for (auto& p : in) addPoint({p.x, p.y, p.z}, p.hits);
  for (uint32_t i = 0; i < n[1]; i++) {
    uint64_t k;
    float q;
    if (fread(&k, 8, 1, f) != 1 || fread(&q, 4, 1, f) != 1) return false;
    cells_[k].quality = q;
  }
  pruneAt_ = std::min(kMaxPoints - 20000, points_.size() + 250000);
  return true;
}

void ReconMap::prune() {
  // Real surfaces are seen again and again; noise is not. Drop the rarely seen points.
  std::vector<uint8_t> drop(points_.size());
  for (size_t i = 0; i < points_.size(); i++) drop[i] = points_[i].hits < kMinHits;
  compact(drop);
  pruneAt_ = std::min(kMaxPoints - 20000, points_.size() + 250000);
}

void ReconMap::compact(const std::vector<uint8_t>& drop) {
  size_t n = 0, first = points_.size();
  for (size_t i = 0; i < points_.size(); i++) {
    if (drop[i]) { first = std::min(first, i); continue; }
    points_[n] = points_[i];
    keys_[n++] = keys_[i];
  }
  points_.resize(n);
  keys_.resize(n);
  std::fill(table_.begin(), table_.end(), 0u);
  for (size_t i = 0; i < n; i++) {
    size_t h = hashKey(keys_[i]);
    while (table_[h]) h = (h + 1) & (kTable - 1);
    table_[h] = uint32_t(i + 1);
  }
  dirty_.resize(points_.size() / kBlock + 1, 1);
  std::fill(dirty_.begin() + std::min(dirty_.size(), first / kBlock), dirty_.end(), uint8_t(1));
}

bool ReconMap::pick(V3 o, V3 d, V3* out) const {
  // Collect points in a narrow cone, then find the first well-supported depth.
  constexpr float kCone = 0.015f, kBin = 0.05f;
  constexpr int kBins = 400;
  std::vector<float> weight(kBins + 2, 0.f);
  std::vector<std::pair<float, float>> hit;  // distance along the ray, weight
  for (auto& p : points_) {
    if (p.hits < kMinHits) continue;
    V3 r = V3{p.x, p.y, p.z} - o;
    float t = dot(r, d);
    if (t < 0.1f || t >= kBins * kBin) continue;
    if (length(r - d * t) > std::max(kCone * t, kVoxel)) continue;
    hit.push_back({t, p.hits});
    weight[int(t / kBin) + 1] += p.hits;
  }
  float most = 0;
  for (int i = 1; i <= kBins; i++) most = std::max(most, weight[i]);
  if (most <= 0) return false;
  int i = 1;
  while (weight[i] < most * 0.15f) i++;
  while (weight[i + 1] > weight[i]) i++;  // climb to the middle of that surface
  float mid = (i - 0.5f) * kBin, band = 0.06f + 0.015f * mid, sum = 0, w = 0;
  for (auto& h : hit)
    if (std::fabs(h.first - mid) < band) { sum += h.first * h.second; w += h.second; }
  V3 guess = o + d * (sum / w);

  // Fit a small plane around the guess and intersect the ray with it. This stays
  // accurate on surfaces seen at a shallow angle, such as a table top or the floor.
  std::vector<std::pair<V3, float>> patch;
  for (auto& p : points_) {
    V3 q{p.x, p.y, p.z};
    if (p.hits >= kMinHits && length(q - guess) < 0.15f) patch.push_back({q, p.hits});
  }
  V3 n{}, m = guess;
  float keep = 1;
  for (int pass = 0; pass < 6 && patch.size() >= 20; pass++) {
    float ws = 0;
    V3 sumP{};
    auto onPlane = [&](V3 q) { return pass == 0 || std::fabs(dot(q - m, n)) < keep; };
    std::vector<std::pair<V3, float>> in;
    for (auto& q : patch)
      if (onPlane(q.first)) { in.push_back(q); sumP = sumP + q.first * q.second; ws += q.second; }
    if (in.size() < 20) break;
    m = sumP * (1 / ws);
    n = smallestAxis(in, m);
    keep = std::max(0.02f, 0.06f - 0.01f * pass);
  }
  float facing = dot(n, d);
  if (std::fabs(facing) > 0.1f) {
    float t = dot(m - o, n) / facing;
    if (std::fabs(t - sum / w) < 0.3f) guess = o + d * t;
  }
  *out = guess;
  return true;
}

RoomBox ReconMap::estimateRoom() const {
  RoomBox r;
  std::vector<V3> s;
  size_t trusted = 0;
  for (auto& p : points_) trusted += p.hits >= kMinHits;
  if (trusted < 2000) return r;
  size_t step = trusted / 20000 + 1, n = 0;
  for (auto& p : points_)
    if (p.hits >= kMinHits && n++ % step == 0) s.push_back({p.x, p.y, p.z});

  // Ignore strays far from the bulk of the map, or they would blow up the box.
  auto median = [](std::vector<float>& v) {
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
  };
  std::vector<float> m[3], away;
  for (V3 p : s) { m[0].push_back(p.x); m[1].push_back(p.y); m[2].push_back(p.z); }
  V3 middle{median(m[0]), median(m[1]), median(m[2])};
  for (V3 p : s) away.push_back(length(p - middle));
  const float limit = std::max(8.f, 4 * median(away));
  s.erase(std::remove_if(s.begin(), s.end(), [&](V3 p) { return length(p - middle) > limit; }), s.end());

  std::vector<float> a, b;
  auto project = [&](float yaw, size_t stride, float e[4]) {
    float c = std::cos(yaw), q = std::sin(yaw);
    a.clear(); b.clear();
    for (size_t i = 0; i < s.size(); i += stride) {
      a.push_back(c * s[i].x + q * s[i].z);
      b.push_back(-q * s[i].x + c * s[i].z);
    }
    extent(a, &e[0], &e[1]);
    extent(b, &e[2], &e[3]);
    return (e[1] - e[0]) * (e[3] - e[2]);
  };
  // Walls line up with the box when its floor area is smallest.
  const float deg = float(M_PI) / 180;
  float e[4], bestYaw = 0, best = 1e9f;
  size_t coarse = s.size() / 4000 + 1;
  for (int i = 0; i < 45; i++) {
    float area = project(i * 2 * deg, coarse, e);
    if (area < best) { best = area; bestYaw = i * 2 * deg; }
  }
  best = 1e9f;
  float mid = bestYaw;
  for (int i = -4; i <= 4; i++) {
    float yaw = mid + i * 0.5f * deg, area = project(yaw, 1, e);
    if (area < best) { best = area; bestYaw = yaw; }
  }
  project(bestYaw, 1, e);
  float y[2];
  std::vector<float> ys;
  for (auto& p : s) ys.push_back(p.y);
  extent(ys, &y[0], &y[1]);

  // Noise gives walls some thickness, so move each side to the middle of its wall.
  float c = std::cos(bestYaw), q = std::sin(bestYaw);
  float* side[6] = {&e[0], &e[1], &e[2], &e[3], &y[0], &y[1]};
  float sum[6] = {}, w[6] = {};
  for (auto& p : points_) {
    if (p.hits < kMinHits) continue;
    float v[3] = {c * p.x + q * p.z, -q * p.x + c * p.z, p.y};
    for (int i = 0; i < 6; i++)
      if (std::fabs(v[i / 2] - *side[i]) < 0.15f) { sum[i] += v[i / 2] * p.hits; w[i] += p.hits; }
  }
  for (int i = 0; i < 6; i++)
    if (w[i] > 0) *side[i] = sum[i] / w[i];
  r.minY = y[0];
  r.maxY = y[1];

  for (int i = 0; i < 8; i++) {
    float x = e[i & 1], z = e[2 + (i >> 2 & 1)];
    r.corner[i] = {c * x - q * z, (i & 2) ? r.maxY : r.minY, q * x + c * z};
  }
  r.centre = (r.corner[0] + r.corner[7]) * 0.5f;
  r.length = e[1] - e[0];
  r.width = e[3] - e[2];
  r.height = r.maxY - r.minY;
  r.valid = true;
  return r;
}

bool ReconMap::writePly(FILE* f, float scale) const {
  size_t n = 0;
  float lo = 1e9f, hi = -1e9f;
  for (auto& p : points_)
    if (p.hits >= kMinHits) { n++; lo = std::min(lo, p.y); hi = std::max(hi, p.y); }
  fprintf(f, "ply\nformat binary_little_endian 1.0\ncomment units metres, Y up\n"
             "element vertex %zu\nproperty float x\nproperty float y\nproperty float z\n"
             "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n", n);
  for (auto& p : points_) {
    if (p.hits < kMinHits) continue;
    float t = (p.y - lo) / std::max(hi - lo, 0.01f);
    auto ch = [](float v) { return uint8_t(255 * std::min(1.f, std::max(0.f, v))); };
    uint8_t rgb[3] = {ch(1.5f - std::fabs(4 * t - 3)), ch(1.5f - std::fabs(4 * t - 2)),
                      ch(1.5f - std::fabs(4 * t - 1))};
    float xyz[3] = {p.x * scale, p.y * scale, p.z * scale};
    fwrite(xyz, 4, 3, f);
    fwrite(rgb, 1, 3, f);
  }
  return fflush(f) == 0 && !ferror(f);
}

float centreDistance(const DepthFrame& f) {
  std::vector<int> v;
  int cu = f.width / 2, cv = f.height / 2;
  for (int y = std::max(0, cv - 3); y <= std::min(f.height - 1, cv + 3); y++)
    for (int x = std::max(0, cu - 3); x <= std::min(f.width - 1, cu + 3); x++)
      if (f.mm(x, y) > 0 && f.confidence(x, y) >= ReconMap::kMinConfidence / 2)
        v.push_back(f.mm(x, y));
  if (v.size() < 5) return 0;
  std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
  return v[v.size() / 2] * 0.001f;
}

float facingWall(const DepthFrame& f) {
  std::vector<std::pair<V3, float>> pts, in;
  for (int v = f.height / 5; v < f.height * 4 / 5; v += 3)
    for (int u = f.width / 5; u < f.width * 4 / 5; u += 3) {
      float z = f.mm(u, v) * 0.001f;
      if (z <= 0 || f.confidence(u, v) < ReconMap::kMinConfidence) continue;
      pts.push_back({{(u + 0.5f - f.cx) * z / f.fx, (f.cy - v - 0.5f) * z / f.fy, -z}, 1.f});
    }
  if (pts.size() < 60) return 0;
  in = pts;
  V3 n{}, m{};
  for (int pass = 0; pass < 4; pass++) {
    m = V3{};
    for (auto& p : in) m = m + p.first;
    m = m * (1.f / in.size());
    n = smallestAxis(in, m);
    in.clear();
    for (auto& p : pts)
      if (std::fabs(dot(p.first - m, n)) < 0.03f - 0.03f * m.z) in.push_back(p);
    if (in.size() < pts.size() * 0.75f) return 0;  // not one flat surface
  }
  return std::fabs(n.z) > 0.985f ? std::fabs(dot(m, n)) : 0;
}
