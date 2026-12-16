// SPDX-License-Identifier: Apache-2.0
#include "places.h"
#include <algorithm>
#include <random>

// ---------------------------------------------------------------- view recognition
namespace {
struct Pattern {  // 256 fixed pairs of sample positions inside a unit patch
  float v[256][4];
  Pattern() {
    std::minstd_rand rng(12345);
    auto g = [&] {  // roughly Gaussian, clipped to the patch
      float s = 0;
      for (int i = 0; i < 4; i++) s += float(rng() % 10000) / 10000 - 0.5f;
      return std::min(1.f, std::max(-1.f, s * 0.9f));
    };
    for (auto& p : v) for (float& x : p) x = g();
  }
};

float depthAt(const DepthFrame& d, float x, float y) {
  int u = int(x * d.fx + d.cx), v = int(y * d.fy + d.cy), s[9], n = 0;
  if (u < 1 || v < 1 || u >= d.width - 1 || v >= d.height - 1) return 0;
  for (int j = v - 1; j <= v + 1; j++)
    for (int i = u - 1; i <= u + 1; i++)
      if (d.mm(i, j) > 0 && d.confidence(i, j) >= ReconMap::kMinConfidence) s[n++] = d.mm(i, j);
  if (n < 5) return 0;
  std::sort(s, s + n);
  // On a depth edge the 3D position is unreliable.
  if (s[n - 1] - s[0] > 60 + s[n / 2] / 8) return 0;
  return s[n / 2] * 0.001f;
}
int distance(const Feature& a, const Feature& b) {
  int n = 0;
  for (int i = 0; i < 4; i++) n += __builtin_popcountll(a.d[i] ^ b.d[i]);
  return n;
}
std::vector<std::pair<int, int>> pairUp(const std::vector<Feature>& q, const Keyframe& k) {
  std::vector<std::pair<int, int>> m;
  for (size_t i = 0; i < q.size(); i++) {
    int best = 999, second = 999, at = -1;
    for (size_t j = 0; j < k.f.size(); j++) {
      int d = distance(q[i], k.f[j]);
      if (d < best) { second = best; best = d; at = int(j); }
      else if (d < second) second = d;
    }
    if (best < 64 && best < second * 0.85f) m.push_back({int(i), at});
  }
  return m;
}
}  // namespace

std::vector<Feature> findFeatures(const GrayImage& g, const DepthFrame& depth, const M4& pose, float farthest) {
  static const Pattern pattern;
  std::vector<Feature> out;
  const int W = g.width, H = g.height;
  // Image direction of "up", so patches are always compared upright.
  float ux = pose.m[1], uy = -pose.m[5], ul = std::sqrt(ux * ux + uy * uy);
  if (ul < 0.35f || W < 64 || H < 64) return out;  // looking straight up or down
  ux /= ul; uy /= ul;

  std::vector<uint32_t> sum(size_t(W + 1) * (H + 1));  // integral image: fast box averages
  for (int y = 0; y < H; y++) {
    uint32_t row = 0;
    for (int x = 0; x < W; x++) {
      row += g.px[y * g.stride + x];
      sum[(y + 1) * (W + 1) + x + 1] = sum[y * (W + 1) + x + 1] + row;
    }
  }
  auto box = [&](int x, int y, int r) {
    int x0 = std::max(0, x - r), x1 = std::min(W, x + r + 1);
    int y0 = std::max(0, y - r), y1 = std::min(H, y + r + 1);
    if (x1 <= x0 || y1 <= y0) return 0.f;
    return float(sum[y1 * (W + 1) + x1] - sum[y0 * (W + 1) + x1] - sum[y1 * (W + 1) + x0] +
                 sum[y0 * (W + 1) + x0]) / ((x1 - x0) * (y1 - y0));
  };

  // FAST corners on a half-size picture, best few per tile so they spread out.
  const int w = W / 2, h = H / 2;
  std::vector<uint8_t> s(size_t(w) * h);
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++) {
      const uint8_t* a = g.px + 2 * y * g.stride + 2 * x;
      s[y * w + x] = uint8_t((a[0] + a[1] + a[g.stride] + a[g.stride + 1] + 2) / 4);
    }
  static const int ring[16][2] = {{0, -3}, {1, -3}, {2, -2}, {3, -1}, {3, 0}, {3, 1}, {2, 2}, {1, 3},
                                  {0, 3}, {-1, 3}, {-2, 2}, {-3, 1}, {-3, 0}, {-3, -1}, {-2, -2}, {-1, -3}};
  struct Corner { int x, y, score; };
  const int tile = 20, tw = w / tile + 1, th = h / tile + 1;
  std::vector<std::vector<Corner>> tiles(size_t(tw) * th);
  for (int y = 4; y < h - 4; y++)
    for (int x = 4; x < w - 4; x++) {
      int c = s[y * w + x], bright = 0, dark = 0, score = 0, runB = 0, runD = 0;
      const int t = 14;
      int n = s[(y - 3) * w + x], so = s[(y + 3) * w + x], e = s[y * w + x + 3], we = s[y * w + x - 3];
      int hi = (n > c + t) + (so > c + t) + (e > c + t) + (we > c + t);
      int lo = (n < c - t) + (so < c - t) + (e < c - t) + (we < c - t);
      if (hi < 2 && lo < 2) continue;
      for (int i = 0; i < 25; i++) {
        int d = s[(y + ring[i & 15][1]) * w + x + ring[i & 15][0]] - c;
        runB = d > t ? runB + 1 : 0;
        runD = d < -t ? runD + 1 : 0;
        bright = std::max(bright, runB);
        dark = std::max(dark, runD);
        if (i < 16) score += std::abs(d);
      }
      if (std::max(bright, dark) < 9) continue;
      auto& v = tiles[size_t(y / tile) * tw + x / tile];
      bool merged = false;
      for (auto& o : v)
        if (std::abs(o.x - x) < 5 && std::abs(o.y - y) < 5) {
          if (score > o.score) o = {x, y, score};
          merged = true;
          break;
        }
      if (!merged) v.push_back({x, y, score});
    }
  for (auto& v : tiles) {
    std::sort(v.begin(), v.end(), [](const Corner& a, const Corner& b) { return a.score > b.score; });
    if (v.size() > 2) v.resize(2);
    for (auto& c : v) {
      int X = c.x * 2, Y = c.y * 2;
      float rx = (X + 0.5f - g.cx) / g.fx, ry = (Y + 0.5f - g.cy) / g.fy;
      float z = depthAt(depth, rx, ry);
      if (z < 0.3f || z > farthest) continue;
      // A patch covers about 30 cm of the real surface, whatever the distance.
      float r = std::min(60.f, std::max(10.f, g.fx * 0.15f / z));
      int soft = std::max(1, int(r / 9));
      Feature f{};
      for (int i = 0; i < 256; i++) {
        const float* q = pattern.v[i];
        auto at = [&](float a, float b) {
          return box(int(X + r * (-uy * a - ux * b)), int(Y + r * (ux * a - uy * b)), soft);
        };
        if (at(q[0], q[1]) < at(q[2], q[3])) f.d[i >> 6] |= uint64_t(1) << (i & 63);
      }
      f.p = transform(pose, {rx * z, -ry * z, -z});
      out.push_back(f);
    }
  }
  if (out.size() > 250) {  // keep an even spread
    std::vector<Feature> t;
    for (size_t i = 0; i < 250; i++) t.push_back(out[i * out.size() / 250]);
    out.swap(t);
  }
  return out;
}

int countMatches(const std::vector<Feature>& q, const Keyframe& k) { return int(pairUp(q, k).size()); }

int matchView(const std::vector<Feature>& q, const Keyframe& k, M4* out) {
  auto m = pairUp(q, k);
  if (m.size() < 10) return 0;
  std::minstd_rand rng(1);
  auto near = [](V3 a, V3 b, float tol) { return length(a - b) < tol; };
  auto make = [](float c, float s, V3 from, V3 to) {
    M4 t{{c, 0, -s, 0, 0, 1, 0, 0, s, 0, c, 0, 0, 0, 0, 1}};
    V3 r = transform(t, from);
    t.m[12] = to.x - r.x; t.m[13] = to.y - r.y; t.m[14] = to.z - r.z;
    return t;
  };
  int best = 0;
  M4 bestT{};
  for (int it = 0; it < 400; it++) {
    auto &i = m[rng() % m.size()], &j = m[rng() % m.size()];
    V3 a = q[j.first].p - q[i.first].p, b = k.f[j.second].p - k.f[i.second].p;
    float la = std::hypot(a.x, a.z), lb = std::hypot(b.x, b.z);
    if (la < 0.4f || std::fabs(la - lb) > 0.15f || std::fabs(a.y - b.y) > 0.12f) continue;
    // Rotation about Y that turns a into b.
    float c = (a.x * b.x + a.z * b.z) / (la * lb), s = (a.z * b.x - a.x * b.z) / (la * lb);
    float l = std::hypot(c, s);
    M4 t = make(c / l, s / l, (q[i.first].p + q[j.first].p) * 0.5f, (k.f[i.second].p + k.f[j.second].p) * 0.5f);
    int n = 0;
    for (auto& x : m) n += near(transform(t, q[x.first].p), k.f[x.second].p, 0.12f);
    if (n > best) { best = n; bestT = t; }
  }
  if (best < 10) return 0;
  for (int pass = 0; pass < 4; pass++) {  // least-squares refinement on the inliers
    V3 ca{}, cb{};
    std::vector<std::pair<V3, V3>> in;
    for (auto& x : m)
      if (near(transform(bestT, q[x.first].p), k.f[x.second].p, 0.10f)) {
        in.push_back({q[x.first].p, k.f[x.second].p});
        ca = ca + in.back().first;
        cb = cb + in.back().second;
      }
    best = int(in.size());
    if (best < 10) return 0;
    ca = ca * (1.f / best);
    cb = cb * (1.f / best);
    float c = 0, s = 0, spread = 0;
    for (auto& x : in) {
      V3 a = x.first - ca, b = x.second - cb;
      c += a.x * b.x + a.z * b.z;
      s += a.z * b.x - a.x * b.z;
      spread += dot(a, a);
    }
    if (spread / best < 0.06f) return 0;  // all on one small thing, such as a logo
    float l = std::hypot(c, s);
    bestT = make(c / l, s / l, ca, cb);
  }
  *out = bestT;
  return best;
}

// ---------------------------------------------------------------- rooms and objects
void Box::toLocal(V3 p, float* a, float* b) const {
  float c = std::cos(yaw), s = std::sin(yaw);
  *a = c * p.x + s * p.z;
  *b = -s * p.x + c * p.z;
}
bool Box::contains(V3 p, float m) const {
  float a, b;
  toLocal(p, &a, &b);
  return a > a0 - m && a < a1 + m && b > b0 - m && b < b1 + m && p.y > y0 - m && p.y < y1 + m;
}
V3 Box::corner(int i, float mix) const {
  auto pick = [&](float lo, float hi, bool up) { return mix > 0 ? lo + (hi - lo) * mix : (up ? hi : lo); };
  float a = pick(a0, a1, i & 1), b = pick(b0, b1, i & 4), y = pick(y0, y1, i & 2);
  float c = std::cos(yaw), s = std::sin(yaw);
  return {c * a - s * b, y, s * a + c * b};
}

bool findRoom(const ReconMap& map, V3 at, Room* out) {
  std::vector<V3> near;
  for (auto& p : map.points()) {
    if (p.hits < ReconMap::kMinHits) continue;
    V3 d = V3{p.x, p.y, p.z} - at;
    if (std::fabs(d.y) < 2.6f && d.x * d.x + d.z * d.z < 64) near.push_back(d);
  }
  if (near.size() < 3000) return false;
  // Floor and ceiling are the strongest level surfaces below and above the phone.
  int level[104] = {};
  for (auto& p : near) level[int((p.y + 2.6f) / 0.05f)]++;
  auto strongest = [&](float lo, float hi, int* count) {
    int bi = -1;
    *count = 0;
    for (int i = int((lo + 2.6f) / 0.05f); i + 1 < int((hi + 2.6f) / 0.05f); i++)
      if (level[i] + level[i + 1] > *count) { *count = level[i] + level[i + 1]; bi = i; }
    return (bi + 1) * 0.05f - 2.6f;
  };
  int nf, nc;
  float floor = strongest(-2.3f, -0.6f, &nf), ceil = strongest(0.5f, 2.6f, &nc);
  if (nf < 400) return false;
  bool hasCeil = nc > nf / 4 && nc > 400;
  if (!hasCeil) ceil = floor + 2.6f;
  auto refineY = [&](float y) {
    float s = 0; int n = 0;
    for (auto& p : near) if (std::fabs(p.y - y) < 0.08f) { s += p.y; n++; }
    return n ? s / n : y;
  };
  floor = refineY(floor);
  if (hasCeil) ceil = refineY(ceil);

  std::vector<V3> wall;
  for (auto& p : near)
    if (p.y > floor + 1.0f && p.y < ceil - 0.15f) wall.push_back(p);
  if (wall.size() < 800) return false;

  // Wall direction: points pile up in the fewest, tallest bins when axes match the walls.
  auto sharp = [&](float yaw, size_t stride) {
    float c = std::cos(yaw), s = std::sin(yaw);
    std::vector<int> h(2 * 340, 0);
    for (size_t i = 0; i < wall.size(); i += stride) {
      int a = int((c * wall[i].x + s * wall[i].z) / 0.05f + 170), b = int((-s * wall[i].x + c * wall[i].z) / 0.05f + 170);
      if (a >= 0 && a < 340) h[a]++;
      if (b >= 0 && b < 340) h[340 + b]++;
    }
    double t = 0;
    for (int v : h) t += double(v) * v;
    return t;
  };
  const float deg = float(M_PI) / 180;
  double best = -1;
  float yaw = 0;
  for (int i = 0; i < 45; i++) {
    double v = sharp(i * 2 * deg, wall.size() / 4000 + 1);
    if (v > best) { best = v; yaw = i * 2 * deg; }
  }
  float mid = yaw;
  best = -1;
  for (int i = -4; i <= 4; i++) {
    double v = sharp(mid + i * 0.5f * deg, wall.size() / 20000 + 1);
    if (v > best) { best = v; yaw = mid + i * 0.5f * deg; }
  }

  // From the phone outwards, the first long vertical surface on each side is its wall.
  // Look above door height first: walls continue there, doors and furniture do not.
  float c = std::cos(yaw), s = std::sin(yaw), side[4];
  for (int k = 0; k < 4; k++) {
    float found = 0;
    for (float from : {floor + 2.1f, floor + 1.0f}) {
      constexpr int kBins = 160, kAlong = 25;  // 5 cm deep, 10 cm along the wall
      std::vector<uint32_t> mask(kBins + 1, 0);
      std::vector<int> count(kBins + 1, 0);
      auto split = [&](V3 p, float* out_, float* along) {
        float a = c * p.x + s * p.z, b = -s * p.x + c * p.z;
        *out_ = k == 0 ? -a : k == 1 ? a : k == 2 ? -b : b;
        *along = k < 2 ? b : a;
      };
      float o, l;
      for (auto& p : wall) {
        if (p.y < from) continue;
        split(p, &o, &l);
        int bin = int(o / 0.05f), cell = int(std::floor((l + 1.25f) / 0.1f));
        if (o < 0.25f || bin >= kBins || cell < 0 || cell >= kAlong) continue;
        mask[bin] |= 1u << cell;
        count[bin]++;
      }
      for (int b = 0; b < kBins && found == 0; b++) {
        if (__builtin_popcount(mask[b] | mask[b + 1]) < 14) continue;
        while (b + 1 < kBins && count[b + 1] > count[b]) b++;
        float sum = 0; int n = 0;
        for (auto& p : wall) {
          split(p, &o, &l);
          if (p.y >= from && std::fabs(l) < 1.25f && std::fabs(o - (b + 0.5f) * 0.05f) < 0.1f) { sum += o; n++; }
        }
        found = sum / n;
      }
      if (found > 0) break;
    }
    if (found == 0) return false;
    side[k] = found;
  }
  Box& x = out->box;
  x.yaw = yaw;
  float a, b;
  x.toLocal(at, &a, &b);
  x.a0 = a - side[0]; x.a1 = a + side[1];
  x.b0 = b - side[2]; x.b1 = b + side[3];
  x.y0 = at.y + floor; x.y1 = at.y + ceil;
  out->ceiling = hasCeil;
  return x.length() > 0.8f && x.width() > 0.8f;
}

std::vector<Box> findItems(const ReconMap& map, const Room& room) {
  const Box& r = room.box;
  const float cell = 0.1f;
  int na = int(r.length() / cell) + 1, nb = int(r.width() / cell) + 1, ny = int(r.height() / cell) + 1;
  std::vector<Box> out;
  if (na > 300 || nb > 300 || ny > 60) return out;
  auto index = [&](int a, int b, int y) { return (size_t(y) * nb + b) * na + a; };
  std::vector<std::vector<V3>> grid(size_t(na) * nb * ny);
  for (auto& p : map.points()) {
    if (p.hits < ReconMap::kMinHits) continue;
    float a, b;
    r.toLocal({p.x, p.y, p.z}, &a, &b);
    if (a < r.a0 + 0.12f || a > r.a1 - 0.12f || b < r.b0 + 0.12f || b > r.b1 - 0.12f ||
        p.y < r.y0 + 0.12f || p.y > r.y1 - 0.2f) continue;
    grid[index(int((a - r.a0) / cell), int((b - r.b0) / cell), int((p.y - r.y0) / cell))].push_back({a, p.y, b});
  }
  std::vector<uint8_t> done(grid.size(), 0);
  for (size_t i = 0; i < grid.size(); i++) {  // flood-fill touching cells
    if (done[i] || grid[i].size() < 3) continue;
    std::vector<size_t> todo{i};
    std::vector<float> va, vb, vy;
    int cells = 0;
    done[i] = 1;
    while (!todo.empty()) {
      size_t k = todo.back();
      todo.pop_back();
      cells++;
      for (auto& p : grid[k]) { va.push_back(p.x); vy.push_back(p.y); vb.push_back(p.z); }
      int a = int(k % na), b = int(k / na % nb), y = int(k / na / nb);
      for (int d = 0; d < 27; d++) {
        int A = a + d % 3 - 1, B = b + d / 3 % 3 - 1, Y = y + d / 9 - 1;
        if (A < 0 || B < 0 || Y < 0 || A >= na || B >= nb || Y >= ny) continue;
        size_t n = index(A, B, Y);
        if (!done[n] && grid[n].size() >= 3) { done[n] = 1; todo.push_back(n); }
      }
    }
    if (cells < 12 || va.size() < 150) continue;
    Box x;
    x.yaw = r.yaw;
    auto range = [](std::vector<float>& v, float* lo, float* hi) {
      std::sort(v.begin(), v.end());
      *lo = v[v.size() / 100];
      *hi = v[v.size() - 1 - v.size() / 100];
    };
    range(va, &x.a0, &x.a1);
    range(vb, &x.b0, &x.b1);
    range(vy, &x.y0, &x.y1);
    // Something thin lying against a wall is part of the wall.
    if ((x.length() < 0.15f && std::min(x.a0 - r.a0, r.a1 - x.a1) < 0.25f) ||
        (x.width() < 0.15f && std::min(x.b0 - r.b0, r.b1 - x.b1) < 0.25f)) continue;
    if (x.y0 < r.y0 + 0.3f) x.y0 = r.y0;  // stands on the floor
    if (std::max(x.length(), std::max(x.width(), x.height())) >= 0.25f) out.push_back(x);
  }
  return out;
}
