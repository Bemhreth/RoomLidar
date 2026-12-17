// SPDX-License-Identifier: Apache-2.0
#include "fusion.h"
#include <algorithm>
#include <cmath>

namespace {
int down(float v) { return int(std::floor(v)); }
int floorDiv(int a, int b) { return a >= 0 ? a / b : -((-a + b - 1) / b); }
constexpr int kSpan = 32;  // voxels along one side of a mesh piece
}  // namespace

CleanDepth cleanDepth(const DepthFrame& f, const DepthFrame& soft, const M4& pose, const std::vector<ReconMap::Pane>& panes) {
  CleanDepth c;
  c.width = f.width; c.height = f.height;
  c.fx = f.fx; c.fy = f.fy; c.cx = f.cx; c.cy = f.cy;
  const size_t n = size_t(f.width) * f.height;
  c.z.assign(n, 0); c.weight.assign(n, 0); c.slant.assign(n, 0); c.guess.assign(n, 0);
  std::vector<float> raw(n, 0);
  for (int v = 0; v < f.height; v++)
    for (int u = 0; u < f.width; u++) {
      float z = f.mm(u, v) * 0.001f;
      if (z > ReconMap::kMinRange && z < 5 && f.confidence(u, v) >= ReconMap::kMinConfidence) raw[size_t(v) * f.width + u] = z;
    }
  // Median of the neighbours: removes speckles, keeps edges.
  for (int v = 1; v + 1 < f.height; v++)
    for (int u = 1; u + 1 < f.width; u++) {
      size_t k = size_t(v) * f.width + u;
      if (raw[k] == 0) continue;
      float s[9];
      int m = 0;
      for (int j = -1; j <= 1; j++) for (int i = -1; i <= 1; i++) { float z = raw[k + j * f.width + i]; if (z > 0) s[m++] = z; }
      if (m < 5) continue;
      std::sort(s, s + m);
      // A wide spread means a depth edge: pixels there float between front and back.
      if (s[m - 1] - s[0] > 0.05f + 0.09f * s[m / 2]) continue;
      c.z[k] = s[m / 2];
      c.weight[k] = 1;
    }
  if (soft.depth) {
    const float kx = float(soft.width) / f.width, ky = float(soft.height) / f.height;
    for (int v = 2; v + 2 < f.height; v++)
      for (int u = 2; u + 2 < f.width; u++) {
        size_t k = size_t(v) * f.width + u;
        if (c.z[k] > 0 || raw[k] > 0) continue;
        int x = int((u + 0.5f) * kx), y = int((v + 0.5f) * ky);
        if (x < 1 || y < 1 || x >= soft.width - 1 || y >= soft.height - 1) continue;
        int z = soft.mm(x, y);
        if (z < 300 || z > 3500) continue;
        int limit = 30 + z / 25;
        if (std::abs(soft.mm(x - 1, y) - z) > limit || std::abs(soft.mm(x + 1, y) - z) > limit ||
            std::abs(soft.mm(x, y - 1) - z) > limit || std::abs(soft.mm(x, y + 1) - z) > limit) continue;
        c.z[k] = z * 0.001f;
        c.weight[k] = 0.12f;
        c.guess[k] = 1;
      }
  }
  const V3 eye{pose.m[12], pose.m[13], pose.m[14]};
  auto point = [&](int u, int v, float z) { return V3{(u + 0.5f - c.cx) / c.fx * z, (c.cy - v - 0.5f) / c.fy * z, -z}; };
  for (int v = 0; v < c.height; v++)
    for (int u = 0; u < c.width; u++) {
      size_t k = size_t(v) * c.width + u;
      if (c.z[k] == 0) continue;
      if (!panes.empty()) {
        V3 p = transform(pose, point(u, v, c.z[k]));
        bool through = false;
        for (auto& q : panes) {
          float da = dot(eye - q.o, q.n), db = dot(p - q.o, q.n);
          if (da <= 0 || db > -0.06f) continue;
          V3 h = eye + (p - eye) * (da / (da - db)) - q.o;
          float x = dot(h, q.u);
          if (x > -0.05f && x < q.length + 0.05f && h.y > -0.05f && h.y < q.height + 0.05f) { through = true; break; }
        }
        if (through) { c.weight[k] = 0; continue; }
      }
      // Surface direction from pixels a little apart, which is steadier than direct neighbours.
      const int s = 3;
      V3 a{}, b{};
      bool got = false;
      if (u >= s && v >= s && u + s < c.width && v + s < c.height) {
        float l = c.z[k - s], r = c.z[k + s], t = c.z[k - size_t(s) * c.width], d = c.z[k + size_t(s) * c.width], lim = 0.3f + 0.1f * c.z[k];
        if (l > 0 && r > 0 && t > 0 && d > 0 && std::fabs(l - r) < lim && std::fabs(t - d) < lim) {
          a = point(u + s, v, r) - point(u - s, v, l);
          b = point(u, v - s, t) - point(u, v + s, d);
          got = true;
        }
      }
      float cosine = 0.6f;
      if (got) { V3 nrm = normalize(cross(a, b)); cosine = std::fabs(dot(nrm, normalize(point(u, v, 1)))); }
      c.slant[k] = std::max(0.15f, cosine);
      float z = std::max(0.8f, c.z[k]);
      c.weight[k] *= c.slant[k] * std::min(1.f, 2.2f / (z * z));  // depth errors grow with distance squared
    }
  for (size_t k = 0; k < n; k++) if (c.weight[k] == 0) c.z[k] = 0;
  return c;
}

// ---------------------------------------------------------------- the field
int Fusion::version_ = 0;

void Fusion::clear() {
  blocks_.clear(); index_.clear(); dirty_.clear();
  version_++;
  for (auto& c : chunks_) { c.second.v.clear(); c.second.i.clear(); c.second.version = version_; }
}
void Fusion::touch(const Block& b) {
  // The surface of a piece also depends on voxels just outside it.
  for (int i = 0; i < 8; i++)
    dirty_.insert(key(floorDiv(b.x - (i & 1), 4), floorDiv(b.y - (i >> 1 & 1), 4), floorDiv(b.z - (i >> 2), 4)));
  for (int i = 0; i < 8; i++)
    dirty_.insert(key(floorDiv(b.x + (i & 1), 4), floorDiv(b.y + (i >> 1 & 1), 4), floorDiv(b.z + (i >> 2), 4)));
}
Fusion::Block* Fusion::find(int x, int y, int z) {
  auto it = index_.find(key(x, y, z));
  return it == index_.end() ? nullptr : &blocks_[it->second];
}
const Fusion::Voxel* Fusion::voxel(int x, int y, int z) const {
  auto it = index_.find(key(x >> 3, y >> 3, z >> 3));
  if (it == index_.end()) return nullptr;
  return &blocks_[it->second].v[(z & 7) << 6 | (y & 7) << 3 | (x & 7)];
}
bool Fusion::covers(V3 p) const {
  const Voxel* v = voxel(down(p.x / kVoxel), down(p.y / kVoxel), down(p.z / kVoxel));
  return v && v->w > kUnit;
}

bool Fusion::sample(V3 p, float* d, V3* g) const {
  float x = p.x / kVoxel - 0.5f, y = p.y / kVoxel - 0.5f, z = p.z / kVoxel - 0.5f;
  int xi = down(x), yi = down(y), zi = down(z);
  float fx = x - xi, fy = y - yi, fz = z - zi, c[8];
  for (int i = 0; i < 8; i++) {
    const Voxel* v = voxel(xi + (i & 1), yi + (i >> 1 & 1), zi + (i >> 2));
    if (!v || v->w < 2 * kUnit) return false;
    c[i] = v->d * (kBand / 32767);
  }
  auto mix = [](float a, float b, float t) { return a + (b - a) * t; };
  float x00 = mix(c[0], c[1], fx), x10 = mix(c[2], c[3], fx), x01 = mix(c[4], c[5], fx), x11 = mix(c[6], c[7], fx);
  *d = mix(mix(x00, x10, fy), mix(x01, x11, fy), fz);
  if (g) {
    g->x = (mix(mix(c[1] - c[0], c[3] - c[2], fy), mix(c[5] - c[4], c[7] - c[6], fy), fz)) / kVoxel;
    g->y = (mix(x10 - x00, x11 - x01, fz)) / kVoxel;
    g->z = (mix(x01, x11, fy) - mix(x00, x10, fy)) / kVoxel;
  }
  return true;
}

void Fusion::integrate(const CleanDepth& c, const M4& pose, float scale, const FarFrame* colour) {
  const V3 eye{pose.m[12], pose.m[13], pose.m[14]};
  const float size = 8 * kVoxel;
  // Make room around every surface seen.
  for (int v = 0; v < c.height; v += 2)
    for (int u = 0; u < c.width; u += 2) {
      size_t k = size_t(v) * c.width + u;
      if (c.z[k] == 0) continue;
      float z = c.z[k] * scale;
      V3 p = transform(pose, {(u + 0.5f - c.cx) / c.fx * z, (c.cy - v - 0.5f) / c.fy * z, -z}), r = normalize(p - eye);
      for (float t = -kBand; t <= kBand + 0.001f; t += kBand) {
        V3 q = p + r * t;
        int x = down(q.x / size), y = down(q.y / size), w = down(q.z / size);
        if (index_.count(key(x, y, w))) continue;
        if (full()) break;
        index_[key(x, y, w)] = uint32_t(blocks_.size());
        blocks_.emplace_back();
        blocks_.back().x = x; blocks_.back().y = y; blocks_.back().z = w;
      }
    }
  const M4 view = rigidInverse(pose);
  M4 toColour{};
  if (colour) toColour = rigidInverse(colour->pose);
  const float reach = size * 0.87f;
  for (auto& b : blocks_) {
    V3 m = transform(view, {(b.x + 0.5f) * size, (b.y + 0.5f) * size, (b.z + 0.5f) * size});
    if (m.z > reach || -m.z > 5 + reach) continue;
    float zc = std::max(0.1f, -m.z + reach);
    if (std::fabs(m.x) - reach > zc * std::max(c.cx, c.width - c.cx) / c.fx || std::fabs(m.y) - reach > zc * std::max(c.cy, c.height - c.cy) / c.fy) continue;
    bool changed = false;
    for (int k = 0; k < 512; k++) {
      V3 w = centre(b, k), p = transform(view, w);
      float z = -p.z;
      if (z < 0.15f) continue;
      int u = int(p.x / z * c.fx + c.cx), v = int(c.cy - p.y / z * c.fy);
      if (p.x / z * c.fx + c.cx < 0 || c.cy - p.y / z * c.fy < 0 || u >= c.width || v >= c.height) continue;
      size_t q = size_t(v) * c.width + u;
      if (c.z[q] == 0) continue;
      // Distance along the viewing ray, turned into distance to the surface itself.
      float ray = std::sqrt(1 + (p.x * p.x + p.y * p.y) / (z * z));
      float d = (c.z[q] * scale - z) * ray * c.slant[q];
      if (d < -kBand) continue;
      Voxel& x = b.v[k];
      float add = c.weight[q], old = x.w / kUnit;
      if (d < 0) add *= 1 + d / kBand * 0.7f;       // less sure about what lies behind a surface
      float now = std::min(1.f, d / kBand);
      if (c.guess[q]) {
        // Guessed depth may fill gaps, but never overrules a measurement or empties space.
        if (old > kMaxGuess || now >= 1) continue;
      } else if (now >= 1 && old > 0 && x.d < 16000) {
        add = std::max(0.4f, add) * 6;                              // seen through: something was moved away
      }
      float sum = old + add;
      x.d = int16_t(std::lround((x.d * old + now * 32767 * add) / sum));
      x.w = uint16_t(std::min(sum, c.guess[q] ? std::max(old, kMaxGuess) : kMaxWeight) * kUnit + 0.5f);
      changed = true;
      if (!colour || std::fabs(d) > 0.07f || c.guess[q]) continue;
      V3 s = transform(toColour, w);
      if (s.z > -0.15f) continue;
      int cx = int(colour->g.cx - s.x / s.z * colour->g.fx), cy = int(colour->g.cy + s.y / s.z * colour->g.fy);
      if (cx < 0 || cy < 0 || cx >= colour->g.width || cy >= colour->g.height) continue;
      uint8_t rgb[3];
      pixelColour(*colour, cx, cy, rgb);
      float a = std::max(0.1f, c.slant[q]) / (x.cw / 8.f + c.slant[q]);
      for (int i = 0; i < 3; i++) x.rgb[i] = uint8_t(x.rgb[i] + (rgb[i] - x.rgb[i]) * std::min(1.f, a) + 0.5f);
      x.cw = uint8_t(std::min(96.f, x.cw + 8 * c.slant[q]));
    }
    if (changed) touch(b);
  }
}

bool Fusion::align(const CleanDepth& c, const M4& pose, M4* correction, float* scale) const {
  // Unknowns: turn, shift x y z, relative error of the depth scale.
  double x[5] = {};
  const V3 eye{pose.m[12], pose.m[13], pose.m[14]};
  std::vector<std::pair<V3, float>> pts;  // relative to the eye, weight
  for (int v = 3; v < c.height; v += 4)
    for (int u = 3; u < c.width; u += 4) {
      size_t k = size_t(v) * c.width + u;
      if (c.z[k] == 0 || c.guess[k] || c.slant[k] < 0.25f) continue;
      float z = c.z[k];
      pts.push_back({transform(pose, {(u + 0.5f - c.cx) / c.fx * z, (c.cy - v - 0.5f) / c.fy * z, -z}) - eye, c.weight[k]});
    }
  if (pts.size() < 120) return false;
  int used = 0;
  for (int pass = 0; pass < 4; pass++) {
    double A[5][6] = {};
    used = 0;
    double total = 0;
    float s = std::sin(float(x[0])), co = std::cos(float(x[0]));
    for (auto& q : pts) {
      V3 r = q.first * float(1 + x[4]);
      r = {co * r.x + s * r.z, r.y, -s * r.x + co * r.z};
      V3 p = eye + r + V3{float(x[1]), float(x[2]), float(x[3])}, g;
      float d;
      if (!sample(p, &d, &g) || std::fabs(d) > 0.1f) continue;
      float l = length(g);
      if (l < 0.3f) continue;
      double w = q.second / (1 + (d / 0.03) * (d / 0.03));
      double J[5] = {g.x * r.z - g.z * r.x, g.x, g.y, g.z, dot(g, r)};
      for (int i = 0; i < 5; i++) { for (int j = 0; j < 5; j++) A[i][j] += w * J[i] * J[j]; A[i][5] -= w * J[i] * d; }
      total += w;
      used++;
    }
    if (used < 100 || used < int(pts.size()) * 2 / 5) return false;
    // Neighbouring readings share their errors, so the picture counts as 50 independent ones.
    double gain = 50 / total / (0.035 * 0.035);
    for (auto& row : A) for (double& v : row) v *= gain;
    // What tracking errors are usually like from one picture to the next.
    const double sigma[5] = {0.004, 0.008, 0.008, 0.008, 0.03};
    for (int i = 0; i < 5; i++) { double k = 1 / (sigma[i] * sigma[i]); A[i][i] += k; A[i][5] -= k * x[i]; }
    for (int i = 0; i < 5; i++) {
      double d = 1 / A[i][i];
      for (int j = i; j < 6; j++) A[i][j] *= d;
      for (int r = 0; r < 5; r++) if (r != i) { double k = A[r][i]; for (int j = i; j < 6; j++) A[r][j] -= k * A[i][j]; }
    }
    for (int i = 0; i < 5; i++) x[i] += A[i][5];
  }
  if (std::fabs(x[0]) > 0.03 || std::fabs(x[4]) > 0.1 || std::hypot(x[1], x[2], x[3]) > 0.06) return false;
  // Turn about the eye, then shift.
  float s = std::sin(float(x[0])), co = std::cos(float(x[0]));
  M4 t{{co, 0, -s, 0, 0, 1, 0, 0, s, 0, co, 0, 0, 0, 0, 1}};
  V3 e = transform(t, eye);
  t.m[12] = eye.x - e.x + float(x[1]);
  t.m[13] = float(x[2]);
  t.m[14] = eye.z - e.z + float(x[3]);
  *correction = t;
  // Only most of the scale error is removed. Otherwise the first picture would set the size of
  // the whole map; this way it settles at the average of all pictures, which is far better.
  *scale = float(1 + 0.7 * x[4]);
  return true;
}

void Fusion::absorb(const Fusion& o, const M4& t) {
  const float size = 8 * kVoxel;
  const M4 back = rigidInverse(t);
  std::unordered_set<uint64_t> todo;
  std::vector<Block> fresh;
  for (auto& b : o.blocks_)
    for (int i = 0; i < 27; i++) {
      V3 p = transform(t, {(b.x + 0.5f * (i % 3)) * size, (b.y + 0.5f * (i / 3 % 3)) * size, (b.z + 0.5f * (i / 9)) * size});
      int x = down(p.x / size), y = down(p.y / size), z = down(p.z / size);
      if (!todo.insert(key(x, y, z)).second) continue;
      fresh.emplace_back();
      fresh.back().x = x; fresh.back().y = y; fresh.back().z = z;
    }
  for (auto& f : fresh) {
    bool any = false;
    for (int k = 0; k < 512; k++) {
      V3 q = transform(back, centre(f, k));
      const Voxel* n = o.voxel(down(q.x / kVoxel), down(q.y / kVoxel), down(q.z / kVoxel));
      if (!n || !n->w) continue;
      float d;
      f.v[k] = *n;
      if (o.sample(q, &d, nullptr)) f.v[k].d = int16_t(d / kBand * 32767);
      any = true;
    }
    if (!any) continue;
    Block* b = find(f.x, f.y, f.z);
    if (!b) {
      if (full()) return;
      index_[key(f.x, f.y, f.z)] = uint32_t(blocks_.size());
      blocks_.push_back(f);
      touch(blocks_.back());
      continue;
    }
    for (int k = 0; k < 512; k++) {
      Voxel &a = b->v[k], &n = f.v[k];
      if (!n.w) continue;
      if (!a.w) { a = n; continue; }
      float s = float(a.w) + n.w;
      a.d = int16_t((float(a.d) * a.w + float(n.d) * n.w) / s);
      a.w = uint16_t(std::min(s, kMaxWeight * kUnit));
      if (a.cw + n.cw) for (int i = 0; i < 3; i++) a.rgb[i] = uint8_t((a.rgb[i] * a.cw + n.rgb[i] * n.cw) / (a.cw + n.cw));
      a.cw = uint8_t(std::min(96, a.cw + n.cw));
    }
    touch(*b);
  }
}

// ---------------------------------------------------------------- the surface
// "Surface nets": one vertex in every cell the surface passes through, placed at the average
// of its crossings, and one square for every crossed grid edge.
void Fusion::buildChunk(int rx, int ry, int rz, MeshChunk* out) const {
  constexpr int N = kSpan + 2;  // voxels -1 .. 32
  static thread_local std::vector<Voxel> g;
  static thread_local std::vector<int> id;
  g.assign(size_t(N) * N * N, Voxel());
  id.assign(size_t(N) * N * N, -1);
  out->v.clear();
  out->i.clear();
  const int ox = rx * kSpan - 1, oy = ry * kSpan - 1, oz = rz * kSpan - 1;
  auto at = [&](int x, int y, int z) { return (size_t(z) * N + y) * N + x; };
  bool any = false;
  for (int bz = floorDiv(oz, 8); bz * 8 < oz + N; bz++)
    for (int by = floorDiv(oy, 8); by * 8 < oy + N; by++)
      for (int bx = floorDiv(ox, 8); bx * 8 < ox + N; bx++) {
        auto it = index_.find(key(bx, by, bz));
        if (it == index_.end()) continue;
        any = true;
        const Block& b = blocks_[it->second];
        for (int k = 0; k < 512; k++) {
          int x = bx * 8 + (k & 7) - ox, y = by * 8 + (k >> 3 & 7) - oy, z = bz * 8 + (k >> 6) - oz;
          if (x >= 0 && y >= 0 && z >= 0 && x < N && y < N && z < N) g[at(x, y, z)] = b.v[k];
        }
      }
  if (!any) return;
  static const int edge[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3}, {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
  for (int z = 0; z < N - 1; z++)
    for (int y = 0; y < N - 1; y++)
      for (int x = 0; x < N - 1; x++) {
        const Voxel* c[8];
        int in = 0, light = 0;
        bool known = true;
        for (int i = 0; i < 8 && known; i++) {
          c[i] = &g[at(x + (i & 1), y + (i >> 1 & 1), z + (i >> 2))];
          known = c[i]->w >= 0.9f * kUnit;
          in += c[i]->d < 0;
          light += c[i]->w;
        }
        if (!known || in == 0 || in == 8) continue;
        V3 p{}, n{};
        int m = 0;
        for (auto& e : edge) {
          float a = c[e[0]]->d, b = c[e[1]]->d;
          if ((a < 0) == (b < 0)) continue;
          float t = a / (a - b);
          V3 A{float(e[0] & 1), float(e[0] >> 1 & 1), float(e[0] >> 2)}, B{float(e[1] & 1), float(e[1] >> 1 & 1), float(e[1] >> 2)};
          p = p + A + (B - A) * t;
          m++;
        }
        p = p * (1.f / m);
        float col[3] = {}, cw = 0;
        for (int i = 0; i < 8; i++) {
          float d = c[i]->d;
          n = n + V3{i & 1 ? d : -d, i & 2 ? d : -d, i & 4 ? d : -d};
          float w = c[i]->cw / (1 + std::fabs(d) / 6000);
          for (int k = 0; k < 3; k++) col[k] += w * c[i]->rgb[k];
          cw += w;
        }
        n = normalize(n);
        MeshVertex v;
        v.x = (ox + x + p.x + 0.5f) * kVoxel; v.y = (oy + y + p.y + 0.5f) * kVoxel; v.z = (oz + z + p.z + 0.5f) * kVoxel;
        v.n[0] = int8_t(n.x * 127); v.n[1] = int8_t(n.y * 127); v.n[2] = int8_t(n.z * 127); v.n[3] = 0;
        for (int k = 0; k < 3; k++) v.c[k] = cw > 0 ? uint8_t(col[k] / cw + 0.5f) : 150;
        // Only measured spots ever get a camera colour, so a spot without one may be a guess.
        v.c[3] = cw > 0 ? 255 : uint8_t(std::min(255.f, light / 8.f / kUnit * 255 / (kMaxGuess + 1.5f)));
        id[at(x, y, z)] = int(out->v.size());
        out->v.push_back(v);
      }
  // Squares around crossed edges. Edges that start on the rim belong to the next piece.
  const int step[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  for (int z = 1; z < N - 1; z++)
    for (int y = 1; y < N - 1; y++)
      for (int x = 1; x < N - 1; x++)
        for (int a = 0; a < 3; a++) {
          const Voxel &p = g[at(x, y, z)], &q = g[at(x + step[a][0], y + step[a][1], z + step[a][2])];
          if (!p.w || !q.w || (p.d < 0) == (q.d < 0)) continue;
          const int *s = step[(a + 1) % 3], *t = step[(a + 2) % 3];
          int i0 = id[at(x, y, z)], i1 = id[at(x - s[0], y - s[1], z - s[2])],
              i2 = id[at(x - s[0] - t[0], y - s[1] - t[1], z - s[2] - t[2])], i3 = id[at(x - t[0], y - t[1], z - t[2])];
          if (i0 < 0 || i1 < 0 || i2 < 0 || i3 < 0) continue;
          if (p.d < 0) std::swap(i1, i3);  // front side towards the empty space
          for (int i : {i0, i2, i1, i0, i3, i2}) out->i.push_back(uint16_t(i));
        }
  // Drop crumbs: small loose pieces that do not touch the rim are noise.
  std::vector<int> root(out->v.size());
  for (size_t i = 0; i < root.size(); i++) root[i] = int(i);
  auto top = [&](int i) { while (root[size_t(i)] != i) i = root[size_t(i)] = root[size_t(root[size_t(i)])]; return i; };
  for (size_t i = 0; i + 2 < out->i.size(); i += 3)
    for (int k = 1; k < 3; k++) root[size_t(top(out->i[i]))] = top(out->i[i + k]);
  std::vector<int> count(out->v.size(), 0);
  const float lo[3] = {(ox + 2.5f) * kVoxel, (oy + 2.5f) * kVoxel, (oz + 2.5f) * kVoxel}, span = (kSpan - 2) * kVoxel;
  for (size_t i = 0; i < out->v.size(); i++) {
    auto& v = out->v[i];
    bool rim = v.x < lo[0] || v.y < lo[1] || v.z < lo[2] || v.x > lo[0] + span || v.y > lo[1] + span || v.z > lo[2] + span;
    count[size_t(top(int(i)))] += rim ? 1000 : 1;
  }
  size_t k = 0;
  for (size_t i = 0; i + 2 < out->i.size(); i += 3) {
    if (count[size_t(top(out->i[i]))] < 45) continue;
    for (int j = 0; j < 3; j++) out->i[k + j] = out->i[i + j];
    k += 3;
  }
  out->i.resize(k);
  if (!k) out->v.clear();
}

void Fusion::remesh(int budget, V3 eye) {
  if (dirty_.empty()) return;
  const float size = kSpan * kVoxel;
  std::vector<std::pair<float, uint64_t>> order;
  auto part = [](uint64_t k, int s) { return int(k >> s & 0x1FFFFF) - (1 << 20); };
  for (uint64_t k : dirty_)
    order.push_back({length(V3{(part(k, 0) + 0.5f) * size, (part(k, 21) + 0.5f) * size, (part(k, 42) + 0.5f) * size} - eye), k});
  size_t n = std::min(order.size(), size_t(std::max(1, budget)));
  std::partial_sort(order.begin(), order.begin() + long(n), order.end());
  for (size_t i = 0; i < n; i++) {
    uint64_t k = order[i].second;
    dirty_.erase(k);
    MeshChunk c;
    buildChunk(part(k, 0), part(k, 21), part(k, 42), &c);
    auto it = chunks_.find(k);
    if (c.i.empty() && it == chunks_.end()) continue;
    c.version = ++version_;
    chunks_[k] = std::move(c);
  }
}
size_t Fusion::triangles() const {
  size_t n = 0;
  for (auto& c : chunks_) n += c.second.i.size() / 3;
  return n;
}

bool Fusion::pick(V3 o, V3 d, V3* hit) const {
  float last = 0, lastT = 0;
  bool had = false;
  for (float t = 0.15f; t < 8; t += 0.03f) {
    float v;
    if (!sample(o + d * t, &v, nullptr)) { had = false; continue; }
    if (had && last > 0 && v <= 0) { *hit = o + d * (lastT + (t - lastT) * last / (last - v)); return true; }
    last = v; lastT = t; had = true;
  }
  return false;
}

// ---------------------------------------------------------------- files
bool Fusion::write(FILE* f) const {
  uint32_t n = uint32_t(blocks_.size());
  fwrite(&n, 4, 1, f);
  for (auto& b : blocks_) {
    int32_t at[3] = {b.x, b.y, b.z};
    uint8_t used[64] = {};
    std::vector<Voxel> v;
    for (int k = 0; k < 512; k++) if (b.v[k].w) { used[k >> 3] |= uint8_t(1 << (k & 7)); v.push_back(b.v[k]); }
    fwrite(at, 4, 3, f);
    fwrite(used, 1, 64, f);
    if (!v.empty()) fwrite(v.data(), sizeof(Voxel), v.size(), f);
  }
  return !ferror(f);
}
bool Fusion::read(FILE* f) {
  clear();
  uint32_t n;
  if (fread(&n, 4, 1, f) != 1 || n > kMaxBlocks) return false;
  for (uint32_t i = 0; i < n; i++) {
    int32_t at[3];
    uint8_t used[64];
    if (fread(at, 4, 3, f) != 3 || fread(used, 1, 64, f) != 64) return false;
    blocks_.emplace_back();
    Block& b = blocks_.back();
    b.x = at[0]; b.y = at[1]; b.z = at[2];
    index_[key(b.x, b.y, b.z)] = i;
    for (int k = 0; k < 512; k++)
      if (used[k >> 3] >> (k & 7) & 1)
        if (fread(&b.v[k], sizeof(Voxel), 1, f) != 1) return false;
    touch(b);
  }
  return true;
}
bool Fusion::writePly(FILE* f, float scale) const {
  size_t nv = 0, nt = 0;
  for (auto& c : chunks_) { nv += c.second.v.size(); nt += c.second.i.size() / 3; }
  fprintf(f, "ply\nformat binary_little_endian 1.0\ncomment units metres, Y up\nelement vertex %zu\nproperty float x\nproperty float y\n"
             "property float z\nproperty float nx\nproperty float ny\nproperty float nz\nproperty uchar red\nproperty uchar green\n"
             "property uchar blue\nproperty uchar alpha\nelement face %zu\nproperty list uchar int vertex_indices\nend_header\n", nv, nt);
  for (auto& c : chunks_)
    for (auto& v : c.second.v) {
      float p[6] = {v.x * scale, v.y * scale, v.z * scale, v.n[0] / 127.f, v.n[1] / 127.f, v.n[2] / 127.f};
      uint8_t q[4] = {v.c[0], v.c[1], v.c[2], 255};
      fwrite(p, 4, 6, f);
      fwrite(q, 1, 4, f);
    }
  int base = 0;
  for (auto& c : chunks_) {
    for (size_t i = 0; i + 2 < c.second.i.size(); i += 3) {
      uint8_t three = 3;
      int t[3] = {base + c.second.i[i], base + c.second.i[i + 1], base + c.second.i[i + 2]};
      fwrite(&three, 1, 1, f);
      fwrite(t, 4, 3, f);
    }
    base += int(c.second.v.size());
  }
  return fflush(f) == 0 && !ferror(f);
}
