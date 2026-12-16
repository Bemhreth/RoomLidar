// SPDX-License-Identifier: Apache-2.0
#include "surfaces.h"
#include <algorithm>

const char* kindName(int k) {
  static const char* names[] = {"Opening", "Door", "Window", "Mirror", "Solid"};
  return names[k < 0 || k > 4 ? 0 : k];
}
static void bump(uint8_t& v, int by) { v = uint8_t(std::min(255, std::max(0, v + by))); }

Panel::Cell* Panel::find(V3 p, float tol) {
  V3 d = p - o;
  if (std::fabs(dot(d, n)) > tol) return nullptr;
  int i = int(std::floor(dot(d, u) / kCell)), j = int(std::floor(dot(d, v) / kCell));
  return i < 0 || j < 0 || i >= nu || j >= nv ? nullptr : &cell[size_t(j) * nu + i];
}

bool Opening::crosses(V3 a, V3 b, float m) const {
  float da = distance(a), db = distance(b);
  if ((da > 0) == (db > 0)) return false;
  V3 h = a + (b - a) * (da / (da - db)) - w.o;
  float x = dot(h, w.u);
  return x > -m && x < w.length + m && h.y > -m && h.y < w.height + m;
}
bool Opening::faces(V3 p, float m) const {
  V3 d = p - w.o;
  float x = dot(d, w.u);
  return dot(d, w.n) > 0 && x > m && x < w.length - m && d.y > m && d.y < w.height - m;
}

void Opening::judge(float floorY) {
  if (user) { sure = 1; return; }
  if (walked) { kind = kDoor; sure = 1; return; }
  bool toFloor = w.o.y < floorY + 0.25f;
  float heard = std::min(1.f, echo / 3.f) * (silent > echo ? 0.3f : 1.f);
  float quiet = silent >= 4 && silent > 2 * echo ? 1.f : 0.f;
  bool flipped = copy > 0.6f && copied >= 80;
  float solid = heard + std::min(1.f, (glassSpot + mirrorSpot) / 2.f);
  float s[5] = {};
  s[kMirror] = (flipped ? 0.62f : copy > 0.6f ? 0.25f : 0) + 0.2f * heard + 0.25f * std::min(1.f, mirrorSpot / 2.f) +
               (strayPatch ? 0.2f : 0) - 0.4f * quiet - (roomBehind ? 0.5f : 0);
  s[kWindow] = 0.35f * heard + 0.35f * std::min(1.f, glassSpot / 2.f) + (sunPatch ? 0.6f : 0) +
               (toFloor ? 0 : 0.2f) - (flipped ? 0.5f : 0) - (roomBehind ? 0.2f : 0);
  s[kDoor] = (toFloor && w.height > 1.6f ? 0.5f : 0) + (roomBehind ? 0.3f : 0) + 0.15f * quiet +
             (toFloor && noSpot >= 2 ? 0.1f : 0) - 0.5f * std::min(1.f, solid) - (flipped ? 0.4f : 0);
  s[kSolid] = tv >= 2 ? 0.8f : 0;
  int best = 1, second = 2;
  for (int k = 1; k < 5; k++) if (s[k] > s[best]) best = k;
  second = best == 1 ? 2 : 1;
  for (int k = 1; k < 5; k++) if (k != best && s[k] > s[second]) second = k;
  sure = std::min(0.97f, std::max(0.f, s[best]));
  kind = sure >= 0.6f && s[best] - s[second] >= 0.15f ? best : sure >= 0.5f && best == kDoor ? kDoor : kUnknown;
}

void Surfaces::sync(const Room& r) {
  const Box& b = r.box;
  float c = std::cos(b.yaw), s = std::sin(b.yaw);
  V3 A{c, 0, s}, B{-s, 0, c}, Y{0, 1, 0};
  auto pt = [&](float a, float y, float bb) { return A * a + B * bb + Y * y; };
  float L = b.length(), W = b.width(), H = b.height();
  struct Def { V3 o, u, v, n; float lu, lv; } def[6] = {
      {pt(b.a0, b.y0, b.b0), B, Y, A, W, H}, {pt(b.a1, b.y0, b.b0), B, Y, A * -1, W, H},
      {pt(b.a0, b.y0, b.b0), A, Y, B, L, H}, {pt(b.a0, b.y0, b.b1), A, Y, B * -1, L, H},
      {pt(b.a0, b.y0, b.b0), A, B, Y, L, W}, {pt(b.a0, b.y1, b.b0), A, B, Y * -1, L, W}};
  for (int i = 0; i < 6; i++) {
    Panel* old = nullptr;
    for (auto& p : panels) if (p.room == r.id && p.side == i) old = &p;
    Panel n;
    n.room = r.id; n.side = i;
    n.o = def[i].o; n.u = def[i].u; n.v = def[i].v; n.n = def[i].n;
    n.nu = std::max(1, int(def[i].lu / Panel::kCell)); n.nv = std::max(1, int(def[i].lv / Panel::kCell));
    if (old && length(old->o - n.o) < 0.04f && std::abs(old->nu - n.nu) <= 1 && std::abs(old->nv - n.nv) <= 1 &&
        dot(old->u, n.u) > 0.9996f) continue;
    n.cell.resize(size_t(n.nu) * n.nv);
    for (int j = 0; j < n.nv; j++)  // carry over what is known, whichever side it was on
      for (int k = 0; k < n.nu; k++)
        for (auto& p : panels)
          if (p.room == r.id && dot(p.n, n.n) > 0.9f)
            if (auto* q = p.find(n.at(k, j), 0.25f)) n.cell[size_t(j) * n.nu + k] = *q;
    if (old) *old = std::move(n); else panels.push_back(std::move(n));
  }
}

void Surfaces::dropRoom(int room) {
  panels.erase(std::remove_if(panels.begin(), panels.end(), [&](Panel& p) { return p.room == room; }), panels.end());
  openings.erase(std::remove_if(openings.begin(), openings.end(), [&](Opening& o) { return o.room == room; }), openings.end());
}

static float robustDepth(const DepthFrame& f, float x, float y) {
  int u = int(x), v = int(y), s[9], n = 0;
  if (u < 1 || v < 1 || u >= f.width - 1 || v >= f.height - 1) return -1;
  for (int j = v - 1; j <= v + 1; j++)
    for (int i = u - 1; i <= u + 1; i++)
      if (f.mm(i, j) > 0 && f.confidence(i, j) >= ReconMap::kMinConfidence) s[n++] = f.mm(i, j);
  if (n < 4) return 0;
  std::nth_element(s, s + n / 2, s + n);
  return s[n / 2] * 0.001f;
}

void Surfaces::observe(int room, const DepthFrame& f, const DepthFrame& soft, const M4& pose) {
  M4 view = rigidInverse(pose);
  V3 eye{pose.m[12], pose.m[13], pose.m[14]};
  for (auto& p : panels) {
    if (p.room != room || dot(eye - p.o, p.n) < 0.1f) continue;
    for (int j = 0; j < p.nv; j++)
      for (int i = 0; i < p.nu; i++) {
        V3 w = p.at(i, j), c = transform(view, w);
        float z = -c.z;
        if (z < 0.3f || z > 5) continue;
        if (dot(normalize(eye - w), p.n) < 0.25f) continue;  // too slanted to judge
        float d = robustDepth(f, f.cx + c.x / z * f.fx, f.cy - c.y / z * f.fy);
        if (d < 0) continue;
        auto& q = p.cell[size_t(j) * p.nu + i];
        if (d == 0) {
          bump(q.blank, 1);
          if (soft.depth) {
            float e = robustDepth(soft, soft.cx + c.x / z * soft.fx, soft.cy - c.y / z * soft.fy);
            if (e > 0 && std::fabs(e - z) < 0.08f + 0.05f * z) bump(q.agrees, 1);
          }
        } else if (d > z * 1.06f + 0.2f) {
          bump(q.through, 1);
        } else if (std::fabs(d - z) < 0.08f + 0.04f * z) {
          bump(q.through, -2);
        }
      }
  }
}

void Surfaces::flatPoint(V3 pt, V3 n) {
  for (auto& p : panels)
    if (std::fabs(dot(p.n, n)) > 0.96f)
      if (auto* c = p.find(pt, 0.1f)) c->agrees = std::max<uint8_t>(c->agrees, 8);
}

void Surfaces::glow(int room, const ReconMap& map, const GrayImage& a, const M4& ap, const GrayImage& b, const M4& bp) {
  // A flat matt wall lit from the phone gets darker in a known way: cos(angle) / distance^2.
  // If blank cells follow the same law as measured ones nearby, they belong to the wall.
  M4 va = rigidInverse(ap), vb = rigidInverse(bp);
  V3 eye{bp.m[12], bp.m[13], bp.m[14]};
  auto look = [](const GrayImage& g, const M4& view, V3 w) {
    V3 c = transform(view, w);
    float z = -c.z;
    if (z < 0.3f) return -1.f;
    int x = int(g.cx + c.x / z * g.fx), y = int(g.cy - c.y / z * g.fy);
    if (x < 2 || y < 2 || x >= g.width - 2 || y >= g.height - 2) return -1.f;
    float s = 0;
    for (int j = -2; j <= 2; j++) for (int i = -2; i <= 2; i++) s += g.px[(y + j) * g.stride + x + i];
    return s / 25;
  };
  for (auto& p : panels) {
    if (p.room != room) continue;
    std::vector<float> known;
    std::vector<std::pair<Panel::Cell*, float>> blank;
    for (int j = 0; j < p.nv; j++)
      for (int i = 0; i < p.nu; i++) {
        V3 w = p.at(i, j), d = eye - w;
        float r = length(d), cosine = dot(d, p.n) / r;
        if (cosine < 0.3f || r > 2.5f) continue;
        float off = look(a, va, w), on = look(b, vb, w);
        if (off < 0 || on < 0 || on > 240) continue;
        // Undo the picture's brightness curve to compare amounts of light.
        float gain = std::pow(on / 255, 2.2f) - std::pow(off / 255, 2.2f);
        if (gain < 0.004f) continue;
        float ratio = gain * r * r / cosine;
        if (map.measured(w, p.n)) known.push_back(ratio);
        else blank.push_back({&p.cell[size_t(j) * p.nu + i], ratio});
      }
    if (known.size() < 12) continue;
    std::nth_element(known.begin(), known.begin() + known.size() / 2, known.end());
    float m = known[known.size() / 2];
    for (auto& q : blank)
      if (q.second > m * 0.65f && q.second < m * 1.5f) bump(q.first->agrees, 4);
  }
}

void Surfaces::shiny(int room, V3 eye, V3 dir, V3 normal, float degrees) {
  for (auto& p : panels) {
    if (p.room != room || !p.wall() || dot(normal, p.n) < 0.988f) continue;  // within 9 degrees
    float t = -dot(eye - p.o, p.n) / dot(dir, p.n);
    if (t < 0.2f || t > 6) continue;
    V3 hit = eye + dir * t;
    for (int i = -1; i <= 1; i++)
      for (int j = -1; j <= 1; j++)
        if (auto* c = p.find(hit + p.u * (i * 0.1f) + p.v * (j * 0.1f), 0.05f)) bump(c->shiny, 1);
    for (auto& o : openings)
      if (o.room == room && dot(o.w.n, p.n) > 0.95f && o.crosses(eye, hit + dir * 0.3f, 0.1f))
        (degrees > 2.2f ? o.mirrorSpot : o.glassSpot)++;  // a mirror returns ten times more light
  }
}

Opening* Surfaces::byId(int id) {
  for (auto& o : openings) if (o.id == id) return &o;
  return nullptr;
}

void Surfaces::findOpenings(const Room& r, const ReconMap& map, const std::vector<Room>& rooms, V3 eye) {
  for (auto& p : panels) {
    if (p.room != r.id || !p.wall()) continue;
    std::vector<uint8_t> open(p.cell.size());
    for (int j = 0; j < p.nv; j++)
      for (int i = 0; i < p.nu; i++) {
        auto& c = p.cell[size_t(j) * p.nu + i];
        open[size_t(j) * p.nu + i] = (c.through >= 5 || c.shiny >= 2) && !map.measured(p.at(i, j), p.n);
      }
    for (size_t s = 0; s < open.size(); s++) {
      if (!open[s]) continue;
      std::vector<size_t> todo{s};
      open[s] = 0;
      std::vector<int> is, js;
      while (!todo.empty()) {
        size_t k = todo.back();
        todo.pop_back();
        int i = int(k % p.nu), j = int(k / p.nu);
        is.push_back(i); js.push_back(j);
        const int nb[4][2] = {{i - 1, j}, {i + 1, j}, {i, j - 1}, {i, j + 1}};
        for (auto& q : nb) {
          if (q[0] < 0 || q[1] < 0 || q[0] >= p.nu || q[1] >= p.nv) continue;
          size_t m = size_t(q[1]) * p.nu + q[0];
          if (open[m]) { open[m] = 0; todo.push_back(m); }
        }
      }
      if (is.size() < 12) continue;
      size_t n = is.size();
      std::sort(is.begin(), is.end());
      std::sort(js.begin(), js.end());
      int i0 = is[n / 50], i1 = is[n - 1 - n / 50], j0 = js[n / 50], j1 = js[n - 1 - n / 50];
      float area = float((i1 - i0 + 1) * (j1 - j0 + 1));
      if (n < area * 0.55f || i1 - i0 < 2 || j1 - j0 < 2) continue;
      Opening o;
      o.room = r.id;
      o.w = {p.o + p.u * (i0 * Panel::kCell) + p.v * (j0 * Panel::kCell), p.u, p.n,
             (i1 - i0 + 1) * Panel::kCell, (j1 - j0 + 1) * Panel::kCell};
      V3 mid = (o.corner(0) + o.corner(3)) * 0.5f;
      Opening* old = nullptr;
      for (auto& q : openings) {
        V3 qm = (q.corner(0) + q.corner(3)) * 0.5f;
        if (q.room == r.id && dot(q.w.n, o.w.n) > 0.95f && std::fabs(q.distance(mid)) < 0.3f &&
            (q.crosses(mid + q.w.n, mid - q.w.n) || o.crosses(qm + o.w.n, qm - o.w.n))) { old = &q; break; }
      }
      if (!old) { o.id = nextOpening++; openings.push_back(o); }
      else if (!old->user && old->kind != kMirror && old->kind != kWindow) old->w = o.w;
      else if (!old->user && o.w.length * o.w.height > old->w.length * old->w.height) old->w = o.w;
    }
  }

  for (auto& o : openings) {
    if (o.room != r.id) continue;
    V3 mid = (o.corner(0) + o.corner(3)) * 0.5f, behind = mid - o.w.n * 0.6f;
    behind.y = r.box.y0 + 1;
    o.roomBehind = false;
    for (auto& q : rooms) o.roomBehind |= q.id != r.id && q.box.contains(behind, 0.1f);
    // Once something is recognised as a mirror its copy is deleted, so keep the old verdict.
    if (!o.user && o.kind != kMirror && o.kind != kWindow) {
      // Is what we see behind it just our own room, flipped?
      int seen = 0, hit = 0, thing = 0;
      for (auto& m : map.points()) {
        if (m.hits < ReconMap::kMinHits) continue;
        V3 p{m.x, m.y, m.z};
        float d = o.distance(p);
        if (d > -0.15f || d < -8 || !o.crosses(eye, p)) continue;
        if (std::fabs(p.y - r.box.y0) < 0.15f || std::fabs(p.y - r.box.y1) < 0.15f) continue;
        V3 f = p - o.w.n * (2 * d);  // flipped back into the room
        seen++;
        if (!r.box.contains(f, 0.12f) || !map.near(f)) continue;
        hit++;
        thing += r.box.contains(f, -0.2f);  // not a wall: next door's walls could match by chance
      }
      if (seen >= 200) {
        o.copy = float(hit) / seen;
        o.copied = thing;
      }
    }
    o.judge(r.box.y0);
  }
}

void Surfaces::mark(const Room& r, const V3 c[4], int side, int kind) {
  for (auto& p : panels) {
    if (p.room != r.id || p.side != side) continue;
    float u0 = 1e9f, u1 = -1e9f, v0 = 1e9f, v1 = -1e9f;
    for (int i = 0; i < 4; i++) {
      V3 d = c[i] - p.o;
      u0 = std::min(u0, dot(d, p.u)); u1 = std::max(u1, dot(d, p.u));
      v0 = std::min(v0, d.y); v1 = std::max(v1, d.y);
    }
    Opening o;
    o.id = nextOpening++;
    o.room = r.id;
    o.w = {p.o + p.u * u0 + p.v * v0, p.u, p.n, u1 - u0, v1 - v0};
    o.kind = kind;
    o.sure = 1;
    o.user = true;
    V3 mid = (o.corner(0) + o.corner(3)) * 0.5f;
    openings.erase(std::remove_if(openings.begin(), openings.end(), [&](Opening& q) {
      V3 qm = (q.corner(0) + q.corner(3)) * 0.5f;
      return q.room == r.id && dot(q.w.n, o.w.n) > 0.95f &&
             (q.crosses(mid + q.w.n, mid - q.w.n) || o.crosses(qm + o.w.n, qm - o.w.n));
    }), openings.end());
    openings.push_back(o);
    return;
  }
}

std::vector<V3> Surfaces::estimated(const ReconMap& map) const {
  std::vector<V3> out;
  for (auto& p : panels) {
    std::vector<uint8_t> solid(p.cell.size());
    int real = 0, total = 0;
    for (int j = 0; j < p.nv; j++)
      for (int i = 0; i < p.nu; i++) {
        size_t k = size_t(j) * p.nu + i;
        solid[k] = map.measured(p.at(i, j), p.n);
        real += solid[k];
        total += solid[k] || p.cell[k].blank >= 4 || p.cell[k].agrees >= 4;
      }
    // The surface itself must be real: a good part of it was measured.
    if (real < 30 || real < total / 5) continue;
    for (int j = 0; j < p.nv; j++)
      for (int i = 0; i < p.nu; i++) {
        size_t k = size_t(j) * p.nu + i;
        auto& c = p.cell[k];
        if (solid[k] || c.through >= 3 || c.shiny >= 2) continue;
        // Either direct support, or often looked at without anything against it.
        if (!(c.agrees >= 8 || (c.agrees >= 3 && c.blank >= 5) || c.blank >= 15)) continue;
        // Measured wall must exist on at least three of the four sides.
        int sides = 0;
        for (int a = i - 1; a >= 0; a--) if (solid[size_t(j) * p.nu + a]) { sides++; break; }
        for (int a = i + 1; a < p.nu; a++) if (solid[size_t(j) * p.nu + a]) { sides++; break; }
        for (int a = j - 1; a >= 0; a--) if (solid[size_t(a) * p.nu + i]) { sides++; break; }
        for (int a = j + 1; a < p.nv; a++) if (solid[size_t(a) * p.nu + i]) { sides++; break; }
        if (sides < 3) continue;
        V3 m = p.at(i, j);
        bool inside = false;
        for (auto& o : openings)
          inside |= o.room == p.room && o.kind != kSolid && o.crosses(m + p.n * 0.3f, m - p.n * 0.3f, 0.02f);
        if (inside) continue;
        for (int a = 0; a < 4; a++)
          out.push_back(m + p.u * ((a & 1) * 0.05f - 0.025f) + p.v * ((a >> 1) * 0.05f - 0.025f));
      }
  }
  return out;
}

void Surfaces::move(const M4& t) {
  V3 shift{t.m[12], t.m[13], t.m[14]};
  auto dir = [&](V3 d) { return transform(t, d) - shift; };
  for (auto& p : panels) { p.o = transform(t, p.o); p.u = dir(p.u); p.v = dir(p.v); p.n = dir(p.n); }
  for (auto& o : openings) { o.w.o = transform(t, o.w.o); o.w.u = dir(o.w.u); o.w.n = dir(o.w.n); }
}

bool Surfaces::write(FILE* f) const {
  uint32_t h[3] = {uint32_t(panels.size()), uint32_t(openings.size()), uint32_t(nextOpening)};
  fwrite(h, 4, 3, f);
  for (auto& p : panels) {
    int32_t i[4] = {p.room, p.side, p.nu, p.nv};
    fwrite(i, 4, 4, f);
    fwrite(&p.o, sizeof(V3), 4, f);
    fwrite(p.cell.data(), sizeof(Panel::Cell), p.cell.size(), f);
  }
  if (!openings.empty()) fwrite(openings.data(), sizeof(Opening), openings.size(), f);
  return !ferror(f);
}
bool Surfaces::read(FILE* f) {
  uint32_t h[3];
  if (fread(h, 4, 3, f) != 3 || h[0] > 60000 || h[1] > 100000) return false;
  nextOpening = int(h[2]);
  for (uint32_t k = 0; k < h[0]; k++) {
    Panel p;
    int32_t i[4];
    if (fread(i, 4, 4, f) != 4 || i[2] < 1 || i[3] < 1 || i[2] > 1000 || i[3] > 1000) return false;
    p.room = i[0]; p.side = i[1]; p.nu = i[2]; p.nv = i[3];
    p.cell.resize(size_t(p.nu) * p.nv);
    if (fread(&p.o, sizeof(V3), 4, f) != 4 ||
        fread(p.cell.data(), sizeof(Panel::Cell), p.cell.size(), f) != p.cell.size()) return false;
    panels.push_back(std::move(p));
  }
  openings.resize(h[1]);
  return h[1] == 0 || fread(openings.data(), sizeof(Opening), h[1], f) == h[1];
}
