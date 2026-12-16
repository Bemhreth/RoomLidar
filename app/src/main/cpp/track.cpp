// SPDX-License-Identifier: Apache-2.0
#include "track.h"
#include <algorithm>
#include <cmath>

D3 Track::toEarth(int i, V3 q) const {
  const Node& n = nodes[size_t(i)];
  double x = q.x - n.at.x, z = q.z - n.at.z, c = std::cos(n.yaw), s = std::sin(n.yaw);
  return {n.p.x + c * x + s * z, n.p.y + q.y - n.at.y, n.p.z - s * x + c * z};
}

// First guess: lay each segment over its GPS fixes as a whole.
void Track::start() {
  if (nodes.empty()) return;
  int segments = nodes.back().segment + 1;
  for (int s = 0; s < segments; s++) {
    double w = 0, ax = 0, ay = 0, az = 0, bx = 0, by = 0, bz = 0;
    for (auto& f : fixes) {
      if (nodes[size_t(f.node)].segment != s) continue;
      double k = 1 / double(f.h * f.h);
      w += k; ax += k * f.at.x; ay += k * f.at.y; az += k * f.at.z; bx += k * f.p.x; by += k * f.p.y; bz += k * f.p.z;
    }
    double yaw = 0, cx = 0, cz = 0, spread = 0, quality = 0;
    bool compass = false;
    for (auto& n : norths) if (n.segment == s) { yaw = n.yaw; compass = true; }
    if (w > 0) {
      ax /= w; ay /= w; az /= w; bx /= w; by /= w; bz /= w;
      for (auto& f : fixes) {
        if (nodes[size_t(f.node)].segment != s) continue;
        double k = 1 / double(f.h * f.h), x = f.at.x - ax, z = f.at.z - az, X = f.p.x - bx, Z = f.p.z - bz;
        cx += k * (x * X + z * Z);
        cz += k * (z * X - x * Z);
        spread += k * (x * x + z * z);
        quality += k * f.h;
      }
      // The path must be clearly longer than the GPS error to give a direction.
      if (std::sqrt(spread / w) > 1.5 * quality / w || !compass) yaw = std::atan2(cz, cx);
    }
    double c = std::cos(yaw), q = std::sin(yaw);
    for (auto& n : nodes) {
      if (n.segment != s) continue;
      double x = n.at.x - ax, z = n.at.z - az;
      n.yaw = yaw;
      n.p = {bx + c * x + q * z, by + n.at.y - ay, bz - q * x + c * z};
    }
  }
}

namespace {
// One row of the linear system: a few entries, each touching one unknown.
struct Row { int at[6]; double k[6]; int n = 0; double b = 0; void add(int i, double v) { at[n] = i; k[n++] = v; } };
}  // namespace

void Track::solve() {
  if (nodes.empty()) return;
  start();
  const int n = int(nodes.size());
  // GPS errors change slowly: 30 readings in 30 s are worth about one. Surveyed points are exact.
  std::vector<double> share(fixes.size(), 1);
  for (size_t i = 0; i < fixes.size(); i++) {
    if (fixes[i].known || fixes[i].h < 0.1f) continue;
    double t = nodes[size_t(fixes[i].node)].time;
    int same = 0;
    for (size_t j = i; j-- > 0 && t - nodes[size_t(fixes[j].node)].time < 15;) same++;
    for (size_t j = i; j < fixes.size() && nodes[size_t(fixes[j].node)].time - t < 15; j++) same++;
    share[i] = 1 / std::sqrt(double(std::max(1, same)));
  }
  for (int pass = 0; pass < 8; pass++) {
    std::vector<Row> rows;
    auto robust = [](double r, double limit) { return 1 / std::sqrt(1 + r * r / (limit * limit)); };  // outliers lose weight
    // Position of a session point seen from node i, and how it changes with that node's yaw.
    auto place = [&](int i, V3 q, D3* p, double* dx, double* dz) {
      *p = toEarth(i, q);
      const Node& a = nodes[size_t(i)];
      double x = q.x - a.at.x, z = q.z - a.at.z, c = std::cos(a.yaw), s = std::sin(a.yaw);
      *dx = -s * x + c * z;
      *dz = -c * x - s * z;
    };
    // Unknowns per node: yaw, x, y, z.
    auto tie = [&](int i, V3 qi, int j, V3 qj, double w, double wy) {
      D3 a, b;
      double ax, az, bx, bz;
      place(i, qi, &a, &ax, &az);
      place(j, qj, &b, &bx, &bz);
      Row x, y, z;
      x.add(4 * i, w * ax); x.add(4 * i + 1, w); x.add(4 * j, -w * bx); x.add(4 * j + 1, -w); x.b = w * (b.x - a.x);
      y.add(4 * i + 2, wy); y.add(4 * j + 2, -wy); y.b = wy * (b.y - a.y);
      z.add(4 * i, w * az); z.add(4 * i + 3, w); z.add(4 * j, -w * bz); z.add(4 * j + 3, -w); z.b = w * (b.z - a.z);
      rows.push_back(x); rows.push_back(y); rows.push_back(z);
    };
    auto angle = [](double a) { return std::atan2(std::sin(a), std::cos(a)); };
    for (int i = 0; i + 1 < n; i++) {
      if (nodes[size_t(i)].segment != nodes[size_t(i + 1)].segment) continue;
      double d = std::max(0.3f, length(nodes[size_t(i + 1)].at - nodes[size_t(i)].at));
      double w = 1 / (0.005 + 0.012 * d);
      tie(i, nodes[size_t(i + 1)].at, i + 1, nodes[size_t(i + 1)].at, w, w);
      Row r;
      double k = 1 / (0.002 * std::sqrt(d));
      r.add(4 * i, k); r.add(4 * (i + 1), -k);
      r.b = k * angle(nodes[size_t(i + 1)].yaw - nodes[size_t(i)].yaw);
      rows.push_back(r);
    }
    for (auto& l : loops) {
      D3 a = toEarth(l.a, l.same), b = toEarth(l.b, l.at);
      double off = std::hypot(a.x - b.x, a.z - b.z, a.y - b.y), w = robust(off, pass < 4 ? 5 : 0.5) / 0.05;
      tie(l.a, l.same, l.b, l.at, w, w);
      Row r;
      double k = robust(off, pass < 4 ? 5 : 0.5) / 0.01;
      r.add(4 * l.b, k); r.add(4 * l.a, -k);
      r.b = k * angle(nodes[size_t(l.a)].yaw + l.turn - nodes[size_t(l.b)].yaw);
      rows.push_back(r);
    }
    for (size_t i = 0; i < fixes.size(); i++) {
      auto& f = fixes[i];
      D3 p;
      double dx, dz;
      place(f.node, f.at, &p, &dx, &dz);
      double r = std::hypot(f.p.x - p.x, f.p.z - p.z), up = std::fabs(f.p.y - p.y);
      double w = share[i] / f.h * (f.known ? 1 : robust(r / f.h, 2)), wy = share[i] / f.v * (f.known ? 1 : robust(up / f.v, 2));
      Row x, y, z;
      x.add(4 * f.node, w * dx); x.add(4 * f.node + 1, w); x.b = w * (f.p.x - p.x);
      y.add(4 * f.node + 2, wy); y.b = wy * (f.p.y - p.y);
      z.add(4 * f.node, w * dz); z.add(4 * f.node + 3, w); z.b = w * (f.p.z - p.z);
      rows.push_back(x); rows.push_back(y); rows.push_back(z);
    }
    for (auto& t : norths)
      for (int i = 0; i < n; i++)
        if (nodes[size_t(i)].segment == t.segment) {
          Row r;
          r.add(4 * i, 1 / 0.4);  // the compass may be 20 degrees or more off
          r.b = angle(t.yaw - nodes[size_t(i)].yaw) / 0.4;
          rows.push_back(r);
          break;
        }
    // Conjugate gradients on the normal equations, preconditioned with the 4 x 4 blocks.
    const size_t m = size_t(4 * n);
    std::vector<double> x(m, 0), g(m, 1e-9), r(m, 0), z(m), p(m), q(m);
    std::vector<double> blocks(size_t(16) * n, 0);
    for (auto& w : rows)
      for (int i = 0; i < w.n; i++) {
        r[size_t(w.at[i])] += w.k[i] * w.b;
        g[size_t(w.at[i])] += w.k[i] * w.k[i];
        for (int j = 0; j < w.n; j++)
          if (w.at[i] / 4 == w.at[j] / 4) blocks[size_t(w.at[i] / 4 * 16 + w.at[i] % 4 * 4 + w.at[j] % 4)] += w.k[i] * w.k[j];
      }
    // Chain-shaped problems converge slowly with blocks alone, so factor the chain exactly:
    // block-tridiagonal part as preconditioner.
    std::vector<double> off(size_t(16) * n, 0);  // coupling of node i with i + 1
    for (auto& w : rows)
      for (int i = 0; i < w.n; i++)
        for (int j = 0; j < w.n; j++)
          if (w.at[j] / 4 == w.at[i] / 4 + 1) off[size_t(w.at[i] / 4 * 16 + w.at[i] % 4 * 4 + w.at[j] % 4)] += w.k[i] * w.k[j];
    auto invert = [](double* a) {
      double t[4][8];
      for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) { t[i][j] = a[i * 4 + j] + (i == j ? 1e-9 : 0); t[i][j + 4] = i == j; }
      for (int c = 0; c < 4; c++) {
        int b = c;
        for (int i = c + 1; i < 4; i++) if (std::fabs(t[i][c]) > std::fabs(t[b][c])) b = i;
        for (int j = 0; j < 8; j++) std::swap(t[c][j], t[b][j]);
        double d = 1 / t[c][c];
        for (int j = 0; j < 8; j++) t[c][j] *= d;
        for (int i = 0; i < 4; i++) if (i != c) { double k = t[i][c]; for (int j = 0; j < 8; j++) t[i][j] -= k * t[c][j]; }
      }
      for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) a[i * 4 + j] = t[i][j + 4];
    };
    std::vector<double> inv = blocks, carry(size_t(16) * n, 0);
    for (int i = 0; i < n; i++) {
      double* d = &inv[size_t(16 * i)];
      if (i) {
        const double *o = &off[size_t(16 * (i - 1))], *pi = &inv[size_t(16 * (i - 1))];
        double* c = &carry[size_t(16 * i)];  // c = o^T * previous inverse
        for (int a = 0; a < 4; a++) for (int b = 0; b < 4; b++) for (int k = 0; k < 4; k++) c[a * 4 + b] += o[k * 4 + a] * pi[k * 4 + b];
        for (int a = 0; a < 4; a++) for (int b = 0; b < 4; b++) for (int k = 0; k < 4; k++) d[a * 4 + b] -= c[a * 4 + k] * o[k * 4 + b];
      }
      invert(d);
    }
    auto precondition = [&](const std::vector<double>& in, std::vector<double>& out) {
      std::vector<double> y = in;
      for (int i = 1; i < n; i++) for (int a = 0; a < 4; a++) for (int b = 0; b < 4; b++)
        y[size_t(4 * i + a)] -= carry[size_t(16 * i + a * 4 + b)] * y[size_t(4 * (i - 1) + b)];
      for (int i = n - 1; i >= 0; i--) {
        double t[4];
        for (int a = 0; a < 4; a++) {
          t[a] = y[size_t(4 * i + a)];
          if (i + 1 < n) for (int b = 0; b < 4; b++) t[a] -= off[size_t(16 * i + a * 4 + b)] * out[size_t(4 * (i + 1) + b)];
        }
        for (int a = 0; a < 4; a++) {
          out[size_t(4 * i + a)] = 0;
          for (int b = 0; b < 4; b++) out[size_t(4 * i + a)] += inv[size_t(16 * i + a * 4 + b)] * t[b];
        }
      }
    };
    auto dot = [](const std::vector<double>& a, const std::vector<double>& b) { double s = 0; for (size_t i = 0; i < a.size(); i++) s += a[i] * b[i]; return s; };
    precondition(r, z);
    p = z;
    double rz = dot(r, z), first = rz;
    for (int it = 0; it < 400 && rz > 1e-14 * first && rz > 0; it++) {
      for (size_t i = 0; i < m; i++) q[i] = 1e-9 * p[i];
      for (auto& w : rows) {
        double s = 0;
        for (int i = 0; i < w.n; i++) s += w.k[i] * p[size_t(w.at[i])];
        for (int i = 0; i < w.n; i++) q[size_t(w.at[i])] += w.k[i] * s;
      }
      double a = rz / dot(p, q);
      if (!std::isfinite(a)) break;
      for (size_t i = 0; i < m; i++) { x[i] += a * p[i]; r[i] -= a * q[i]; }
      precondition(r, z);
      double next = dot(r, z), b = next / rz;
      rz = next;
      for (size_t i = 0; i < m; i++) p[i] = z[i] + b * p[i];
    }
    double biggest = 0;
    for (int i = 0; i < n; i++) {
      Node& a = nodes[size_t(i)];
      a.yaw += x[size_t(4 * i)];
      a.p = {a.p.x + x[size_t(4 * i + 1)], a.p.y + x[size_t(4 * i + 2)], a.p.z + x[size_t(4 * i + 3)]};
      biggest = std::max(biggest, std::fabs(x[size_t(4 * i + 1)]) + std::fabs(x[size_t(4 * i + 3)]));
    }
    if (pass >= 4 && biggest < 0.002) break;
  }
}

bool Track::located(int node) const {
  // Follow segments joined by loops until one with a position is found.
  if (node < 0 || size_t(node) >= nodes.size()) return false;
  std::vector<int> todo{nodes[size_t(node)].segment};
  for (size_t i = 0; i < todo.size(); i++) {
    for (auto& f : fixes) if (nodes[size_t(f.node)].segment == todo[i]) return true;
    for (auto& l : loops) {
      int a = nodes[size_t(l.a)].segment, b = nodes[size_t(l.b)].segment;
      for (auto& q : {std::make_pair(a, b), std::make_pair(b, a)})
        if (q.first == todo[i] && std::find(todo.begin(), todo.end(), q.second) == todo.end()) todo.push_back(q.second);
    }
  }
  return false;
}

float Track::error(int node) const {
  // Information from every fix, weakened by the drift on the way to it. GPS fixes close in
  // time share the same error, so each 45 seconds count once.
  const Node& n = nodes[size_t(node)];
  double info = 0, best = 1e9;
  long slot = -1;
  double inSlot = 0;
  for (auto& f : fixes) {
    const Node& m = nodes[size_t(f.node)];
    if (m.segment != n.segment && loops.empty()) continue;
    double drift = 0.008 * std::fabs(m.walked - n.walked);
    double k = 1 / (double(f.h) * f.h + drift * drift);
    best = std::min(best, double(f.h));
    if (f.known || f.h < 0.1f) { info += k; continue; }
    long t = long(m.time / 45);
    if (t != slot) { info += inSlot; inSlot = 0; slot = t; }
    inSlot = std::max(inSlot, k);
  }
  info += inSlot;
  if (info <= 0) return 1e9f;
  // Reflections from buildings do not average out completely.
  return float(std::max(std::sqrt(1 / info), best > 0.1 ? 0.5 * best : 0.8 * best));
}

float Track::checkError(size_t i) const {
  Track t = *this;
  Fix f = t.fixes[i];
  t.fixes.erase(t.fixes.begin() + long(i));
  t.solve();
  if (!t.located(f.node)) return 1e9f;
  D3 p = t.toEarth(f.node, f.at);
  return float(std::hypot(p.x - f.p.x, p.z - f.p.z));
}
