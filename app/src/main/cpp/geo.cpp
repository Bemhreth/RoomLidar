// SPDX-License-Identifier: Apache-2.0
#include "geo.h"

namespace {
const double kA = 6378137.0, kF = 1 / 298.257223563, kE2 = kF * (2 - kF), kRad = M_PI / 180;
D3 ecef(LatLon g) {
  double s = std::sin(g.lat * kRad), c = std::cos(g.lat * kRad), n = kA / std::sqrt(1 - kE2 * s * s);
  return {(n + g.alt) * c * std::cos(g.lon * kRad), (n + g.alt) * c * std::sin(g.lon * kRad), (n * (1 - kE2) + g.alt) * s};
}
}  // namespace

void LocalFrame::set(LatLon g) {
  o_ = ecef(g);
  double sp = std::sin(g.lat * kRad), cp = std::cos(g.lat * kRad), sl = std::sin(g.lon * kRad), cl = std::cos(g.lon * kRad);
  e_[0] = -sl; e_[1] = cl; e_[2] = 0;
  n_[0] = -sp * cl; n_[1] = -sp * sl; n_[2] = cp;
  u_[0] = cp * cl; u_[1] = cp * sl; u_[2] = sp;
  valid_ = true;
}
D3 LocalFrame::toLocal(LatLon g) const {
  D3 p = ecef(g);
  double d[3] = {p.x - o_.x, p.y - o_.y, p.z - o_.z};
  auto dot = [&](const double* a) { return a[0] * d[0] + a[1] * d[1] + a[2] * d[2]; };
  return {dot(e_), dot(u_), -dot(n_)};
}
LatLon LocalFrame::toEarth(D3 p) const {
  double x = o_.x + e_[0] * p.x + u_[0] * p.y - n_[0] * p.z, y = o_.y + e_[1] * p.x + u_[1] * p.y - n_[1] * p.z,
         z = o_.z + e_[2] * p.x + u_[2] * p.y - n_[2] * p.z, r = std::sqrt(x * x + y * y);
  double lat = std::atan2(z, r * (1 - kE2)), h = 0;
  for (int i = 0; i < 6; i++) {
    double s = std::sin(lat), n = kA / std::sqrt(1 - kE2 * s * s);
    h = r / std::cos(lat) - n;
    lat = std::atan2(z, r * (1 - kE2 * n / (n + h)));
  }
  return {lat / kRad, std::atan2(y, x) / kRad, h};
}

int utmZone(double lon) { return int(std::floor((lon + 180) / 6)) % 60 + 1; }

void toUtm(LatLon g, int zone, double* east, double* north) {  // Krueger series, sub-millimetre
  double n = kF / (2 - kF), A = kA / (1 + n) * (1 + n * n / 4 + n * n * n * n / 64);
  double al[3] = {n / 2 - 2 * n * n / 3 + 5 * n * n * n / 16, 13 * n * n / 48 - 3 * n * n * n / 5, 61 * n * n * n / 240};
  double lat = g.lat * kRad, dl = (g.lon - (zone * 6 - 183)) * kRad, e = std::sqrt(kE2);
  double t = std::sinh(std::atanh(std::sin(lat)) - e * std::atanh(e * std::sin(lat)));
  double xi = std::atan2(t, std::cos(dl)), eta = std::atanh(std::sin(dl) / std::sqrt(1 + t * t)), E = eta, N = xi;
  for (int j = 1; j <= 3; j++) {
    E += al[j - 1] * std::cos(2 * j * xi) * std::sinh(2 * j * eta);
    N += al[j - 1] * std::sin(2 * j * xi) * std::cosh(2 * j * eta);
  }
  *east = 500000 + 0.9996 * A * E;
  *north = 0.9996 * A * N + (g.lat < 0 ? 10000000 : 0);
}
