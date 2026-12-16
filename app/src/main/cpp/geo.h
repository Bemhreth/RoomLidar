// SPDX-License-Identifier: Apache-2.0
// Earth coordinates. Local frame: x = east, y = up, z = south, in metres around an origin.
#pragma once
#include <cmath>

struct D3 { double x, y, z; };
struct LatLon { double lat, lon, alt; };  // degrees, degrees, metres above the WGS84 ellipsoid

class LocalFrame {
 public:
  void set(LatLon origin);
  bool valid() const { return valid_; }
  D3 toLocal(LatLon g) const;
  LatLon toEarth(D3 p) const;

 private:
  bool valid_ = false;
  D3 o_{};              // origin, earth-centred
  double e_[3]{}, n_[3]{}, u_[3]{};
};

int utmZone(double lon);
void toUtm(LatLon g, int zone, double* east, double* north);
