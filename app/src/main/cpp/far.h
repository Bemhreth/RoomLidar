// SPDX-License-Identifier: Apache-2.0
// Distances beyond the depth camera's reach, by comparing pictures taken metres apart.
#pragma once
#include <vector>
#include "places.h"

struct FarFrame {
  GrayImage g;                 // g.px points into y
  std::vector<uint8_t> y, u, v;  // brightness, and colour at half size
  M4 pose{};                   // camera to session
  int node = 0;
};
struct FarPoint { V3 p; float error; uint8_t r, gr, b; };

// Measures points of frame a using b, taken some metres away, and checks them in c.
std::vector<FarPoint> measureFar(const FarFrame& a, const FarFrame& b, const FarFrame& c, float nearest, float farthest);
// Sideways distance between two camera positions as seen along the view of a.
float sideways(const M4& a, const M4& b);
void pixelColour(const FarFrame& f, int x, int y, uint8_t rgb[3]);
