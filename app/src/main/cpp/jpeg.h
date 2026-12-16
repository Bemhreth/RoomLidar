// SPDX-License-Identifier: Apache-2.0
// A small JPEG writer with GPS information, straight from the camera's own format.
#pragma once
#include <cstdint>
#include <string>
#include <vector>
#include "geo.h"

struct Yuv {                         // 4:2:0, tightly packed
  int width = 0, height = 0;         // even numbers
  std::vector<uint8_t> y, u, v;
};
struct PhotoInfo {
  bool located = false;
  LatLon at{};
  double error = 0;                  // metres
  double heading = -1;               // degrees from true north, -1 = unknown
  double unixTime = 0;
  int orientation = 1;               // EXIF: 1 upright, 6 turn right, 8 turn left, 3 upside down
};
std::vector<uint8_t> encodeJpeg(const Yuv& p, const PhotoInfo& info, int quality = 85);
std::vector<uint8_t> exifBlock(const PhotoInfo& info);  // the part that holds time and position
// Makes a rectangle unrecognisable by averaging large blocks.
void pixelate(Yuv* p, int x0, int y0, int x1, int y1);
