// SPDX-License-Identifier: Apache-2.0
// What light tells us: reflections of the phone's own lamp and of the sun, and patches of
// sunlight on the floor. Pure C++, no Android or OpenGL.
#pragma once
#include <vector>
#include "places.h"

// Direction to the sun as (east, north, up). Good to a small fraction of a degree.
V3 sunDirection(double unixSeconds, double latitude, double longitude);

// A small, very bright dot in the picture.
struct Spot { V3 dir; float degrees; };  // direction from the camera, apparent width
std::vector<Spot> findSpots(const GrayImage& g, const M4& pose);

// Dots that are there with the lamp on and gone with it off: our own light coming back.
// They appear exactly where a shiny surface faces the phone.
std::vector<Spot> lampReflections(const GrayImage& off, const M4& offPose, const GrayImage& on, const M4& onPose);

// An upright rectangle: o is the lower corner, u runs along it, n points into the room.
struct Wall { V3 o, u, n; float length = 0, height = 0; };

// Remembers which 5 cm pieces of a room's floor are sunlit, over many pictures, because a
// patch of sunlight rarely fits into one.
class SunFloor {
 public:
  void look(const GrayImage& g, const DepthFrame& d, const M4& pose, const Box& room, int id, double now);
  // Bright patches whose whole outline has been seen. partial: there is one that has not.
  std::vector<std::vector<V3>> patches(bool* partial) const;

 private:
  V3 world(int a, int b) const;
  Box box_;
  int id_ = 0, na_ = 0, nb_ = 0;
  double since_ = 0;
  std::vector<int8_t> lit_;    // > 0 sunlit, < 0 shade, 0 not seen
};

// Follows a patch back along the sun's rays to the window it came through. Only the right
// sun azimuth turns the patch into an upright rectangle, so a wrong compass is corrected.
struct SunWindow { float u0, u1, v0, v1, fill, turn; };
bool traceToWindow(const std::vector<V3>& patch, V3 sun, float maxTurn, const Wall& w, SunWindow* out);
V3 turned(V3 d, float angle);  // rotate about the vertical axis
