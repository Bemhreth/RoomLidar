// SPDX-License-Identifier: Apache-2.0
// Walls, floors and ceilings as surfaces: fills in plain areas the depth camera cannot
// measure and finds the openings in them: doors, windows and mirrors. Pure C++.
#pragma once
#include <string>
#include <vector>
#include "light.h"

enum Kind { kUnknown = 0, kDoor = 1, kWindow = 2, kMirror = 3, kSolid = 4 };
const char* kindName(int kind);

// One side of a room, divided into 10 cm cells.
struct Panel {
  static constexpr float kCell = 0.1f;
  struct Cell {
    uint8_t blank = 0;    // looked at, but no usable depth
    uint8_t through = 0;  // the camera saw something well behind the surface
    uint8_t shiny = 0;    // our lamp or the sun was reflected here
    uint8_t agrees = 0;   // weaker evidence for a flat surface: ARCore planes, lamp glow
  };
  int room = 0, side = 0;  // sides 0-3 are walls, 4 floor, 5 ceiling
  V3 o, u, v, n;
  int nu = 0, nv = 0;
  std::vector<Cell> cell;

  V3 at(int i, int j) const { return o + u * ((i + 0.5f) * kCell) + v * ((j + 0.5f) * kCell); }
  Cell* find(V3 p, float tolerance);
  bool wall() const { return side < 4; }
  Wall shape() const { return {o, u, n, nu * kCell, nv * kCell}; }
};

struct Opening {
  int id = 0, room = 0;
  Wall w;                  // place and size
  int kind = kUnknown;
  float sure = 0;
  bool user = false, asked = false;
  // Clues collected so far.
  float copy = 0;          // share of things behind it that are a flipped copy of the room
  int copied = 0;          // how many of those points are not plain walls
  int echo = 0, silent = 0;        // sound: something solid there / nothing there
  int glassSpot = 0, mirrorSpot = 0, noSpot = 0;  // lamp or sun reflections
  int sunPatch = 0, strayPatch = 0, tv = 0;
  bool walked = false, roomBehind = false;

  V3 corner(int i) const { return w.o + w.u * (i & 1 ? w.length : 0) + V3{0, i & 2 ? w.height : 0, 0}; }
  // Where the line a-b passes the opening's plane, if inside it (grown by margin).
  bool crosses(V3 a, V3 b, float margin = 0) const;
  bool faces(V3 p, float margin) const;  // the point on the plane nearest to p is inside
  float distance(V3 p) const { return dot(p - w.o, w.n); }
  void judge(float floorY);
};

class Surfaces {
 public:
  std::vector<Panel> panels;
  std::vector<Opening> openings;
  int nextOpening = 1;

  void sync(const Room& r);                 // room found or its size refined
  void dropRoom(int room);
  // soft may be empty: ARCore's smoothed depth, which is guessed where texture is missing.
  void observe(int room, const DepthFrame& f, const DepthFrame& soft, const M4& pose);
  void flatPoint(V3 p, V3 n);               // a point on a flat surface reported by ARCore
  void glow(int room, const ReconMap& map, const GrayImage& off, const M4& offPose,
            const GrayImage& on, const M4& onPose);
  void shiny(int room, V3 eye, V3 dir, V3 normal, float degrees);
  void findOpenings(const Room& r, const ReconMap& map, const std::vector<Room>& rooms, V3 eye);
  void mark(const Room& r, const V3 corner[4], int side, int kind);
  // Points of plain areas that are very likely flat, 5 cm apart.
  std::vector<V3> estimated(const ReconMap& map) const;
  Opening* byId(int id);
  void move(const M4& t);
  bool write(FILE* f) const;
  bool read(FILE* f);
};
