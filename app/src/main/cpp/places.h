// SPDX-License-Identifier: Apache-2.0
// Recognising places, rooms and objects. Pure C++, no Android or OpenGL.
#pragma once
#include <string>
#include <vector>
#include "recon.h"

struct GrayImage {
  const uint8_t* px = nullptr;
  int width = 0, height = 0, stride = 0;
  float fx = 0, fy = 0, cx = 0, cy = 0;
};

// A corner in the camera picture with its 3D position and a 256-bit description.
struct Feature { V3 p; uint64_t d[4]; };
std::vector<Feature> findFeatures(const GrayImage& g, const DepthFrame& depth, const M4& pose, float farthest = 5);

// A remembered view: where it was taken and what was seen there.
struct Keyframe {
  V3 eye, dir;
  double time = 0;
  int epoch = 0;              // camera session it was made in; 0 = loaded from storage
  std::vector<Feature> f;
};

// Finds the transform that maps query points onto a keyframe's points. Gravity is known,
// so only a turn about the vertical axis and a shift are unknown. Returns the inliers.
int matchView(const std::vector<Feature>& query, const Keyframe& k, M4* toMap);
int countMatches(const std::vector<Feature>& query, const Keyframe& k);

struct Box {                  // upright box turned by yaw about the vertical axis
  float yaw = 0, a0 = 0, a1 = 0, b0 = 0, b1 = 0, y0 = 0, y1 = 0;
  void toLocal(V3 p, float* a, float* b) const;
  bool contains(V3 p, float margin = 0) const;
  V3 centre() const { return corner(0, 0.5f); }
  V3 corner(int i, float mix = 0) const;  // i as in RoomBox; mix 0.5 = centre
  float length() const { return a1 - a0; }
  float width() const { return b1 - b0; }
  float height() const { return y1 - y0; }
  float volume() const { return length() * width() * height(); }
};
struct Room { int id = 0; std::string name; Box box; bool ceiling = false; };
struct Item {
  int id = 0, room = 0;
  Box box;
  int label = 0;              // see objects.h; 0 = not sure
  float sure = 0;
  float votes[16] = {};       // what the camera model called it, added up
  int seen = 0;               // how often the camera model could judge it
  float shape[16] = {};       // how well the 3D shape fits each label
};

// The walls around the given position, or false if they are not scanned yet.
bool findRoom(const ReconMap& map, V3 at, Room* out);
// Separate things standing in a room, such as tables and cupboards.
std::vector<Box> findItems(const ReconMap& map, const Room& room);
