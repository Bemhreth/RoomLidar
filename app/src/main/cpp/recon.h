// SPDX-License-Identifier: Apache-2.0
// Room reconstruction: fuses depth frames into a voxel-filtered point cloud.
// Pure C++, no Android or OpenGL, so it can be tested on a PC.
#pragma once
#include <cstdint>
#include <cstdio>
#include <unordered_map>
#include <vector>
#include "mathx.h"

// A 16-bit depth image in millimetres, plus an optional 8-bit confidence image.
struct DepthFrame {
  const uint8_t* depth = nullptr;
  int depthRowStride = 0, depthPixelStride = 2;
  const uint8_t* conf = nullptr;
  int confRowStride = 0, confPixelStride = 1;
  int width = 0, height = 0;
  float fx = 0, fy = 0, cx = 0, cy = 0;  // intrinsics at depth-image resolution

  int mm(int u, int v) const {
    uint16_t d;
    memcpy(&d, depth + (size_t)v * depthRowStride + (size_t)u * depthPixelStride, 2);
    return d;
  }
  int confidence(int u, int v) const {
    return conf ? conf[(size_t)v * confRowStride + (size_t)u * confPixelStride] : 255;
  }
};

struct MapPoint { float x, y, z, hits; };  // uploaded to the GPU as-is

// Gravity-aligned box around the scan. Corners are ordered so that bit 0 = length
// side, bit 1 = height side, bit 2 = width side.
struct RoomBox {
  bool valid = false;
  float length = 0, width = 0, height = 0;
  float minY = 0, maxY = 0;
  V3 corner[8]{};
  V3 centre{};
};

// General helpers shared with the mapper.
uint64_t gridKey(V3 p, float size);
V3 transform(const M4& m, V3 p);

class ReconMap {
 public:
  static constexpr float kVoxel = 0.025f;      // 2.5 cm grid
  static constexpr float kMinRange = 0.20f;    // metres
  static constexpr float kMaxRange = 6.0f;
  static constexpr int kMinConfidence = 100;   // 0..255
  static constexpr float kMinHits = 3;         // sightings before a point is trusted
  static constexpr size_t kMaxPoints = 2000000;
  static constexpr size_t kBlock = 4096;       // GPU upload granularity
  static constexpr float kCell = 0.10f;        // "already scanned" memory, 10 cm cells
  static constexpr float kDone = 260;          // evidence needed to call a cell finished

  struct Cell { float quality = 0; uint8_t missing = 0; };
  struct Seen { int valid = 0, known = 0; };   // pixels with depth / already scanned

  ReconMap();
  void clear();

  // Adds a depth frame taken from the given camera-to-world pose. The camera uses
  // the OpenGL convention: +X image right, +Y up, looking along -Z.
  // Surfaces that were already scanned well are skipped.
  Seen integrate(const DepthFrame& f, const M4& pose);
  // Forgets surfaces the camera now clearly sees through, such as a moved chair.
  // Returns the number of removed points. Call about twice a second.
  // Cleaning the point list is slow, so it only happens when flush is set.
  size_t removeVanished(const DepthFrame& f, const M4& pose, bool flush);
  // Forgets everything for which inside(point) is true.
  template <class F> void erase(F inside) {
    std::vector<uint8_t> drop(points_.size());
    for (size_t i = 0; i < points_.size(); i++) {
      V3 p{points_[i].x, points_[i].y, points_[i].z};
      drop[i] = inside(p);
      if (drop[i]) cells_.erase(gridKey(p, kCell));
    }
    compact(drop);
  }
  // Adds another map, moved by the given transform.
  void absorb(const ReconMap& other, const M4& toThis);
  size_t trusted() const {                     // points confirmed by several sightings
    size_t n = 0;
    for (auto& p : points_) n += p.hits >= kMinHits;
    return n;
  }
  bool known(V3 p) const;                      // scanned well at this spot
  bool measured(V3 p, V3 normal) const;        // a real surface at this spot of a wall
  bool near(V3 p) const;                       // any surface in or next to this cell
  bool write(FILE* f) const;
  bool read(FILE* f);
  void addPoint(V3 p, float weight);

  const std::vector<MapPoint>& points() const { return points_; }
  // Mirrors and windows: nothing seen through them is added to the map.
  struct Pane { V3 o, u, n; float length, height; };
  std::vector<Pane> panes;

  std::vector<uint8_t>& dirtyBlocks() { return dirty_; }
  void markAllDirty() { dirty_.assign(points_.size() / kBlock + 1, 1); }
  bool full() const { return points_.size() >= kMaxPoints; }

  // Nearest mapped surface along a ray (dir must be unit length).
  bool pick(V3 origin, V3 dir, V3* out) const;
  RoomBox estimateRoom() const;
  bool writePly(FILE* f, float scale = 1) const;

 private:
  void prune();
  size_t pruneAt_ = 250000;
  std::vector<MapPoint> points_;
  std::vector<uint64_t> keys_;     // voxel key of each point
  std::vector<uint32_t> table_;    // open-addressing hash: point index + 1, 0 = empty
  std::vector<uint8_t> dirty_;
  std::unordered_map<uint64_t, Cell> cells_;
  std::vector<V3> fresh_;
  std::vector<uint64_t> gone_;
  void compact(const std::vector<uint8_t>& drop);
};


// Median depth in metres around the image centre, or 0 when there is no reading.
float centreDistance(const DepthFrame& f);

// If the camera faces a flat surface squarely (within about 10 degrees), returns the
// straight-line distance to it in metres; otherwise 0. Used to pair with sound readings.
float facingWall(const DepthFrame& f);
