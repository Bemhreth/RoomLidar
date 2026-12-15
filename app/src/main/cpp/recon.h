// Room reconstruction: fuses depth frames into a voxel-filtered point cloud.
// Pure C++, no Android or OpenGL, so it can be tested on a PC.
#pragma once
#include <cstdint>
#include <cstdio>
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

class ReconMap {
 public:
  static constexpr float kVoxel = 0.02f;       // 2 cm grid
  static constexpr float kMinRange = 0.20f;    // metres
  static constexpr float kMaxRange = 6.0f;
  static constexpr int kMinConfidence = 100;   // 0..255
  static constexpr float kMinHits = 3;         // sightings before a point is trusted
  static constexpr size_t kMaxPoints = 1000000;
  static constexpr size_t kBlock = 4096;       // GPU upload granularity

  ReconMap();
  void clear();

  // Adds a depth frame taken from the given camera-to-world pose. The camera uses
  // the OpenGL convention: +X image right, +Y up, looking along -Z.
  void integrate(const DepthFrame& f, const M4& pose);
  void addPoint(V3 p, float weight);

  const std::vector<MapPoint>& points() const { return points_; }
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
};

// Median depth in metres around the image centre, or 0 when there is no reading.
float centreDistance(const DepthFrame& f);

// If the camera faces a flat surface squarely (within about 10 degrees), returns the
// straight-line distance to it in metres; otherwise 0. Used to pair with sound readings.
float facingWall(const DepthFrame& f);
