// SPDX-License-Identifier: Apache-2.0
// Surface reconstruction. All depth pictures are averaged into one signed distance field
// (how far is each spot from the nearest surface?), and the surface is where it crosses zero.
// Errors cancel out instead of piling up as loose dots. Pure C++, no Android or OpenGL.
#pragma once
#include <cstdio>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include "far.h"
#include "recon.h"

// A depth picture with unusable pixels removed, ready for fusion.
struct CleanDepth {
  int width = 0, height = 0;
  float fx = 0, fy = 0, cx = 0, cy = 0;
  std::vector<float> z;        // metres, 0 = nothing
  std::vector<float> weight;   // trust, about 0..1
  std::vector<float> slant;    // how squarely the surface is seen, 0..1
  std::vector<uint8_t> guess;  // filled from ARCore's smoothed depth
};
// soft may have depth == null. Pixels seen through a pane (mirror, window) are dropped.
CleanDepth cleanDepth(const DepthFrame& raw, const DepthFrame& soft, const M4& pose, const std::vector<ReconMap::Pane>& panes);

struct MeshVertex { float x, y, z; int8_t n[4]; uint8_t c[4]; };  // c[3]: 255 measured, less = guessed
struct MeshChunk {
  std::vector<MeshVertex> v;
  std::vector<uint16_t> i;
  int version = 0;
};

class Fusion {
 public:
  static constexpr float kVoxel = 0.04f;
  static constexpr float kBand = 0.12f;          // the field is kept this close to surfaces
  static constexpr size_t kMaxBlocks = 16000;    // 64 MB, about eight rooms

  void clear();
  bool empty() const { return blocks_.empty(); }
  bool full() const { return blocks_.size() >= kMaxBlocks; }
  size_t blocks() const { return blocks_.size(); }

  // Lines a new picture up with the surface so far. Finds a small shift, a turn about the
  // vertical axis and an error in the picture's depth scale. Returns false if unsure.
  bool align(const CleanDepth& d, const M4& pose, M4* correction, float* depthScale) const;
  // colour may be null.
  void integrate(const CleanDepth& d, const M4& pose, float depthScale, const FarFrame* colour);
  void absorb(const Fusion& other, const M4& toThis);
  template <class F> void erase(F inside) {
    for (auto& b : blocks_)
      for (int k = 0; k < 512; k++) {
        Voxel& v = b.v[k];
        if (v.w && inside(centre(b, k))) { v = Voxel(); touch(b); }
      }
  }

  // Rebuilds up to `budget` changed pieces of the surface; those near the eye come first.
  void remesh(int budget, V3 eye);
  const std::unordered_map<uint64_t, MeshChunk>& chunks() const { return chunks_; }
  size_t triangles() const;
  bool covers(V3 p) const;                       // is there surface data here?
  // First surface along a ray (unit direction), up to 8 m.
  bool pick(V3 origin, V3 dir, V3* hit) const;

  bool write(FILE* f) const;
  bool read(FILE* f);
  bool writePly(FILE* f, float scale) const;

 private:
  struct Voxel { int16_t d = 0; uint16_t w = 0; uint8_t rgb[3] = {}, cw = 0; };  // w in 1/64
  struct Block { int x, y, z; Voxel v[512]; };
  static constexpr float kUnit = 64, kMaxWeight = 40, kMaxGuess = 3;

  static uint64_t key(int x, int y, int z) {
    return (uint64_t(x + (1 << 20)) & 0x1FFFFF) | (uint64_t(y + (1 << 20)) & 0x1FFFFF) << 21 | (uint64_t(z + (1 << 20)) & 0x1FFFFF) << 42;
  }
  static V3 centre(const Block& b, int k) {
    return {(b.x * 8 + (k & 7) + 0.5f) * kVoxel, (b.y * 8 + (k >> 3 & 7) + 0.5f) * kVoxel, (b.z * 8 + (k >> 6) + 0.5f) * kVoxel};
  }
  void touch(const Block& b);
  Block* find(int x, int y, int z);
  const Voxel* voxel(int x, int y, int z) const;
  // Field value in metres and its direction at a point; false where too little is known.
  bool sample(V3 p, float* d, V3* gradient) const;
  void buildChunk(int rx, int ry, int rz, MeshChunk* out) const;

  std::vector<Block> blocks_;
  std::unordered_map<uint64_t, uint32_t> index_;
  std::unordered_set<uint64_t> dirty_;            // changed pieces, 4 x 4 x 4 blocks each
  std::unordered_map<uint64_t, MeshChunk> chunks_;
  static int version_;                           // never repeats, also across maps
};
