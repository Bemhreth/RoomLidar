// SPDX-License-Identifier: Apache-2.0
// Walking mode: everything collected on one walk, and the files made from it.
#pragma once
#include <deque>
#include <string>
#include <vector>
#include "far.h"
#include "jpeg.h"
#include "track.h"

// Keep the order in step with TAGS in MainActivity.
enum TagKind { tBump, tPothole, tWidth, tCrossing, tJunction, tTrafficLight, tSign, tLamp, tDrain, tBarrier, tBusStop,
               tSidewalk, tEntrance, tShop, tOther, tKnown, kTags };
const char* tagKey(int kind);       // as written to the map file
bool tagHasName(int kind);

class Survey {
 public:
  struct Tag {
    int kind, node;
    V3 at, at2;                     // session coordinates; at2 only for a width
    float error;                    // how exactly it was pointed at
    double time;
    std::string name;
    bool gone = false, check = false;  // check: a known point used only to test the result
    int fix = -1;
    D3 truth{};
  };
  struct Photo { std::string file; int node; V3 at; float heading, pitch; double time; int orientation; bool blurred; float lens[4] = {}; M4 pose{}; };
  struct Surface { float walked; int kind; };  // road surface from here on

  void begin(const std::string& folder, double unixTime, double now);
  bool active() const { return !folder_.empty(); }
  const std::string& folder() const { return folder_; }
  void end() { folder_.clear(); }

  void interrupted() { broken_ = true; }            // tracking may have jumped
  int pose(const M4& pose, double now);             // every frame; returns the current anchor or -1
  void gps(LatLon at, float h, float v, bool external, double when);
  void north(V3 east);                              // true east in session coordinates
  void depth(const DepthFrame& f, const FarFrame* colour, const M4& pose);
  bool add(V3 p, int node, const uint8_t rgb[3], float error, bool sure);
  void view(std::vector<Feature> f, const M4& pose);  // looks for loops
  bool search();                                    // a small step of that; true when a loop was found

  // Where a ray hits the ground, or nothing within reach.
  bool hitGround(V3 eye, V3 dir, V3* p, float* error) const;
  int tag(int kind, V3 at, float error, double now);  // index, or -1 if the second point is awaited
  bool awaitingSecond() const { return first_; }
  void knownPoint(int tag, LatLon at, bool hasHeight, bool use);
  void undoTag();
  void surface(int kind);
  void photo(const Photo& p) { photos.push_back(p); }
  PhotoInfo photoInfo(const Photo& p) const;

  void solve(double now);
  bool write(bool points) const;                    // all files of this walk
  std::string summary() const;                      // for the screen

  Track track;
  std::vector<Tag> tags;
  std::vector<Photo> photos;
  std::vector<Surface> surfaces;
  LocalFrame frame;
  std::vector<V3> fresh;                            // new trusted points since last read, for drawing
  bool newSegment = false;                          // what was drawn no longer fits
  V3 toSession(D3 p) const;                         // earth -> current session
  int node() const { return int(track.nodes.size()) - 1; }
  size_t pointCount() const { return trusted_; }

 private:
  struct Point { V3 off; int node; float error; uint8_t rgb[3], hits; };
  struct View { int node; Keyframe k; };
  bool writeMap() const;
  bool writeLas() const;
  bool writePhotos() const;
  bool writeReport() const;
  const char* source() const;

  std::string folder_;
  double startUnix_ = 0, startSteady_ = 0, lastFix_ = -100;
  float lastError_ = 0;
  bool broken_ = true, first_ = false, externalGps_ = false;
  V3 firstPoint_{}, eye_{};
  V3 east_{};
  std::deque<std::pair<double, V3>> trail_;
  std::vector<float> ground_;                       // session height of the ground per anchor
  std::vector<Point> points_;
  std::vector<uint64_t> keys_;
  std::vector<uint32_t> table_;
  size_t trusted_ = 0;
  std::vector<View> views_;
  struct { bool active = false; std::vector<Feature> f; size_t next = 0; int node = 0; V3 eye; int best = 0; size_t at = 0; } look_;
  double nextSolve_ = 0;
  size_t solvedFixes_ = 0, solvedLoops_ = 0;
};
