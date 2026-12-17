// SPDX-License-Identifier: Apache-2.0
// The app's memory: the map being scanned, all saved places, and the logic that works out
// where the phone is. Pure C++, no Android or OpenGL.
#pragma once
#include <string>
#include <vector>
#include "fusion.h"
#include "objects.h"
#include "surfaces.h"

struct World {
  ReconMap map;               // dots: used for finding rooms, objects and openings
  Fusion solid;               // the surface that is shown, measured and exported
  std::vector<Keyframe> views;
  std::vector<Room> rooms;
  std::vector<Item> items;
  Surfaces surf;              // walls, doors, windows, mirrors
  float scale = 1;            // correction found by sound
  bool scaleChecked = false;
  int nextRoom = 1, nextItem = 1;
  std::string file;           // empty until first saved
};

class Mapper {
 public:
  Mapper();
  World world;                // what is being scanned and shown
  bool scanning = true;

  // folder for saved places; reads what was remembered before
  void open(const std::string& folder);
  void beginSession();        // the camera (re)started: positions must be checked again
  bool save();                // remember the current place

  // pose is camera-to-session. gray may have px == null, soft may have depth == null.
  // colour may be null; its pose is filled in here.
  void onFrame(const DepthFrame& depth, const GrayImage& gray, const M4& pose, double now,
               const DepthFrame& soft = DepthFrame(), FarFrame* colour = nullptr);
  // A point on a flat surface found by ARCore, in session coordinates.
  void flatPoint(V3 p, V3 n) { world.surf.flatPoint(transform(toMap, p), turnToMap(n)); }

  // --- light and sound probes for doors, windows and mirrors ---
  bool wantsBlink() const;    // blinking the lamp now would settle something
  void onBlink(const GrayImage& off, const M4& offPose, const GrayImage& on, const M4& onPose);
  float echoTarget() const;   // distance to an opening worth listening at, or 0
  void onEcho(float metres, bool loud);  // 0 = nothing heard
  void setSun(V3 sessionDirection) { sun_ = sessionDirection; }  // y <= 0 switches it off
  bool sunPatchCut() const { return sunCut_ && here != 0; }  // ask to show the whole patch
  bool sunChecked() const { return sunFixes_ >= 2; }

  // What the camera model recognised in the picture taken at pose.
  void onDetections(const std::vector<Detection>& found, const GrayImage& camera, const M4& pose);

  // --- marking and questions ---
  void startMarking() { marks_.clear(); marking_ = here != 0; }
  bool marking() const { return marking_; }
  size_t marks() const { return marks_.size(); }
  const std::vector<V3>& corners() const { return marks_; }
  bool markAt(V3 eye, V3 dir);               // a tap, in map coordinates
  int question() const;                      // 0 = none, -1 = kind of the marked area, else opening id
  void answer(int id, int kind);             // kind < 0: do not ask again

  std::vector<V3> estimated;                 // filled-in plain surfaces
  int estimatedVersion = 0;
  // Sparse fallback points, in session coordinates.
  // Only near ones: ARCore also tracks things hundreds of metres away, outside a window.
  void addSparse(V3 p, V3 eye) {
    if (scanning && !checking() && length(p - eye) < ReconMap::kMaxRange)
      world.map.addPoint(transform(toMap, p), ReconMap::kMinHits);
  }

  void forgetHere();          // delete the current place
  void forgetAll();
  void renameRoom(const std::string& name);

  M4 toMap;                   // session -> map transform
  int here = 0;               // current room id, 0 = unknown
  float knownShare = 0;       // part of the view that is already scanned
  bool recognised = false;    // matched a remembered place in this session
  bool checking() const { return checkUntil_ > 0; }
  bool moved = false;         // toMap jumped: measurements were moved by lastMove
  M4 lastMove;
  size_t savedPlaces() const { return library_.size(); }
  const Room* room() const;

 private:
  V3 turnToMap(V3 d) const { return transform(toMap, d) - V3{toMap.m[12], toMap.m[13], toMap.m[14]}; }
  const Opening* facing(float margin, float cosine) const;
  void useSun(const GrayImage& g, const DepthFrame& d, const M4& mapPose);
  void applyPanes();
  struct Saved { std::string file; std::vector<Keyframe> views; };
  void localise(double now);
  void adopt(int place, const M4& sessionToPlace);
  void updateRooms(V3 eye, double now);
  static bool writeWorld(const World& w, const std::string& path);
  static bool readWorld(const std::string& path, World* w, bool viewsOnly);

  std::string folder_;
  std::vector<Saved> library_;
  std::vector<std::string> obsolete_;  // merged places, deleted after the next save
  int epoch_ = 0;
  double now_ = 0, start_ = -1, checkUntil_ = 0, nextLook_ = 0, nextVanish_ = 0, nextRoom_ = 0, lastRemoval_ = -100,
         nextClean_ = 0;

  // A view being compared with remembered ones, a few per frame so drawing stays smooth.
  struct Search {
    bool active = false;
    std::vector<Feature> f;
    std::vector<V3> cloud;     // part of the depth frame, to check the result
    int place = -1;            // -1 = current map, otherwise index into library_
    size_t next = 0;
    std::vector<std::pair<int, std::pair<int, int>>> best;  // matches, place, view
  } search_;
  struct Guess { bool valid = false; int place = 0; M4 t; double time = 0; } guess_;
  V3 eye_{}, dir_{0, 0, -1};   // latest camera position and direction in the map
  bool eyeKnown_ = false;
  std::vector<V3> trail_;      // where the phone has been in this session
  V3 sun_{0, -1, 0};
  float sunTurn_ = 0;          // compass correction found from a sun patch
  int sunFixes_ = 0;
  double nextSun_ = 0, lastFrame_ = 0;
  V3 lastSession_{};           // camera position in the previous frame, session coordinates
  SunFloor floor_;
  bool sunCut_ = false;
  bool marking_ = false;
  int markSide_ = -1;
  std::vector<V3> marks_;
  struct Applied { int id, kind; float area; };
  std::vector<Applied> applied_;  // openings whose reflections were cleared
  size_t nextShape_ = 0;
  int skipped_ = 0;
  Room pending_;
  int pendingCount_ = 0;
};
