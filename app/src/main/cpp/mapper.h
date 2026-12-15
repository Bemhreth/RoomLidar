// The app's memory: the map being scanned, all saved places, and the logic that works out
// where the phone is. Pure C++, no Android or OpenGL.
#pragma once
#include <string>
#include <vector>
#include "places.h"

struct World {
  ReconMap map;
  std::vector<Keyframe> views;
  std::vector<Room> rooms;
  std::vector<Item> items;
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

  // pose is camera-to-session. gray may have px == null.
  void onFrame(const DepthFrame& depth, const GrayImage& gray, const M4& pose, double now);
  // Sparse fallback points, in session coordinates.
  void addSparse(V3 p) { if (scanning) world.map.addPoint(transform(toMap, p), ReconMap::kMinHits); }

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
  Room pending_;
  int pendingCount_ = 0;
};
