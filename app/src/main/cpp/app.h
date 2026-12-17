// SPDX-License-Identifier: Apache-2.0
// Connects ARCore (camera, tracking, depth) and sound ranging to the scene.
#pragma once
#include <jni.h>
#include <mutex>
#include <string>
#include "arcore_c_api.h"
#include <atomic>
#include "autopilot.h"
#include "detector.h"
#include "mapper.h"
#include "scene.h"
#include "sonar_io.h"
#include "walk.h"

class App {
 public:
  App() { scene.world = &mapper.world; }
  // --- called on the UI thread while the GL thread is paused ---
  enum Resume { kReady = 0, kInstalling = 1, kFailed = 2 };
  int resume(JNIEnv* env, jobject context, jobject activity, const std::string& folder);
  void pause();
  // --- called on the GL thread ---
  void surfaceCreated();
  void surfaceChanged(int rotation, int w, int h);
  void drawFrame();
  void command(int id);
  void setSound(bool on);
  bool save(int fd);
  void setMicAllowed(bool ok) { mic_ = ok; }
  Mapper mapper;
  Scene scene;
  void tap(float x, float y);
  void answer(int id, int kind) { mapper.answer(id, kind); question_ = 0; }
  bool loadModel(const void* data, size_t size) { return detector_.load(data, size); }
  void setPlace(double lat, double lon) { lat_ = lat; lon_ = lon; placeKnown_ = true; }
  // Android's rotation vector and the local magnetic declination in radians.
  void compass(const float q[4], float declination);
  // --- walking mode ---
  bool startWalk(const std::string& folder, double unixTime);
  void stopWalk();
  void gps(LatLon at, float h, float v, bool external, double age);
  void setTagKind(int kind) { tagKind_ = kind; }
  void setSurface(int kind) { if (walk.active()) walk.survey.surface(kind); }
  void undoTag() { if (walk.active()) walk.survey.undoTag(); }
  void photoNow() { walk.photoNow(); }
  void nameTag(int i, const std::string& name);
  void knownPoint(int i, LatLon at, bool hasHeight, bool use);
  void setHeat(int level) { walk.setHeat(level); }
  Walk walk;
  // --- any thread ---
  int walkState() const { return walkState_; }   // 0 rooms, 1 walking, 2 writing files
  int nameFor() { return nameFor_.exchange(0); }  // tag + 1 that needs a name, -(tag + 1) a known point
  int question() const { return question_; }
  std::string status();

 private:
  bool configure();
  void walkFrame(const ArCamera* camera, double now);
  bool grabShot(const ArCamera* camera, const M4& pose, CameraShot* s);
  void pickCamera(bool sharp);
  void placeTag(float x, float y);
  void leaveWalk();
  void readDepth(const ArCamera* camera, double now);
  void readPicture(const ArCamera* camera, GrayImage* g, const M4* pose = nullptr);
  void readPlanes();
  void blink(const ArCamera* camera, const M4& pose, double now);
  void updateSun();
  void setLight(bool on);
  std::string describe() const;
  void readSparsePoints();
  void updateSound(float wall, double now);
  void setStatus(const std::string& s);

  ArSession* session_ = nullptr;
  ArFrame* frame_ = nullptr;
  bool installAsked_ = false, sessionRunning_ = false;
  bool depthOk_ = false, torch_ = false, opened_ = false, mic_ = false;
  bool texturePending_ = true, geometryPending_ = true;
  int rotation_ = 0, w_ = 1, h_ = 1;
  int64_t lastDepth_ = 0, lastCloud_ = 0;
  double lastRoom_ = 0;
  float uv_[8] = {};
  bool uvValid_ = false;
  M4 view_{}, proj_{};

  Autopilot autopilot_;
  Autopilot::In senses_;
  std::vector<uint8_t> picture_;
  FarFrame colour_;            // the latest picture in colour, for the surface
  bool colourNew_ = false;
  double nextPicture_ = 0, nextPlanes_ = 0, nextSun_ = 0, nextDetect_ = 0;
  std::atomic<int> question_{0};

  // Two pictures with the lamp in different states, to find reflections of our own light.
  struct Blink {
    bool active = false, lampFirst = false;
    double due = 0, next = 0;
    std::vector<uint8_t> px;
    GrayImage g;
    M4 pose{};
  } blink_;

  World walkWorld_;             // points shown while walking
  std::vector<Scene::Pin> pins_;
  std::atomic<int> walkState_{0}, nameFor_{0};
  int tagKind_ = -1;
  double nextWalkDepth_ = 0, nextPins_ = 0, nextNorth_ = 0, lostSince_ = 0;
  std::string tagNote_;

  Detector detector_;
  bool placeKnown_ = false;
  double lat_ = 0, lon_ = 0;
  V3 east_{}, north_{};        // in session coordinates, averaged
  float sunHeight_ = -1;
  float wallLoudness_ = 0;     // how loud a solid wall answers on this phone

  SonarIo sonar_;
  ScaleFit fit_;
  bool sound_ = false;
  float wall_ = 0, soundMetres_ = 0;
  double wallSteadySince_ = 0, lastEcho_ = 0;
  std::string soundNote_;

  std::mutex statusLock_;
  std::string status_ = "Starting...";
};
