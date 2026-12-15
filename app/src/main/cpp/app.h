// Connects ARCore (camera, tracking, depth) and sound ranging to the scene.
#pragma once
#include <jni.h>
#include <mutex>
#include <string>
#include "arcore_c_api.h"
#include "autopilot.h"
#include "mapper.h"
#include "scene.h"
#include "sonar_io.h"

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
  // --- any thread ---
  std::string status();

 private:
  bool configure();
  void readDepth(const ArCamera* camera, double now);
  void readPicture(const ArCamera* camera, GrayImage* g);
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
  double nextPicture_ = 0;

  SonarIo sonar_;
  ScaleFit fit_;
  bool sound_ = false;
  float wall_ = 0, soundMetres_ = 0;
  double wallSteadySince_ = 0, lastEcho_ = 0;
  std::string soundNote_;

  std::mutex statusLock_;
  std::string status_ = "Starting...";
};
