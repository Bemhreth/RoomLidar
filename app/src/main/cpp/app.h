// Connects ARCore (camera, tracking, depth) and sound ranging to the scene.
#pragma once
#include <jni.h>
#include <mutex>
#include <string>
#include "arcore_c_api.h"
#include "scene.h"
#include "sonar_io.h"

class App {
 public:
  // --- called on the UI thread while the GL thread is paused ---
  enum Resume { kReady = 0, kInstalling = 1, kFailed = 2 };
  int resume(JNIEnv* env, jobject context, jobject activity);
  void pause();
  // --- called on the GL thread ---
  void surfaceCreated();
  void surfaceChanged(int rotation, int w, int h);
  void drawFrame();
  void command(int id);
  void setSound(bool on);
  bool save(int fd);
  Scene scene;
  // --- any thread ---
  std::string status();

 private:
  bool configure();
  void readDepth(const ArCamera* camera);
  void readSparsePoints();
  void updateSound(float wall, double now);
  void setStatus(const std::string& s);

  ArSession* session_ = nullptr;
  ArFrame* frame_ = nullptr;
  bool installAsked_ = false, sessionRunning_ = false;
  bool depthOk_ = false, scanning_ = true, torch_ = false;
  bool texturePending_ = true, geometryPending_ = true;
  int rotation_ = 0, w_ = 1, h_ = 1;
  int64_t lastDepth_ = 0, lastCloud_ = 0;
  double lastRoom_ = 0;
  float uv_[8] = {};
  bool uvValid_ = false;
  M4 view_{}, proj_{};

  SonarIo sonar_;
  ScaleFit fit_;
  bool sound_ = false;
  float wall_ = 0, soundMetres_ = 0;
  double wallSteadySince_ = 0, lastEcho_ = 0;
  std::string soundNote_;

  std::mutex statusLock_;
  std::string status_ = "Starting...";
};
