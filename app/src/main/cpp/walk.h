// SPDX-License-Identifier: Apache-2.0
// Runs a walk: decides when to take photos, measures far points and writes files in the
// background, and hides people and vehicles in the photos.
#pragma once
#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include "detector.h"
#include "survey.h"

struct CameraShot {            // one full camera picture
  Yuv picture;
  GrayImage lens;              // size and lens values; px unused
  M4 pose{};
};

class Walk {
 public:
  ~Walk();
  bool start(const std::string& folder, double unixTime, double now);
  void finish();               // writes everything in the background
  bool finishing() const { return finishing_; }
  bool finished();             // true once, when all files are written
  void clearFar() { last_.clear(); }
  void interrupted() { survey.interrupted(); last_.clear(); pending_.clear(); }
  bool active() const { return survey.active() && !finishing_; }

  // Every camera frame. Returns the current anchor.
  void onPose(const M4& pose, double now);
  bool wantsPicture(double now) const { return now >= nextPicture_; }
  void onPicture(CameraShot&& s, const DepthFrame& depth, double now);
  void onDepth(const DepthFrame& f, const M4& pose);
  // Feeds photos to the object model one strip at a time; call every frame.
  void hidePeople(Detector& d);
  void photoNow() { photoWanted_ = true; }
  void setHeat(int level) { heat_ = level; }  // Android's thermal status, 0 = cool
  int heat() const { return heat_; }

  Survey survey;

 private:
  struct Pending { Yuv picture; GrayImage lens; M4 pose; Survey::Photo info; int strip = 0; bool sent = false; double since = 0; };
  void run();
  void work(std::function<void()> job);

  std::deque<std::shared_ptr<FarFrame>> last_;  // recent pictures, about a metre apart
  std::deque<Pending> pending_;
  M4 pose_{};
  V3 lastPhoto_{}, lastPhotoDir_{}, lastView_{};
  double nextPicture_ = 0, nextLook_ = 0, nextSave_ = 0, lastPhotoAt_ = -100;
  std::atomic<bool> finishing_{false}, written_{false};
  bool photoWanted_ = false, anyPhoto_ = false;
  int photoCount_ = 0, heat_ = 0;

  std::thread thread_;
  std::mutex lock_;
  std::condition_variable wake_;
  std::deque<std::function<void()>> jobs_;
  bool quit_ = false;
  int running_ = 0;
  struct Found { int node; std::vector<FarPoint> points; };
  std::vector<Found> found_;
};
