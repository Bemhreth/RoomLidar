// SPDX-License-Identifier: Apache-2.0
// Runs the object recognition model (MobileDet SSD, trained on COCO) on its own thread.
#pragma once
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>
#include "objects.h"

struct TfLiteModel;
struct TfLiteInterpreter;

// The camera picture in colour, as ARCore delivers it.
struct ColourImage {
  const uint8_t *y = nullptr, *u = nullptr, *v = nullptr;
  int width = 0, height = 0, yStride = 0, uvStride = 0, uvStep = 1;
};
constexpr int kModelSize = 320;
// Scales the picture to the model's input, turned so that up is up.
// (ux, uy) is the picture direction that points up in the real world.
// from and to cut a horizontal strip out of the upright picture, 0 = top, 1 = bottom.
void prepareInput(const ColourImage& c, float ux, float uy, std::vector<uint8_t>* rgb, float from = 0, float to = 1);
// Converts a model box (ymin, xmin, ymax, xmax, 0..1) back to camera pixels.
void boxToCamera(const float b[4], int w, int h, float ux, float uy, Detection* d, float from = 0, float to = 1);

class Detector {
 public:
  ~Detector();
  bool load(const void* data, size_t size);
  bool loaded() const { return loaded_; }
  bool ready() const { return loaded_ && !busy_; }
  // Copies the picture and starts working on it.
  void submit(const ColourImage& c, const GrayImage& camera, const M4& pose, float from = 0, float to = 1);
  // Returns true once per finished picture.
  bool poll(std::vector<Detection>* found, GrayImage* camera, M4* pose);

 private:
  void run();
  std::vector<char> file_;
  TfLiteModel* model_ = nullptr;
  TfLiteInterpreter* net_ = nullptr;
  std::thread thread_;
  std::mutex lock_;
  std::condition_variable wake_;
  std::atomic<bool> busy_{false}, done_{false}, quit_{false}, loaded_{false};
  std::vector<uint8_t> input_;
  std::vector<Detection> found_;
  GrayImage camera_;
  M4 pose_{};
  float ux_ = 0, uy_ = -1, from_ = 0, to_ = 1;
};
