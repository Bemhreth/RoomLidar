// SPDX-License-Identifier: Apache-2.0
#include "detector.h"
#include "log.h"

// TensorFlow Lite's C API. Only these functions are needed, so its headers are not.
extern "C" {
struct TfLiteInterpreterOptions;
struct TfLiteTensor;
TfLiteModel* TfLiteModelCreate(const void* data, size_t size);
void TfLiteModelDelete(TfLiteModel*);
TfLiteInterpreterOptions* TfLiteInterpreterOptionsCreate();
void TfLiteInterpreterOptionsDelete(TfLiteInterpreterOptions*);
void TfLiteInterpreterOptionsSetNumThreads(TfLiteInterpreterOptions*, int32_t);
TfLiteInterpreter* TfLiteInterpreterCreate(const TfLiteModel*, const TfLiteInterpreterOptions*);
void TfLiteInterpreterDelete(TfLiteInterpreter*);
int TfLiteInterpreterAllocateTensors(TfLiteInterpreter*);
int TfLiteInterpreterInvoke(TfLiteInterpreter*);
TfLiteTensor* TfLiteInterpreterGetInputTensor(const TfLiteInterpreter*, int32_t);
const TfLiteTensor* TfLiteInterpreterGetOutputTensor(const TfLiteInterpreter*, int32_t);
int32_t TfLiteInterpreterGetOutputTensorCount(const TfLiteInterpreter*);
int TfLiteTensorCopyFromBuffer(TfLiteTensor*, const void*, size_t);
void* TfLiteTensorData(const TfLiteTensor*);
size_t TfLiteTensorByteSize(const TfLiteTensor*);
}

bool Detector::load(const void* data, size_t size) {
  if (loaded_) return true;
  file_.assign(static_cast<const char*>(data), static_cast<const char*>(data) + size);  // must stay alive
  model_ = TfLiteModelCreate(file_.data(), file_.size());
  if (!model_) { LOGE("object model unreadable"); return false; }
  auto* o = TfLiteInterpreterOptionsCreate();
  TfLiteInterpreterOptionsSetNumThreads(o, 2);
  net_ = TfLiteInterpreterCreate(model_, o);
  TfLiteInterpreterOptionsDelete(o);
  if (!net_ || TfLiteInterpreterAllocateTensors(net_) != 0 || TfLiteInterpreterGetOutputTensorCount(net_) < 4 ||
      TfLiteTensorByteSize(TfLiteInterpreterGetInputTensor(net_, 0)) != size_t(kModelSize) * kModelSize * 3) {
    LOGE("object model does not fit");
    return false;
  }
  loaded_ = true;
  thread_ = std::thread(&Detector::run, this);
  return true;
}

Detector::~Detector() {
  if (thread_.joinable()) {
    { std::lock_guard<std::mutex> l(lock_); quit_ = true; }
    wake_.notify_one();
    thread_.join();
  }
  if (net_) TfLiteInterpreterDelete(net_);
  if (model_) TfLiteModelDelete(model_);
}

void Detector::submit(const ColourImage& c, const GrayImage& camera, const M4& pose, float from, float to) {
  if (!ready()) return;
  ux_ = pose.m[1];
  uy_ = -pose.m[5];
  if (ux_ * ux_ + uy_ * uy_ < 0.1f) return;  // looking straight up or down
  from_ = from;
  to_ = to;
  prepareInput(c, ux_, uy_, &input_, from, to);
  camera_ = camera;
  camera_.px = nullptr;
  pose_ = pose;
  { std::lock_guard<std::mutex> l(lock_); busy_ = true; }
  wake_.notify_one();
}

bool Detector::poll(std::vector<Detection>* found, GrayImage* camera, M4* pose) {
  if (!done_) return false;
  *found = found_;
  *camera = camera_;
  *pose = pose_;
  done_ = false;
  busy_ = false;
  return true;
}

void Detector::run() {
  for (;;) {
    {
      std::unique_lock<std::mutex> l(lock_);
      wake_.wait(l, [&] { return quit_ || (busy_ && !done_); });
      if (quit_) return;
    }
    found_.clear();
    TfLiteTensorCopyFromBuffer(TfLiteInterpreterGetInputTensor(net_, 0), input_.data(), input_.size());
    if (TfLiteInterpreterInvoke(net_) == 0) {
      const TfLiteTensor* t[4];
      for (int i = 0; i < 4; i++) t[i] = TfLiteInterpreterGetOutputTensor(net_, i);
      auto* boxes = static_cast<const float*>(TfLiteTensorData(t[0]));
      auto* classes = static_cast<const float*>(TfLiteTensorData(t[1]));
      auto* scores = static_cast<const float*>(TfLiteTensorData(t[2]));
      int n = int(TfLiteTensorByteSize(t[2]) / 4);
      for (int i = 0; i < n; i++) {
        Detection d{};
        d.label = labelFromCoco(int(classes[i]));
        // People and number plates are hidden in photos: better one too many.
        if (scores[i] < (d.label >= lPerson ? 0.25f : 0.45f)) continue;
        d.score = scores[i];
        if (d.label == lNone) continue;
        boxToCamera(boxes + 4 * i, camera_.width, camera_.height, ux_, uy_, &d, from_, to_);
        found_.push_back(d);
      }
    }
    done_ = true;
  }
}
