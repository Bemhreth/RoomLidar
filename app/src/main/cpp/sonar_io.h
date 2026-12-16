// SPDX-License-Identifier: Apache-2.0
// Speaker and microphone access through AAudio, Android's native audio API.
#pragma once
#include <aaudio/AAudio.h>
#include <atomic>
#include <vector>
#include "sonar.h"

class SonarIo {
 public:
  ~SonarIo() { stop(); }
  bool start();
  void stop();
  bool running() const { return in_ && out_ && !failed_; }
  // Returns true when a new echo analysis ran; *metres is 0 if no echo was found.
  bool poll(float* metres, float* loudness);

 private:
  static aaudio_data_callback_result_t onPlay(AAudioStream*, void* self, void* data, int32_t n);
  static aaudio_data_callback_result_t onRecord(AAudioStream*, void* self, void* data, int32_t n);
  static void onError(AAudioStream*, void* self, aaudio_result_t);

  static constexpr uint32_t kRing = 1 << 16;
  SonarDsp dsp_;
  AAudioStream *in_ = nullptr, *out_ = nullptr;
  std::vector<float> ring_ = std::vector<float>(kRing);
  std::atomic<uint32_t> written_{0};
  std::atomic<bool> failed_{false};
  uint32_t read_ = 0;
  int playPos_ = 0;
};
