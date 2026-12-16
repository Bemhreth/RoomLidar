// SPDX-License-Identifier: Apache-2.0
// Sound ranging: the speaker plays a short chirp and the microphone hears it twice,
// first directly from the speaker, then as an echo. The gap between the two gives the
// distance, so audio latency cancels out. Pure C++, testable on a PC.
#pragma once
#include <utility>
#include <vector>

class SonarDsp {
 public:
  static constexpr int kRate = 48000;
  static constexpr int kPeriod = 9600;        // one chirp every 200 ms
  static constexpr int kTail = 1500;          // extra samples needed after a period
  static constexpr float kSpeed = 344.2f;     // m/s in air at 21 C
  static constexpr float kMin = 0.35f, kMax = 3.5f;

  SonarDsp();
  const std::vector<float>& chirp() const { return play_; }
  // x holds kPeriod + kTail samples. Returns the echo distance in metres, or 0.
  // loudness compares echoes: a big hard surface gives a similar value at any distance.
  float analyse(const float* x, float* loudness = nullptr) const;

 private:
  std::vector<float> play_, cos_, sin_;
};

// Compares sound and camera distances taken at different ranges from flat walls:
//   sound = offset + scale * camera
// The offset is the speaker-to-microphone geometry of the phone; the scale is how much
// the camera distances must be stretched to match sound.
class ScaleFit {
 public:
  void clear() { pairs_.clear(); }
  void add(float camera, float sound);
  size_t count() const { return pairs_.size(); }
  bool solve(float* scale, float* offset) const;

 private:
  std::vector<std::pair<float, float>> pairs_;
};
