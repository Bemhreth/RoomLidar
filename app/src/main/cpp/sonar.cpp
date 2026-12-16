// SPDX-License-Identifier: Apache-2.0
#include "sonar.h"
#include <algorithm>
#include <cmath>

SonarDsp::SonarDsp() {
  const int n = 288;  // 6 ms sweep, 5 to 15 kHz
  const double f0 = 5000, f1 = 15000, T = double(n) / kRate;
  for (int i = 0; i < n; i++) {
    double t = double(i) / kRate, ph = 2 * M_PI * (f0 * t + (f1 - f0) * t * t / (2 * T));
    double win = 0.5 - 0.5 * std::cos(2 * M_PI * (i + 0.5) / n);
    play_.push_back(float(0.8 * win * std::sin(ph)));
    cos_.push_back(float(win * std::cos(ph)));
    sin_.push_back(float(win * std::sin(ph)));
  }
}

float SonarDsp::analyse(const float* x, float* loudness) const {
  if (loudness) *loudness = 0;
  const int n = int(play_.size()), len = kPeriod + kTail - n;
  std::vector<float> env(len);  // matched-filter envelope
  for (int i = 0; i < len; i++) {
    float a = 0, b = 0;
    for (int k = 0; k < n; k++) { a += x[i + k] * cos_[k]; b += x[i + k] * sin_[k]; }
    env[i] = std::sqrt(a * a + b * b);
  }
  int direct = int(std::max_element(env.begin(), env.begin() + kPeriod) - env.begin());
  std::vector<float> sorted(env);
  std::nth_element(sorted.begin(), sorted.begin() + len / 2, sorted.end());
  float noise = sorted[len / 2];
  if (env[direct] < 20 * noise || env[direct] < 1e-3f) return 0;  // chirp not heard

  int lo = direct + int(2 * kMin / kSpeed * kRate), hi = direct + int(2 * kMax / kSpeed * kRate);
  hi = std::min(hi, len - 2);
  int best = 0;
  float score = 0;
  for (int i = lo; i < hi; i++) {
    if (env[i] < env[i - 1] || env[i] < env[i + 1] || env[i] < 6 * noise) continue;
    float s = env[i] * float(i - direct);  // echoes fade with distance: compensate
    if (s > score) { score = s; best = i; }
  }
  if (best && loudness) *loudness = score / env[direct] / kRate * kSpeed / 2;
  return best ? float(best - direct) / kRate * kSpeed / 2 : 0;
}

void ScaleFit::add(float camera, float sound) {
  if (camera < 0.4f || camera > 3.2f || std::fabs(sound - camera) > 0.15f * camera + 0.1f) return;
  if (pairs_.size() >= 200) pairs_.erase(pairs_.begin());
  pairs_.push_back({camera, sound});
}

bool ScaleFit::solve(float* scale, float* offset) const {
  if (pairs_.size() < 25) return false;
  // Theil-Sen: the median slope over all pairs shrugs off wrong echoes.
  std::vector<float> v;
  for (size_t i = 0; i < pairs_.size(); i++)
    for (size_t j = 0; j < i; j++) {
      float d = pairs_[i].first - pairs_[j].first;
      if (std::fabs(d) > 0.5f) v.push_back((pairs_[i].second - pairs_[j].second) / d);
    }
  if (v.size() < 100) return false;  // needs readings at different distances
  auto median = [](std::vector<float>& a) {
    std::nth_element(a.begin(), a.begin() + a.size() / 2, a.end());
    return a[a.size() / 2];
  };
  float k = median(v);
  v.clear();
  for (auto& p : pairs_) v.push_back(p.second - k * p.first);
  float off = median(v);
  v.clear();
  for (auto& p : pairs_) v.push_back(std::fabs(p.second - k * p.first - off));
  if (median(v) > 0.025f || std::fabs(off) > 0.12f || k < 0.88f || k > 1.12f) return false;
  *scale = k;
  *offset = off;
  return true;
}
