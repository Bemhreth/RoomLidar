// SPDX-License-Identifier: Apache-2.0
// Simulates microphone recordings of a wall echo and checks the sound ranging.
#include <cmath>
#include <cstdio>
#include <random>
#include "sonar.h"

int main() {
  SonarDsp dsp;
  std::mt19937 rng(3);
  std::normal_distribution<float> gauss(0, 1);
  std::uniform_real_distribution<float> uni(0, 1);
  const float base = 0.06f;         // speaker to microphone, metres
  const float cameraError = 0.95f;  // pretend the camera reads 5 % short
  ScaleFit fit;
  int bad = 0, total = 0;
  for (int trial = 0; trial < 120; trial++) {
    float d = 0.5f + 2.3f * uni(rng);
    std::vector<float> x(SonarDsp::kPeriod + SonarDsp::kTail);
    for (auto& v : x) v = 0.002f * gauss(rng);  // background noise
    float start = uni(rng) * 9000;              // unknown audio latency
    auto add = [&](float path, float gain) {
      float at = start + path / 345.5f * SonarDsp::kRate;  // air slightly off nominal
      int i0 = int(at);
      float fr = at - i0;
      const auto& c = dsp.chirp();
      for (size_t k = 0; k < c.size(); k++)
        for (int j = 0; j < 2; j++)
          if (i0 + k + j < x.size()) x[i0 + k + j] += gain * c[k] * (j ? fr : 1 - fr);
    };
    add(base, 0.5f);                                   // straight from the speaker
    add(2 * d, 0.06f / d);                             // the wall
    for (int i = 0; i < 8; i++) add(0.8f + 6 * uni(rng), 0.012f * uni(rng));  // clutter
    float got = dsp.analyse(x.data());
    total++;
    if (std::fabs(got + base / 2 - d) > 0.03f) bad++;
    fit.add(d * cameraError * (1 + 0.01f * gauss(rng)), got);
  }
  float k = 0, off = 0;
  bool ok = fit.solve(&k, &off);
  printf("echo within 3 cm: %d of %d\n", total - bad, total);
  printf("scale found %.3f, expected %.3f; offset %.3f\n", k, 1 / cameraError, off);
  ok = ok && bad <= total / 10 && std::fabs(k - 1 / cameraError) < 0.02f;
  puts(ok ? "SONAR PASSED" : "SONAR FAILED");
  return !ok;
}
