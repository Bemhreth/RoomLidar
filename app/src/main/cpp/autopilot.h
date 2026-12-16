// SPDX-License-Identifier: Apache-2.0
// Chooses light, sound and depth source from what the phone currently sees.
#pragma once
#include <string>

class Autopilot {
 public:
  bool on = true;
  struct In {
    double now = 0;
    float brightness = -1;     // mean picture brightness 0..255, -1 = unknown
    bool tooDark = false;      // tracking was lost for lack of light
    float depthShare = 1;      // part of the depth picture that is usable
    float wall = 0;            // distance to a wall faced squarely, 0 = none
    double wallSteady = 0;     // how long the phone has held still there
    bool soundDone = false;    // distances were already checked by sound
    bool micAllowed = true;
    bool probe = false;        // facing a possible window or mirror: listen for an echo
  };
  struct Out { bool light = false, sound = false, sparse = false; } out;
  std::string why;

  void update(const In& i);

 private:
  double darkSince_ = -1, brightSince_ = -1, lightChanged_ = -100;
  double soundSince_ = -1, soundRest_ = -100, wallLost_ = -1;
};
