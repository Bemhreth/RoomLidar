// SPDX-License-Identifier: Apache-2.0
#include "autopilot.h"

void Autopilot::update(const In& i) {
  if (!on) { why.clear(); return; }
  // Light: on after a second of darkness. Off only when very bright for a while, and
  // never more than once in 15 s, so it does not flicker.
  bool dark = i.tooDark || (i.brightness >= 0 && i.brightness < 38);
  if (!dark) darkSince_ = -1; else if (darkSince_ < 0) darkSince_ = i.now;
  bool bright = !i.tooDark && i.brightness > 135;
  if (!bright) brightSince_ = -1; else if (brightSince_ < 0) brightSince_ = i.now;
  if (!out.light && dark && i.now - darkSince_ > 1 && i.now - lightChanged_ > 3) {
    out.light = true;
    lightChanged_ = i.now;
  } else if (out.light && bright && i.now - brightSince_ > 3 && i.now - lightChanged_ > 15) {
    out.light = false;
    lightChanged_ = i.now;
  }
  // Sound: only while held still and square to a wall, and only until distances are checked.
  // It also listens briefly in front of a possible window or mirror.
  bool wall = i.probe || (!i.soundDone && i.wall > 0.45f && i.wall < 3.2f && i.wallSteady > 0.7);
  if (wall) wallLost_ = -1; else if (wallLost_ < 0) wallLost_ = i.now;
  if (!i.micAllowed || (i.soundDone && !i.probe)) {
    out.sound = false;
  } else if (!out.sound) {
    if (wall && i.now > soundRest_) { out.sound = true; soundSince_ = i.now; }
  } else if ((wallLost_ >= 0 && i.now - wallLost_ > 1.5) || i.now - soundSince_ > 12) {
    out.sound = false;
    soundRest_ = i.now + (i.now - soundSince_ > 12 ? 20 : 2);  // do not nag
  }
  // Where the dense depth picture is mostly empty, add ARCore's tracking points.
  out.sparse = i.depthShare < (out.sparse ? 0.25f : 0.12f);

  why = "Auto:";
  if (out.light) why += " light";
  if (out.sound) why += std::string(out.light ? " +" : "") + " sound check";
  if (out.sparse) why += std::string(out.light || out.sound ? " +" : "") + " sparse points";
  if (why == "Auto:") why += " depth camera";
}
