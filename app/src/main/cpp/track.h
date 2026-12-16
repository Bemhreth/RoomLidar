// SPDX-License-Identifier: Apache-2.0
// The walked path, corrected with GPS, loops and known points.
// The phone's own tracking is precise over metres but slowly drifts; GPS is rough but does
// not drift. Solving for both together gives the best of each.
#pragma once
#include <vector>
#include "geo.h"
#include "mathx.h"

class Track {
 public:
  // An anchor on the path, about every 1.5 m. Things are stored relative to the nearest one,
  // so they move along when the path is corrected.
  struct Node {
    V3 at;                    // position in the camera session
    int segment;              // a new one starts whenever tracking was interrupted
    double time;
    float walked;             // metres since the start
    double yaw = 0;           // session -> earth rotation here
    D3 p{};                   // position on the earth frame
  };
  struct Fix { int node; V3 at; D3 p; float h, v; bool known; };   // GPS or surveyed point
  struct Loop { int a, b; V3 at; V3 same; float turn; };           // at (seen from b) is `same` seen from a
  struct North { int segment; float yaw; };                        // rough, from the compass

  std::vector<Node> nodes;
  std::vector<Fix> fixes;
  std::vector<Loop> loops;
  std::vector<North> norths;

  void solve();
  bool located(int node) const;               // is this part tied to the earth at all?
  D3 toEarth(int node, V3 session) const;
  float error(int node) const;                // expected position error in metres
  // Distance between the two ends of known point `fix` if it were left out: an honest check.
  float checkError(size_t fix) const;

 private:
  void start();
};
