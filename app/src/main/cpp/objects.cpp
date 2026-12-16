// SPDX-License-Identifier: Apache-2.0
#include "objects.h"
#include <algorithm>

const char* labelName(int l) {
  static const char* n[] = {"object", "table", "chair", "sofa", "bed", "cupboard", "TV", "fridge", "toilet", "plant", "sink", "oven", "person", "vehicle"};
  return n[l < 0 || l >= kLabels ? 0 : l];
}
int labelFromCoco(int c) {
  switch (c) {
    case 0: return lPerson;
    case 2: case 3: case 5: case 7: return lVehicle;  // car, motorcycle, bus, truck
    case 61: return lChair;
    case 62: return lSofa;
    case 63: return lPlant;
    case 64: return lBed;
    case 66: return lTable;
    case 69: return lToilet;
    case 71: return lTv;
    case 78: return lOven;
    case 80: return lSink;
    case 81: return lFridge;
  }
  return lNone;
}

// 1 inside [a, b], falling to 0 at a distance of soft outside it.
static float in(float x, float a, float b, float soft) {
  float d = x < a ? a - x : x > b ? x - b : 0;
  return std::max(0.f, 1 - d / soft);
}

void shapeScores(const ReconMap& map, const Item& item, float out[kLabels]) {
  std::fill(out, out + kLabels, 0.f);
  const Box& b = item.box;
  float L = std::max(b.length(), b.width()), W = std::min(b.length(), b.width()), H = b.height();
  const float cell = 0.05f;
  int na = int(b.length() / cell) + 1, nb = int(b.width() / cell) + 1, ny = int(H / cell) + 1;
  if (na > 120 || nb > 120 || ny > 70 || W < 0.15f) return;
  std::vector<uint8_t> g(size_t(na) * nb * ny, 0);
  for (auto& p : map.points()) {
    if (p.hits < ReconMap::kMinHits || !b.contains({p.x, p.y, p.z}, 0.03f)) continue;
    float a, c;
    b.toLocal({p.x, p.y, p.z}, &a, &c);
    int i = std::min(na - 1, std::max(0, int((a - b.a0) / cell))), k = std::min(nb - 1, std::max(0, int((c - b.b0) / cell)));
    int j = std::min(ny - 1, std::max(0, int((p.y - b.y0) / cell)));
    g[(size_t(j) * nb + k) * na + i] = 1;
  }
  // Share of the footprint covered within a height band.
  auto cover = [&](float lo, float hi) {
    int n = 0;
    for (int k = 0; k < nb; k++)
      for (int i = 0; i < na; i++) {
        bool any = false;
        for (int j = std::max(0, int(lo / cell)); j < std::min(ny, int(hi / cell) + 1) && !any; j++) any = g[(size_t(j) * nb + k) * na + i];
        n += any;
      }
    return float(n) / (na * nb);
  };
  float top = cover(H - 0.1f, H + 0.05f);
  // Strongest level surface at sitting height.
  float seat = 0, seatY = 0;
  for (float y = 0.3f; y <= 0.6f && y < H; y += 0.05f) {
    float c = cover(y, y + 0.06f);
    if (c > seat) { seat = c; seatY = y; }
  }
  float back = H > seatY + 0.2f ? cover(seatY + 0.2f, H + 0.05f) : 0;  // what rises above the seat
  float hasBack = in(back, 0.06f, 0.5f, 0.06f) * in(H - seatY, 0.22f, 0.8f, 0.1f);
  out[lTable] = in(H, 0.6f, 0.95f, 0.12f) * in(L, 0.6f, 2.6f, 0.25f) * in(W, 0.42f, 1.4f, 0.15f) * in(top, 0.6f, 1, 0.3f);
  out[lTable] = std::max(out[lTable], 0.7f * in(H, 0.33f, 0.5f, 0.06f) * in(L, 0.6f, 1.4f, 0.2f) * in(W, 0.4f, 0.9f, 0.1f) * in(top, 0.7f, 1, 0.2f));
  out[lChair] = in(H, 0.7f, 1.2f, 0.12f) * in(L, 0.35f, 0.75f, 0.15f) * in(W, 0.32f, 0.7f, 0.12f) * in(seat, 0.45f, 1, 0.25f) * hasBack;
  out[lSofa] = in(H, 0.6f, 1.1f, 0.12f) * in(L, 1.2f, 3, 0.2f) * in(W, 0.65f, 1.2f, 0.15f) * in(seat, 0.4f, 1, 0.25f) * hasBack;
  out[lBed] = in(L, 1.8f, 2.4f, 0.15f) * in(W, 0.8f, 2.2f, 0.12f) * in(H, 0.3f, 1.2f, 0.15f) * in(std::max(seat, H < 0.65f ? top : 0.f), 0.55f, 1, 0.25f);
  if (L > 1.75f && W > 1.15f) out[lSofa] *= 0.5f;  // deep and long: rather a bed
  out[lCupboard] = in(H, 1.3f, 2.6f, 0.25f) * in(L, 0.4f, 3, 0.15f) * in(W, 0.2f, 0.8f, 0.12f);
}

void decideLabel(const float shape[kLabels], Item* t) {
  int best = 0;
  float p[kLabels] = {}, top = 0, second = 0;
  for (int l = 1; l < kLabels; l++) {
    // Several sightings by the camera model are needed before it is trusted fully.
    float votes = t->votes[l], cam = 0;
    if (t->seen > 0 && votes > 0) cam = std::min(0.95f, votes / t->seen) * (1 - std::pow(0.5f, votes * 1.5f));
    p[l] = 1 - (1 - 0.78f * shape[l]) * (1 - cam);
    if (p[l] > top) { second = top; top = p[l]; best = l; }
    else second = std::max(second, p[l]);
  }
  bool good = top >= 0.6f && top - second >= 0.12f;
  t->label = good ? best : lNone;
  t->sure = good ? std::min(0.97f, top) : 0;
}
