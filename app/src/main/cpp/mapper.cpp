// SPDX-License-Identifier: Apache-2.0
#include "mapper.h"
#include <dirent.h>
#include <unistd.h>
#include <algorithm>

namespace {
const M4 kIdentity{{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}};
constexpr uint32_t kMagic = 0x324C4D52;  // file format marker
constexpr uint32_t kSurface = 0x34444C53;  // marks the surface, added in version 5
constexpr uint32_t kExtra = 0x33545845;  // marks the part added in version 3

float turn(const M4& a, const M4& b) {  // angle between two upright transforms
  return std::acos(std::min(1.f, std::max(-1.f, a.m[0] * b.m[0] + a.m[2] * b.m[2])));
}
float shift(const M4& a, const M4& b, V3 at) { return length(transform(a, at) - transform(b, at)); }

void moveBox(Box* b, const M4& t) {
  V3 c = transform(t, b->centre());
  float la = b->length() / 2, lb = b->width() / 2, h = b->height() / 2;
  b->yaw += std::atan2(t.m[2], t.m[0]);
  float a, d;
  b->toLocal(c, &a, &d);
  b->a0 = a - la; b->a1 = a + la; b->b0 = d - lb; b->b1 = d + lb;
  b->y0 = c.y - h; b->y1 = c.y + h;
}
bool same(const Box& a, const Box& b) { return a.contains(b.centre()) || b.contains(a.centre()); }
}  // namespace

Mapper::Mapper() : toMap(kIdentity), lastMove(kIdentity) {}

const Room* Mapper::room() const {
  for (auto& r : world.rooms) if (r.id == here) return &r;
  return nullptr;
}

// ---------------------------------------------------------------- storage
bool Mapper::writeWorld(const World& w, const std::string& path) {
  std::string tmp = path + ".tmp";
  FILE* f = fopen(tmp.c_str(), "wb");
  if (!f) return false;
  auto u32 = [&](uint32_t v) { fwrite(&v, 4, 1, f); };
  u32(kMagic);
  u32(uint32_t(w.views.size()));
  for (auto& k : w.views) {
    fwrite(&k.eye, sizeof(V3), 1, f);
    fwrite(&k.dir, sizeof(V3), 1, f);
    u32(uint32_t(k.f.size()));
    for (auto& x : k.f) { fwrite(&x.p, sizeof(V3), 1, f); fwrite(x.d, 8, 4, f); }
  }
  fwrite(&w.scale, 4, 1, f);
  u32(w.scaleChecked);
  u32(uint32_t(w.nextRoom));
  u32(uint32_t(w.nextItem));
  u32(uint32_t(w.rooms.size()));
  for (auto& r : w.rooms) {
    u32(uint32_t(r.id)); u32(r.ceiling); u32(uint32_t(r.name.size()));
    fwrite(r.name.data(), 1, r.name.size(), f);
    fwrite(&r.box, sizeof(Box), 1, f);
  }
  u32(uint32_t(w.items.size()));
  for (auto& i : w.items) { u32(uint32_t(i.id)); u32(uint32_t(i.room)); fwrite(&i.box, sizeof(Box), 1, f); }
  bool ok = w.map.write(f);
  u32(kExtra);
  for (auto& i : w.items) {
    u32(uint32_t(i.label)); u32(uint32_t(i.seen));
    fwrite(&i.sure, 4, 1, f); fwrite(i.votes, 4, 16, f); fwrite(i.shape, 4, 16, f);
  }
  ok = w.surf.write(f) && ok;
  u32(kSurface);
  ok = w.solid.write(f) && ok;
  ok = fclose(f) == 0 && ok;
  // Replace the old file only once the new one is complete.
  if (!ok || rename(tmp.c_str(), path.c_str()) != 0) { unlink(tmp.c_str()); return false; }
  return true;
}

bool Mapper::readWorld(const std::string& path, World* w, bool viewsOnly) {
  FILE* f = fopen(path.c_str(), "rb");
  if (!f) return false;
  bool ok = true;
  auto get = [&](void* p, size_t n) { ok = ok && fread(p, 1, n, f) == n; };
  auto u32 = [&](uint32_t max) { uint32_t v = 0; get(&v, 4); if (v > max) ok = false; return ok ? v : 0; };
  uint32_t magic = 0;
  get(&magic, 4);
  ok = ok && magic == kMagic;
  uint32_t n = u32(100000);
  for (uint32_t i = 0; ok && i < n; i++) {
    Keyframe k;
    get(&k.eye, sizeof(V3));
    get(&k.dir, sizeof(V3));
    k.f.resize(u32(1000));
    for (auto& x : k.f) { get(&x.p, sizeof(V3)); get(x.d, 32); }
    if (ok) w->views.push_back(std::move(k));
  }
  if (!viewsOnly) {
    get(&w->scale, 4);
    w->scaleChecked = u32(1);
    w->nextRoom = int(u32(1u << 30));
    w->nextItem = int(u32(1u << 30));
    n = u32(10000);
    for (uint32_t i = 0; ok && i < n; i++) {
      Room r;
      r.id = int(u32(1u << 30));
      r.ceiling = u32(1);
      r.name.resize(u32(400));
      if (!r.name.empty()) get(&r.name[0], r.name.size());
      get(&r.box, sizeof(Box));
      if (ok) w->rooms.push_back(r);
    }
    n = u32(100000);
    for (uint32_t i = 0; ok && i < n; i++) {
      Item t;
      t.id = int(u32(1u << 30));
      t.room = int(u32(1u << 30));
      get(&t.box, sizeof(Box));
      if (ok) w->items.push_back(t);
    }
    ok = ok && w->map.read(f);
    uint32_t extra = 0;  // places saved by older versions end here
    if (ok && fread(&extra, 4, 1, f) == 1 && extra == kExtra) {
      for (auto& i : w->items) {
        i.label = int(u32(kLabels - 1)); i.seen = int(u32(1u << 30));
        get(&i.sure, 4); get(i.votes, 64); get(i.shape, 64);
      }
      ok = ok && w->surf.read(f);
      uint32_t solid = 0;
      if (ok && fread(&solid, 4, 1, f) == 1 && solid == kSurface) ok = w->solid.read(f);
    }
    w->file = path;
  }
  fclose(f);
  return ok;
}

void Mapper::open(const std::string& folder) {
  folder_ = folder;
  DIR* d = opendir(folder.c_str());
  if (!d) return;
  while (dirent* e = readdir(d)) {
    std::string n = e->d_name;
    if (n.size() < 7 || n.compare(n.size() - 6, 6, ".place") != 0) continue;
    World w;
    if (readWorld(folder + "/" + n, &w, true)) library_.push_back({folder + "/" + n, std::move(w.views)});
  }
  closedir(d);
}

bool Mapper::save() {
  if (folder_.empty()) return false;
  // A few seconds of looking around is not worth remembering.
  if (world.file.empty() && (world.views.size() < 3 || world.map.points().size() < 5000)) return false;
  if (world.file.empty()) {
    for (int i = 1;; i++) {
      std::string p = folder_ + "/" + std::to_string(i) + ".place";
      if (access(p.c_str(), F_OK) != 0) { world.file = p; break; }
    }
  }
  if (!writeWorld(world, world.file)) return false;
  for (auto& f : obsolete_) unlink(f.c_str());
  obsolete_.clear();
  return true;
}

void Mapper::forgetHere() {
  if (!world.file.empty()) unlink(world.file.c_str());
  for (auto& f : obsolete_) unlink(f.c_str());
  obsolete_.clear();
  world.map.clear();
  world.solid.clear();
  world.views.clear();
  world.rooms.clear();
  world.items.clear();
  world.surf = Surfaces();
  world.map.panes.clear();
  estimated.clear();
  estimatedVersion++;
  applied_.clear();
  trail_.clear();
  marks_.clear();
  marking_ = eyeKnown_ = false;
  world.scale = 1;
  world.scaleChecked = false;
  world.nextRoom = world.nextItem = 1;
  world.file.clear();
  toMap = kIdentity;
  here = 0;
  knownShare = 0;
  recognised = false;
  pendingCount_ = 0;
  checkUntil_ = 0;
  search_.active = guess_.valid = false;
}
void Mapper::forgetAll() {
  for (auto& s : library_) unlink(s.file.c_str());
  library_.clear();
  forgetHere();
}
void Mapper::renameRoom(const std::string& name) {
  for (auto& r : world.rooms) if (r.id == here) r.name = name;
}

void Mapper::beginSession() {
  epoch_++;
  start_ = -1;
  search_.active = guess_.valid = false;
  recognised = false;
  eyeKnown_ = false;
  trail_.clear();
  sunTurn_ = 0;
  sunFixes_ = 0;
  // After a break the phone may be somewhere else: confirm before adding to the map.
  checkUntil_ = world.views.empty() ? 0 : 1;
}

// ---------------------------------------------------------------- every depth frame
void Mapper::onFrame(const DepthFrame& depth, const GrayImage& gray, const M4& pose, double now, const DepthFrame& soft, FarFrame* colour) {
  now_ = now;
  if (start_ < 0) {
    start_ = now;
    if (checkUntil_ > 0) checkUntil_ = now + 8;
    nextLook_ = nextVanish_ = nextRoom_ = nextSun_ = now;
    lastRemoval_ = -100;
    nextClean_ = now;
  }
  if (checkUntil_ > 0 && now > checkUntil_) checkUntil_ = 0;  // trust the phone's own tracking

  // Nobody moves 1.5 m between two pictures: tracking jumped. Check the position before
  // adding anything, or a second, shifted copy of the room would appear.
  V3 at{pose.m[12], pose.m[13], pose.m[14]};
  if (lastFrame_ > start_ && now - lastFrame_ < 0.5 && length(at - lastSession_) > 1.5f && !world.views.empty()) {
    checkUntil_ = now + 8;
    epoch_++;
    search_.active = guess_.valid = false;
  }
  lastFrame_ = now;
  lastSession_ = at;

  M4 mapPose = mul(toMap, pose);
  if (scanning && !checking() && (knownShare < 0.95f || ++skipped_ % 3 == 0)) {
    CleanDepth clean = cleanDepth(depth, soft, mapPose, world.map.panes);
    M4 step;
    float size = 1;
    // Line the picture up with the surface so far. This also removes slow tracking drift.
    if (world.solid.align(clean, mapPose, &step, &size)) {
      toMap = mul(step, toMap);
      mapPose = mul(toMap, pose);
    }
    if (colour) colour->pose = mapPose;
    world.solid.integrate(clean, mapPose, size, colour);
  }
  V3 eye{mapPose.m[12], mapPose.m[13], mapPose.m[14]};
  V3 dir{-mapPose.m[8], -mapPose.m[9], -mapPose.m[10]};

  // Walking through an opening proves that it is a door.
  if (eyeKnown_ && length(eye - eye_) < 0.6f)
    for (auto& o : world.surf.openings)
      if (!o.user && !o.walked && o.crosses(eye_, eye)) { o.walked = true; o.judge(o.w.o.y); applyPanes(); }
  eye_ = eye;
  if (!checking() && trail_.size() < 600 && (trail_.empty() || length(trail_.back() - eye) > 0.25f)) trail_.push_back(eye);
  dir_ = dir;
  eyeKnown_ = !checking();

  if (scanning && !checking()) {
    if (here) world.surf.observe(here, depth, soft, mapPose);
    if (here && gray.px && sun_.y > 0.08f && now >= nextSun_) {
      nextSun_ = now + 0.25;
      useSun(gray, depth, mapPose);
    }
    auto s = world.map.integrate(depth, mapPose);
    knownShare = s.valid > 300 ? float(s.known) / s.valid : 0;
    if (now >= nextVanish_) {
      nextVanish_ = now + 0.5;
      bool clean = now >= nextClean_;
      if (clean) nextClean_ = now + 3;
      if (world.map.removeVanished(depth, mapPose, clean) > 20) lastRemoval_ = now;
    }
  }

  if (!search_.active && gray.px && now >= nextLook_) {
    nextLook_ = now + (recognised && !checking() ? 1.0 : 0.35);
    auto f = findFeatures(gray, depth, pose);
    if (f.size() >= 30) {
      if (scanning && !checking() && world.views.size() < 1500) {
        bool fresh = true;  // remember views about every 0.6 m or 25 degrees
        for (auto& k : world.views)
          if (length(k.eye - eye) < 0.6f && dot(k.dir, dir) > 0.906f) { fresh = false; break; }
        if (fresh) {
          Keyframe k;
          k.eye = eye; k.dir = dir; k.time = now; k.epoch = epoch_;
          k.f = f;
          for (auto& x : k.f) x.p = transform(toMap, x.p);
          world.views.push_back(std::move(k));
        }
      }
      search_ = Search();
      search_.active = true;
      search_.f = std::move(f);
      for (int v = 2; v < depth.height; v += 6)
        for (int u = 2; u < depth.width; u += 6) {
          float z = depth.mm(u, v) * 0.001f;
          if (z < 0.3f || z > 4 || depth.confidence(u, v) < ReconMap::kMinConfidence) continue;
          search_.cloud.push_back(transform(pose, {(u + 0.5f - depth.cx) * z / depth.fx,
                                                   (depth.cy - v - 0.5f) * z / depth.fy, -z}));
        }
    }
  }
  localise(now);

  if (now >= nextRoom_ && !checking()) {
    nextRoom_ = now + 1;
    updateRooms(transform(toMap, {pose.m[12], pose.m[13], pose.m[14]}), now);
  }
}

void Mapper::localise(double now) {
  Search& s = search_;
  if (!s.active) return;
  auto views = [&](int place) -> const std::vector<Keyframe>& {
    return place < 0 ? world.views : library_[place].views;
  };
  for (int budget = 8; budget > 0;) {
    if (s.place >= int(library_.size())) {
      // Every remembered view was compared: verify the most promising ones.
      s.active = false;
      std::sort(s.best.begin(), s.best.end(), [](auto& a, auto& b) { return a.first > b.first; });
      M4 t{};
      int place = -2, inliers = 0;
      for (size_t i = 0; i < s.best.size() && i < 4; i++) {
        int p = s.best[i].second.first;
        size_t v = size_t(s.best[i].second.second);
        if (v >= views(p).size()) continue;
        M4 m;
        int n = matchView(s.f, views(p)[v], &m);
        if (n > inliers) { inliers = n; t = m; place = p; }
      }
      if (inliers < 12) return;
      // One match can be a coincidence. Two in a row that agree are not.
      V3 at = s.cloud.empty() ? V3{} : s.cloud[s.cloud.size() / 2];
      bool agrees = guess_.valid && guess_.place == place && now - guess_.time < 6 &&
                    shift(guess_.t, t, at) < 0.15f && turn(guess_.t, t) < 0.07f;
      guess_.valid = true; guess_.place = place; guess_.t = t; guess_.time = now;
      if (!agrees) return;
      if (place < 0) {
        recognised = true;
        float off = shift(toMap, t, at);
        bool fits = off < 1.0f || checking();
        if (fits && (off > 0.04f || turn(toMap, t) > 0.02f)) toMap = t;  // undo drift
        checkUntil_ = 0;
      } else {
        adopt(place, t);
      }
      return;
    }
    const auto& k = views(s.place);
    if (s.next >= k.size()) { s.place++; s.next = 0; continue; }
    const Keyframe& v = k[s.next];
    // Views taken moments ago in this session say nothing new about the position.
    if (s.place >= 0 || v.epoch != epoch_ || now - v.time > 30) {
      int n = countMatches(s.f, v);
      if (n >= 12) s.best.push_back({n, {s.place, int(s.next)}});
      budget--;
    }
    s.next++;
  }
}

// The current view was found in a saved place: load it and join both maps.
void Mapper::adopt(int place, const M4& sessionToPlace) {
  guess_.valid = false;
  World old;
  if (!readWorld(library_[place].file, &old, false)) {
    library_.erase(library_.begin() + place);
    return;
  }
  int fits = 0;
  for (V3 p : search_.cloud) fits += old.map.near(transform(sessionToPlace, p));
  if (search_.cloud.size() < 30 || fits < int(search_.cloud.size()) * 6 / 10) return;  // similar, not same

  M4 move = mul(sessionToPlace, rigidInverse(toMap));  // current map -> saved place
  old.map.absorb(world.map, move);
  old.solid.absorb(world.solid, move);
  for (auto& k : world.views) {
    k.eye = transform(move, k.eye);
    k.dir = transform(move, k.dir) - V3{move.m[12], move.m[13], move.m[14]};
    for (auto& x : k.f) x.p = transform(move, x.p);
    bool fresh = true;
    for (auto& o : old.views)
      if (length(o.eye - k.eye) < 0.6f && dot(o.dir, k.dir) > 0.906f) { fresh = false; break; }
    if (fresh) old.views.push_back(std::move(k));
  }
  world.surf.move(move);
  for (auto r : world.rooms) {
    moveBox(&r.box, move);
    const int was = r.id;
    bool dup = false;
    for (auto& o : old.rooms)
      if (same(o.box, r.box)) { dup = true; if (o.name.empty()) o.name = r.name; break; }
    if (!dup) { r.id = old.nextRoom++; old.rooms.push_back(r); }
    for (auto& p : world.surf.panels)
      if (!dup && p.room == was) { old.surf.panels.push_back(p); old.surf.panels.back().room = r.id; }
    for (auto& o : world.surf.openings)
      if (!dup && o.room == was) {
        old.surf.openings.push_back(o);
        old.surf.openings.back().room = r.id;
        old.surf.openings.back().id = old.surf.nextOpening++;
      }
  }
  if (!old.scaleChecked && world.scaleChecked) { old.scale = world.scale; old.scaleChecked = true; }
  if (!world.file.empty()) obsolete_.push_back(world.file);
  world = std::move(old);  // objects are found again from the joined map
  world.map.markAllDirty();
  applied_.clear();
  trail_.clear();
  marks_.clear();
  marking_ = eyeKnown_ = false;
  applyPanes();
  library_.erase(library_.begin() + place);
  toMap = sessionToPlace;
  lastMove = move;
  moved = true;
  recognised = true;
  checkUntil_ = 0;
  here = 0;
  pendingCount_ = 0;
  nextRoom_ = now_;
}

void Mapper::updateRooms(V3 eye, double time) {
  Room r;
  bool found = findRoom(world.map, eye, &r);
  Room* mine = nullptr;
  for (auto& o : world.rooms)
    if (o.box.contains(eye, 0.05f) || (found && same(o.box, r.box))) { mine = &o; break; }
  if (mine) {
    here = mine->id;
    pendingCount_ = 0;
    // Refine the size as more of the walls is seen, but not from a doorway, and ignore a
    // wildly different result.
    if (found && mine->box.contains(eye, -0.3f) && same(mine->box, r.box) && r.box.length() * r.box.width() <
                                               1.4f * mine->box.length() * mine->box.width()) {
      if (!r.ceiling && mine->ceiling) { r.box.y1 = mine->box.y1; r.ceiling = true; }
      mine->box = r.box;
      mine->ceiling = r.ceiling;
    }
  } else {
    here = 0;
    if (!found) { pendingCount_ = 0; return; }
    bool steady = pendingCount_ && same(pending_.box, r.box) &&
                  std::fabs(pending_.box.length() * pending_.box.width() - r.box.length() * r.box.width()) <
                      0.15f * r.box.length() * r.box.width();
    pending_ = r;
    pendingCount_ = steady ? pendingCount_ + 1 : 1;
    if (pendingCount_ < 3) return;
    r.id = world.nextRoom++;
    here = r.id;
    world.rooms.push_back(r);
    mine = &world.rooms.back();
  }
  // Objects in this room keep their number as long as they stay where they are.
  std::vector<Item> now;
  for (auto& b : findItems(world.map, *mine)) {
    Item t;
    t.room = here;
    t.box = b;
    const Item* before = nullptr;
    for (auto& o : world.items)
      if (o.room == here && same(o.box, b)) {
        bool used = false;
        for (auto& n : now) used |= n.id == o.id;
        if (!used) { before = &o; break; }
      }
    if (before) {
      t = *before;
      t.box = b;
      if (time - lastRemoval_ < 20) {  // the camera recently saw through something here
        if (b.volume() < before->box.volume() * 0.6f) {
          // Most of the object is gone, so the rest is only what could not be checked yet.
          Box gone = before->box;
          gone.y0 = mine->box.y0 + 0.08f;
          auto rest = [&](V3 p) { return gone.contains(p, 0.08f) && p.y > gone.y0; };
          world.map.erase(rest);
          world.solid.erase(rest);
          continue;
        }
        if (b.volume() < before->box.volume()) t.box = before->box;
      }
    }
    now.push_back(t);
  }
  for (auto& n : now) if (!n.id) n.id = world.nextItem++;
  for (auto& o : world.items) if (o.room != here) now.push_back(o);
  world.items.swap(now);

  // Names: the shape of one object per second, plus whatever the camera model said.
  std::vector<Item*> mineItems;
  for (auto& i : world.items) if (i.room == here) mineItems.push_back(&i);
  if (!mineItems.empty()) {
    Item* i = mineItems[nextShape_++ % mineItems.size()];
    shapeScores(world.map, *i, i->shape);
    for (auto* k : mineItems) decideLabel(k->shape, k);
  }

  Room copy = *mine;
  world.surf.sync(copy);
  world.surf.findOpenings(copy, world.map, world.rooms, eye);
  applyPanes();
  estimated = world.surf.estimated(world.map);
  // The surface may reach there by now.
  estimated.erase(std::remove_if(estimated.begin(), estimated.end(), [&](V3 p) { return world.solid.covers(p); }), estimated.end());
  estimatedVersion++;
}

// ---------------------------------------------------------------- doors, windows, mirrors
void Mapper::applyPanes() {
  world.map.panes.clear();
  for (auto& o : world.surf.openings) {
    if (o.kind != kMirror && o.kind != kWindow) continue;
    world.map.panes.push_back({o.w.o, o.w.u, o.w.n, o.w.length, o.w.height});
    bool done = false;  // again if it turned out to be larger
    const float area = o.w.length * o.w.height;
    for (auto& a : applied_) done |= a.id == o.id && a.kind == o.kind && area < a.area * 1.02f;
    if (done) continue;
    applied_.push_back({o.id, o.kind, area});
    // Delete what was mapped through it: reflections, or things outside the house.
    const Room* r = nullptr;
    for (auto& q : world.rooms) if (q.id == o.room) r = &q;
    if (!r) continue;
    std::vector<V3> eyes{eye_};
    for (auto& v : world.views)
      if (r->box.contains(v.eye)) eyes.push_back(v.eye);
    for (V3 t : trail_) if (r->box.contains(t)) eyes.push_back(t);
    auto behind = [&](V3 p) {
      float d = o.distance(p);
      if (d > -0.08f || d < -12) return false;
      for (auto& q : world.rooms) if (q.id != o.room && q.box.contains(p, 0.1f)) return false;
      // A mirror shows the room itself, so its copy can be found exactly.
      if (o.kind == kMirror && r->box.contains(p - o.w.n * (2 * d), 0.15f)) return true;
      for (V3 e : eyes) if (o.crosses(e, p, 0.1f)) return true;
      return false;
    };
    world.map.erase(behind);
    world.solid.erase(behind);
  }
}

const Opening* Mapper::facing(float margin, float cosine) const {
  if (!here || !eyeKnown_) return nullptr;
  for (auto& o : world.surf.openings)
    if (o.room == here && !o.user && !o.walked && o.faces(eye_, margin) && -dot(dir_, o.w.n) > cosine) return &o;
  return nullptr;
}

bool Mapper::wantsBlink() const {
  if (!here || !scanning || checking()) return false;
  const Opening* o = facing(0.02f, 0.75f);
  if (o && o->distance(eye_) < 3.5f && o->glassSpot + o->mirrorSpot + o->noSpot < 4) return true;
  // Or a blank wall straight ahead, close enough for the lamp to matter.
  for (auto& p : world.surf.panels) {
    if (p.room != here || !p.wall() || -dot(dir_, p.n) < 0.7f) continue;
    float t = -dot(eye_ - p.o, p.n) / dot(dir_, p.n);
    if (t < 0.4f || t > 2.2f) continue;
    V3 d = eye_ + dir_ * t - p.o;
    int i = int(dot(d, p.u) / Panel::kCell), j = int(dot(d, p.v) / Panel::kCell);
    if (i < 0 || j < 0 || i >= p.nu || j >= p.nv) continue;
    auto& c = p.cell[size_t(j) * p.nu + i];
    if (c.blank >= 5 && c.agrees < 8 && !world.map.measured(p.at(i, j), p.n)) return true;
  }
  return false;
}

void Mapper::onBlink(const GrayImage& off, const M4& offPose, const GrayImage& on, const M4& onPose) {
  if (!here) return;
  M4 a = mul(toMap, offPose), b = mul(toMap, onPose);
  V3 eye{b.m[12], b.m[13], b.m[14]};
  const Opening* target = facing(0.02f, 0.75f);
  int id = target ? target->id : 0, before = target ? target->glassSpot + target->mirrorSpot : 0;
  for (auto& s : lampReflections(off, a, on, b)) world.surf.shiny(here, eye, s.dir, s.dir * -1, s.degrees);
  if (Opening* o = world.surf.byId(id))
    if (o->glassSpot + o->mirrorSpot == before) o->noSpot++;
  world.surf.glow(here, world.map, off, a, on, b);
}

float Mapper::echoTarget() const {
  // Sound spreads, so stand well inside the opening: otherwise the wall around it answers.
  const Opening* o = facing(0.3f, 0.95f);
  if (!o || o->echo + o->silent >= 8) return 0;
  float d = o->distance(eye_);
  return d > 0.45f && d < 3.2f ? d : 0;
}
void Mapper::onEcho(float metres, bool loud) {
  float d = echoTarget();
  if (d <= 0) return;
  Opening* o = world.surf.byId(facing(0.3f, 0.95f)->id);
  if (metres > 0 && loud && std::fabs(metres - d) < 0.1f + 0.03f * d) o->echo++;
  else o->silent++;
}

static float overlap(const Opening& o, const Wall& w, const SunWindow& s) {
  float a = dot(o.w.o - w.o, w.u), y = o.w.o.y - w.o.y;
  float x = std::min(a + o.w.length, s.u1) - std::max(a, s.u0), h = std::min(y + o.w.height, s.v1) - std::max(y, s.v0);
  if (x <= 0 || h <= 0) return 0;
  return x * h / std::min(o.w.length * o.w.height, (s.u1 - s.u0) * (s.v1 - s.v0));
}

void Mapper::useSun(const GrayImage& g, const DepthFrame& d, const M4& mapPose) {
  const Room* r = room();
  if (!r) return;
  V3 sun = turned(turnToMap(sun_), sunTurn_);
  const float slack = sunFixes_ >= 2 ? 0.07f : 0.5f;  // a phone compass can be far off indoors
  floor_.look(g, d, mapPose, r->box, here, now_);
  for (auto& patch : floor_.patches(&sunCut_)) {
    Opening* from = nullptr;
    const Panel* side = nullptr;
    SunWindow best{};
    for (auto& p : world.surf.panels) {
      SunWindow s;
      if (p.room != here || !p.wall() || !traceToWindow(patch, sun, slack, p.shape(), &s)) continue;
      Opening* hit = nullptr;
      for (auto& o : world.surf.openings)
        if (o.room == here && dot(o.w.n, p.n) > 0.95f && overlap(o, p.shape(), s) > 0.5f) hit = &o;
      // Light cannot come through a wall that was measured as solid. This rejects rugs.
      int solid = 0, all = 0;
      for (int i = int(s.u0 / Panel::kCell) + 1; i < int(s.u1 / Panel::kCell); i++)
        for (int j = int(s.v0 / Panel::kCell) + 1; j < int(s.v1 / Panel::kCell); j++)
          if (i >= 0 && j >= 0 && i < p.nu && j < p.nv) { all++; solid += world.map.measured(p.at(i, j), p.n); }
      if (all < 6 || solid > all * 0.3f) continue;
      if (!side || (hit && !from) || (!!hit == !!from && s.fill > best.fill)) { from = hit; side = &p; best = s; }
    }
    if (side) {
      sunTurn_ += sunFixes_ < 2 ? best.turn : best.turn * 0.2f;
      sun = turned(turnToMap(sun_), sunTurn_);
      sunFixes_++;
      if (from) {
        from->sunPatch++;
        if (!from->user && from->sunPatch < 8) {
          // Thick walls shade part of the window, so combine the patch with what was seen.
          V3 a = from->w.o - side->o;
          float u0 = std::min(best.u0, dot(a, side->u)), u1 = std::max(best.u1, dot(a, side->u) + from->w.length);
          float v0 = std::min(best.v0, a.y), v1 = std::max(best.v1, a.y + from->w.height);
          from->w = {side->o + side->u * u0 + V3{0, v0, 0}, side->u, side->n, u1 - u0, v1 - v0};
        }
        from->judge(r->box.y0);
      } else {
        Opening o;
        o.id = world.surf.nextOpening++;
        o.room = here;
        o.w = {side->o + side->u * best.u0 + V3{0, best.v0, 0}, side->u, side->n, best.u1 - best.u0, best.v1 - best.v0};
        o.sunPatch = 1;
        world.surf.openings.push_back(o);
      }
      continue;
    }
    // Sunlight where the sun cannot reach: did it bounce off something shiny?
    if (sunFixes_ < 2) continue;
    for (auto& o : world.surf.openings) {
      if (o.room != here || o.user) continue;
      V3 back = sun - o.w.n * (2 * dot(sun, o.w.n));
      SunWindow s;
      if (traceToWindow(patch, back, 0.07f, o.w, &s)) o.strayPatch++;
    }
  }
  if (sunFixes_ < 2) return;
  for (auto& s : findSpots(g, mapPose)) {
    if (dot(s.dir, sun) > 0.97f) continue;  // the sun itself
    // Glare: the surface faces halfway between the sun and us.
    V3 n = normalize(sun - s.dir);
    if (std::fabs(n.y) < 0.12f) world.surf.shiny(here, eye_, s.dir, n, 1);
  }
}

// ---------------------------------------------------------------- names, marks, questions
void Mapper::onDetections(const std::vector<Detection>& found, const GrayImage& cam, const M4& pose) {
  M4 view = rigidInverse(mul(toMap, pose));
  auto frame = [&](const V3* c, int n, float b[4]) {  // box around projected corners
    b[0] = b[1] = 1e9f; b[2] = b[3] = -1e9f;
    for (int i = 0; i < n; i++) {
      V3 p = transform(view, c[i]);
      float z = -p.z;
      if (z < 0.2f || z > 6) return false;
      float x = cam.cx + p.x / z * cam.fx, y = cam.cy - p.y / z * cam.fy;
      b[0] = std::min(b[0], x); b[2] = std::max(b[2], x);
      b[1] = std::min(b[1], y); b[3] = std::max(b[3], y);
    }
    float full = (b[2] - b[0]) * (b[3] - b[1]);
    b[0] = std::max(b[0], 0.f); b[1] = std::max(b[1], 0.f);
    b[2] = std::min(b[2], float(cam.width)); b[3] = std::min(b[3], float(cam.height));
    return b[2] > b[0] && b[3] > b[1] && (b[2] - b[0]) * (b[3] - b[1]) > 0.65f * full;  // mostly in view
  };
  auto iou = [](const float b[4], const Detection& d) {
    float w = std::min(b[2], d.x1) - std::max(b[0], d.x0), h = std::min(b[3], d.y1) - std::max(b[1], d.y0);
    if (w <= 0 || h <= 0) return 0.f;
    return w * h / ((b[2] - b[0]) * (b[3] - b[1]) + (d.x1 - d.x0) * (d.y1 - d.y0) - w * h);
  };
  float b[4];
  for (auto& i : world.items) {
    V3 c[8];
    for (int k = 0; k < 8; k++) c[k] = i.box.corner(k);
    if (i.room != here || !frame(c, 8, b)) continue;
    i.seen++;
    const Detection* best = nullptr;
    for (auto& d : found)
      if (d.label < lPerson && iou(b, d) > 0.4f && (!best || d.score > best->score)) best = &d;
    if (best) i.votes[best->label] += best->score;
  }
  for (auto& o : world.surf.openings) {  // a dark screen can look like an opening
    V3 c[4];
    for (int k = 0; k < 4; k++) c[k] = o.corner(k);
    if (o.room != here || !frame(c, 4, b)) continue;
    for (auto& d : found) if (d.label == lTv && iou(b, d) > 0.5f) o.tv++;
  }
}

bool Mapper::markAt(V3 eye, V3 dir) {
  if (!marking_ || marks_.size() >= 4) return false;
  float nearest = 1e9f;
  V3 hit{};
  int side = -1;
  for (auto& p : world.surf.panels) {
    if (p.room != here || !p.wall() || dot(dir, p.n) > -0.05f) continue;
    if (!marks_.empty() && p.side != markSide_) continue;
    float t = -dot(eye - p.o, p.n) / dot(dir, p.n);
    V3 h = eye + dir * t, d = h - p.o;
    float u = dot(d, p.u);
    if (t < 0.1f || t > nearest || u < -0.3f || u > p.nu * Panel::kCell + 0.3f || d.y < -0.2f ||
        d.y > p.nv * Panel::kCell + 0.2f) continue;
    nearest = t;
    hit = h;
    side = p.side;
  }
  if (side < 0) return false;
  markSide_ = side;
  marks_.push_back(hit);
  return true;
}

int Mapper::question() const {
  if (marking_ && marks_.size() == 4) return -1;
  if (marking_) return 0;
  for (auto& o : world.surf.openings) {
    if (o.room != here || o.user || o.asked || o.walked || o.kind != kUnknown) continue;
    // Only ask when the clues really point to something solid, and several were collected.
    bool solid = o.echo >= 2 || o.glassSpot + o.mirrorSpot >= 2 || (o.copy > 0.5f && o.copied >= 40) || o.sunPatch >= 2;
    if (solid && o.echo + o.silent + o.glassSpot + o.mirrorSpot + o.noSpot + o.sunPatch >= 3) return o.id;
  }
  return 0;
}

void Mapper::answer(int id, int kind) {
  if (id == -1) {
    const Room* r = room();
    if (kind > 0 && r && marks_.size() == 4) world.surf.mark(*r, marks_.data(), markSide_, kind);
    marking_ = false;
    marks_.clear();
  } else if (Opening* o = world.surf.byId(id)) {
    o->asked = true;
    if (kind > 0) { o->kind = kind; o->user = true; o->sure = 1; }
  }
  applyPanes();
}
