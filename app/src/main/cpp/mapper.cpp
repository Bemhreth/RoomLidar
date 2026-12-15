#include "mapper.h"
#include <dirent.h>
#include <unistd.h>
#include <algorithm>

namespace {
const M4 kIdentity{{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}};
constexpr uint32_t kMagic = 0x324C4D52;  // file format marker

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
  world.views.clear();
  world.rooms.clear();
  world.items.clear();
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
  // After a break the phone may be somewhere else: confirm before adding to the map.
  checkUntil_ = world.views.empty() ? 0 : 1;
}

// ---------------------------------------------------------------- every depth frame
void Mapper::onFrame(const DepthFrame& depth, const GrayImage& gray, const M4& pose, double now) {
  now_ = now;
  if (start_ < 0) {
    start_ = now;
    if (checkUntil_ > 0) checkUntil_ = now + 8;
    nextLook_ = nextVanish_ = nextRoom_ = now;
    lastRemoval_ = -100;
    nextClean_ = now;
  }
  if (checkUntil_ > 0 && now > checkUntil_) checkUntil_ = 0;  // trust the phone's own tracking

  M4 mapPose = mul(toMap, pose);
  V3 eye{mapPose.m[12], mapPose.m[13], mapPose.m[14]};
  V3 dir{-mapPose.m[8], -mapPose.m[9], -mapPose.m[10]};

  if (scanning && !checking()) {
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
  for (auto& k : world.views) {
    k.eye = transform(move, k.eye);
    k.dir = transform(move, k.dir) - V3{move.m[12], move.m[13], move.m[14]};
    for (auto& x : k.f) x.p = transform(move, x.p);
    bool fresh = true;
    for (auto& o : old.views)
      if (length(o.eye - k.eye) < 0.6f && dot(o.dir, k.dir) > 0.906f) { fresh = false; break; }
    if (fresh) old.views.push_back(std::move(k));
  }
  for (auto r : world.rooms) {
    moveBox(&r.box, move);
    bool dup = false;
    for (auto& o : old.rooms)
      if (same(o.box, r.box)) { dup = true; if (o.name.empty()) o.name = r.name; break; }
    if (!dup) { r.id = old.nextRoom++; old.rooms.push_back(r); }
  }
  if (!old.scaleChecked && world.scaleChecked) { old.scale = world.scale; old.scaleChecked = true; }
  if (!world.file.empty()) obsolete_.push_back(world.file);
  world = std::move(old);  // objects are found again from the joined map
  world.map.markAllDirty();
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
      t.id = before->id;
      if (time - lastRemoval_ < 20) {  // the camera recently saw through something here
        if (b.volume() < before->box.volume() * 0.6f) {
          // Most of the object is gone, so the rest is only what could not be checked yet.
          Box gone = before->box;
          gone.y0 = mine->box.y0 + 0.08f;
          world.map.erase([&](V3 p) { return gone.contains(p, 0.08f) && p.y > gone.y0; });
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
}
