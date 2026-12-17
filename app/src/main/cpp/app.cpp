// SPDX-License-Identifier: Apache-2.0
#include "app.h"
#include <unistd.h>
#include <algorithm>
#include <chrono>
#include "log.h"

static double seconds() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

void App::setStatus(const std::string& s) {
  std::lock_guard<std::mutex> l(statusLock_);
  status_ = s;
}
std::string App::status() {
  std::lock_guard<std::mutex> l(statusLock_);
  return status_;
}

int App::resume(JNIEnv* env, jobject context, jobject activity, const std::string& folder) {
  if (!opened_) {
    mapper.open(folder);  // places remembered from earlier visits
    opened_ = true;
  }
  if (!session_) {
    ArInstallStatus install;
    ArStatus r = ArCoreApk_requestInstall(env, activity, !installAsked_, &install);
    if (r != AR_SUCCESS) {
      setStatus("This phone does not support ARCore, or its installation was declined.");
      return kFailed;
    }
    if (install == AR_INSTALL_STATUS_INSTALL_REQUESTED) {
      installAsked_ = true;
      return kInstalling;  // we are resumed again when the store is done
    }
    r = ArSession_create(env, context, &session_);
    if (r != AR_SUCCESS) {
      session_ = nullptr;
      setStatus("Could not start ARCore (error " + std::to_string(r) + ").");
      return kFailed;
    }
    int32_t ok = 0;
    ArSession_isDepthModeSupported(session_, AR_DEPTH_MODE_AUTOMATIC, &ok);
    depthOk_ = ok;
    ArFrame_create(session_, &frame_);
    if (!configure()) {
      setStatus("Could not configure ARCore.");
      return kFailed;
    }
  }
  if (ArSession_resume(session_) != AR_SUCCESS) {
    setStatus("The camera is busy. Close other camera apps and try again.");
    return kFailed;
  }
  sessionRunning_ = texturePending_ = geometryPending_ = true;
  mapper.beginSession();
  walk.interrupted();
  lastDepth_ = 0;
  blink_.active = false;
  east_ = north_ = V3{};
  nextPlanes_ = nextSun_ = nextDetect_ = nextPicture_ = 0;
  if (torch_) configure();
  fit_.clear();
  if (sound_) sonar_.start();
  return kReady;
}

void App::pause() {
  sonar_.stop();
  if (sessionRunning_) ArSession_pause(session_);
  sessionRunning_ = false;
  if (walk.active()) walk.survey.write(false);
  if (opened_) mapper.save();
}

bool App::configure() {
  ArConfig* c = nullptr;
  ArConfig_create(session_, &c);
  ArConfig_setDepthMode(session_, c, depthOk_ ? AR_DEPTH_MODE_AUTOMATIC : AR_DEPTH_MODE_DISABLED);
  ArConfig_setFocusMode(session_, c, AR_FOCUS_MODE_AUTO);
  ArConfig_setPlaneFindingMode(session_, c, AR_PLANE_FINDING_MODE_HORIZONTAL_AND_VERTICAL);
  ArConfig_setLightEstimationMode(session_, c, AR_LIGHT_ESTIMATION_MODE_DISABLED);
  ArConfig_setFlashMode(session_, c, torch_ ? AR_FLASH_MODE_TORCH : AR_FLASH_MODE_OFF);
  // LATEST_CAMERA_IMAGE keeps drawing smooth instead of waiting for the camera.
  // Walking waits for each new picture instead, which halves the drawing and keeps it cooler.
  ArConfig_setUpdateMode(session_, c, walkState_ == 1 ? AR_UPDATE_MODE_BLOCKING : AR_UPDATE_MODE_LATEST_CAMERA_IMAGE);
  ArStatus r = ArSession_configure(session_, c);
  ArConfig_destroy(c);
  return r == AR_SUCCESS;
}

void App::surfaceCreated() {
  if (!scene.initGl()) LOGE("OpenGL setup failed");
  texturePending_ = true;
}
void App::surfaceChanged(int rotation, int w, int h) {
  rotation_ = rotation;
  w_ = w;
  h_ = h;
  geometryPending_ = true;
  scene.resize(w, h);
}

void App::drawFrame() {
  if (!sessionRunning_) {
    scene.draw(view_, proj_, nullptr);
    return;
  }
  if (texturePending_) {
    ArSession_setCameraTextureName(session_, scene.cameraTexture());
    texturePending_ = false;
  }
  if (geometryPending_) {
    ArSession_setDisplayGeometry(session_, rotation_, w_, h_);
    geometryPending_ = false;
    uvValid_ = false;
  }
  if (ArSession_update(session_, frame_) != AR_SUCCESS) {
    scene.draw(view_, proj_, nullptr);
    return;
  }
  int32_t changed = 0;
  ArFrame_getDisplayGeometryChanged(session_, frame_, &changed);
  if (changed || !uvValid_) {
    static const float ndc[8] = {-1, -1, 1, -1, -1, 1, 1, 1};
    ArFrame_transformCoordinates2d(session_, frame_, AR_COORDINATES_2D_OPENGL_NORMALIZED_DEVICE_COORDINATES,
                                   4, ndc, AR_COORDINATES_2D_TEXTURE_NORMALIZED, uv_);
    uvValid_ = true;
  }

  ArCamera* camera = nullptr;
  ArFrame_acquireCamera(session_, frame_, &camera);
  ArCamera_getViewMatrix(session_, camera, view_.m);
  ArCamera_getProjectionMatrix(session_, camera, 0.05f, 100.f, proj_.m);
  ArTrackingState tracking;
  ArCamera_getTrackingState(session_, camera, &tracking);

  double now = seconds();
  senses_.now = now;
  if (walkState_ != 0) {
    if (walk.finished()) leaveWalk();
    else if (walkState_ == 2) setStatus("Writing the walk's files...");
    else if (tracking == AR_TRACKING_STATE_TRACKING) {
      if (lostSince_ > 0 && now - lostSince_ > 2) walk.interrupted();
      lostSince_ = 0;
      walkFrame(camera, now);
    } else {
      if (lostSince_ == 0) lostSince_ = now;
      scene.centre = 0;
      setStatus("Position lost: stand still and point at something with texture\n" + walk.survey.summary());
    }
    ArCamera_release(camera);
    scene.here = 0;
    scene.draw(view_, proj_, uv_);
    return;
  }
  senses_.tooDark = false;
  std::string text;
  if (tracking == AR_TRACKING_STATE_TRACKING) {
    if (depthOk_) readDepth(camera, now);
    if (!depthOk_ || autopilot_.out.sparse) readSparsePoints();
    if (now >= nextPlanes_) { nextPlanes_ = now + 1; readPlanes(); }
    if (now >= nextSun_) { nextSun_ = now + 5; updateSun(); }
    std::vector<Detection> found;
    GrayImage taken;
    M4 takenPose;
    if (detector_.poll(&found, &taken, &takenPose)) mapper.onDetections(found, taken, takenPose);
    if (now - lastRoom_ > 1) {
      lastRoom_ = now;
      scene.all = mapper.world.map.estimateRoom();
    }
    text = describe();
  } else {
    if (blink_.active) { blink_.active = false; setLight(blink_.lampFirst); }
    scene.centre = 0;
    wall_ = 0;
    GrayImage unused;
    if (now >= nextPicture_) readPicture(camera, &unused);  // is it simply dark?
    ArTrackingFailureReason why;
    ArCamera_getTrackingFailureReason(session_, camera, &why);
    senses_.tooDark = why == AR_TRACKING_FAILURE_REASON_INSUFFICIENT_LIGHT;
    text = senses_.tooDark ? "Too dark to see"
         : why == AR_TRACKING_FAILURE_REASON_EXCESSIVE_MOTION ? "Moving too fast: slow down"
         : why == AR_TRACKING_FAILURE_REASON_INSUFFICIENT_FEATURES ? "Too plain: aim at something with texture"
         : "Finding position: move the phone slowly";
  }
  ArCamera_release(camera);

  // Let the autopilot pick the tools for this situation.
  senses_.wall = wall_;
  senses_.wallSteady = wall_ > 0 ? now - wallSteadySince_ : 0;
  senses_.soundDone = mapper.world.scaleChecked;
  senses_.micAllowed = mic_;
  senses_.probe = mapper.echoTarget() > 0;
  autopilot_.update(senses_);
  if (autopilot_.on) {
    if (!blink_.active && autopilot_.out.light != torch_) setLight(autopilot_.out.light);
    if (autopilot_.out.sound != sound_) setSound(autopilot_.out.sound);
    text += "\n" + autopilot_.why;
  } else {
    text += "\nManual mode";
  }
  if (sound_) {
    updateSound(wall_, now);
    text += "\n" + soundNote_;
  }
  std::string m = scene.lastMeasure();
  if (!m.empty()) text += "\n" + m;
  setStatus(text);

  if (mapper.moved) {  // joined with a remembered place: its coordinates are used now
    scene.move(mapper.lastMove);
    mapper.moved = false;
    lastRoom_ = 0;
  }
  scene.here = mapper.here;
  scene.estimated = &mapper.estimated;
  scene.estimatedVersion = mapper.estimatedVersion;
  scene.marks = &mapper.corners();
  question_ = mapper.question();
  view_ = mul(view_, rigidInverse(mapper.toMap));
  scene.draw(view_, proj_, uv_);
}

std::string App::describe() const {
  char t[200];
  std::string s;
  const World& w = mapper.world;
  if (mapper.marking()) {
    snprintf(t, sizeof t, "Tap corner %d of 4 of the mirror, window or door", int(mapper.marks()) + 1);
    s = t;
  }
  else if (!mapper.scanning) s = "Paused";
  else if (w.map.full() || w.solid.full()) s = "Memory full: save this scan or forget it";
  else if (mapper.checking()) s = "Checking where I am...";
  else if (!depthOk_) s = "No depth support on this phone: sparse points only, rooms are not recognised";
  else if (w.map.points().size() < 3000) s = "Move the phone slowly sideways to start";
  else if (mapper.knownShare > 0.9f) s = "Already scanned here, skipping. Look somewhere new";
  else {
    snprintf(t, sizeof t, "Scanning (%.0f%% of this view already known)", mapper.knownShare * 100);
    s = t;
  }
  if (const Room* r = mapper.room()) {
    int things = 0;
    for (auto& i : w.items) things += i.room == r->id;
    s += "\n" + (r->name.empty() ? "Room " + std::to_string(r->id) : r->name);
    snprintf(t, sizeof t, ": %.2f x %.2f m, %s%.2f m high, %d object%s", r->box.length() * w.scale,
             r->box.width() * w.scale, r->ceiling ? "" : "about ", r->box.height() * w.scale, things,
             things == 1 ? "" : "s");
    s += t;
  } else if (depthOk_ && w.map.points().size() > 20000) {
    s += "\nRoom not known yet: show me all four walls";
  }
  // What was recognised in this room, with how sure the app is.
  std::string list;
  for (auto& o : w.surf.openings)
    if (o.room == mapper.here && o.kind != kUnknown && o.kind != kSolid) {
      snprintf(t, sizeof t, "%s%s %.0f%%", list.empty() ? "" : ", ", kindName(o.kind), o.sure * 100);
      list += t;
    }
  for (auto& i : w.items)
    if (i.room == mapper.here && i.label) {
      snprintf(t, sizeof t, "%s%s %.0f%%", list.empty() ? "" : ", ", labelName(i.label), i.sure * 100);
      list += t;
    }
  if (!list.empty()) s += "\n" + list;
  if (mapper.sunPatchCut()) s += "\nSunlight on the floor: show me the whole bright patch";
  else if (sunHeight_ > 0.05f && sunHeight_ < 0.35f && !mapper.room()) s += "\nLow sun: a good time to scan plain walls";
  if (mapper.recognised) s += "\nI know this place: ";
  else if (mapper.savedPlaces()) s += "\nNot a place I remember so far: ";
  if (mapper.recognised || mapper.savedPlaces())
    s += std::to_string(w.rooms.size()) + (w.rooms.size() == 1 ? " room" : " rooms") + " mapped";
  return s;
}

// Copies the brightness part of the camera picture and measures how light it is.
void App::readPicture(const ArCamera* camera, GrayImage* g, const M4* pose) {
  ArImage* image = nullptr;
  if (ArFrame_acquireCameraImage(session_, frame_, &image) != AR_SUCCESS) return;
  nextPicture_ = senses_.now + 0.3;
  int32_t w = 0, h = 0, stride = 0, len = 0;
  const uint8_t* y = nullptr;
  ArImage_getWidth(session_, image, &w);
  ArImage_getHeight(session_, image, &h);
  ArImage_getPlaneData(session_, image, 0, &y, &len);
  ArImage_getPlaneRowStride(session_, image, 0, &stride);
  if (y && w > 0 && h > 0 && len >= stride * (h - 1) + w) {
    picture_.resize(size_t(w) * h);
    uint64_t sum = 0;
    for (int r = 0; r < h; r++) {
      memcpy(&picture_[size_t(r) * w], y + size_t(r) * stride, size_t(w));
      if (r % 8 == 0) for (int c = 0; c < w; c += 8) sum += picture_[size_t(r) * w + c];
    }
    if (!blink_.active) senses_.brightness = float(sum) / (((w + 7) / 8) * ((h + 7) / 8));
    ArCameraIntrinsics* k = nullptr;
    ArCameraIntrinsics_create(session_, &k);
    ArCamera_getImageIntrinsics(session_, camera, k);
    int32_t iw = 0, ih = 0;
    ArCameraIntrinsics_getFocalLength(session_, k, &g->fx, &g->fy);
    ArCameraIntrinsics_getPrincipalPoint(session_, k, &g->cx, &g->cy);
    ArCameraIntrinsics_getImageDimensions(session_, k, &iw, &ih);
    ArCameraIntrinsics_destroy(k);
    if (iw > 0 && ih > 0) {
      g->fx *= float(w) / iw; g->cx *= float(w) / iw;
      g->fy *= float(h) / ih; g->cy *= float(h) / ih;
      g->px = picture_.data();
      g->width = w; g->height = h; g->stride = w;
      // About once a second the colour picture goes to the object model.
      int32_t planes = 0, ulen = 0, vlen = 0;
      ArImage_getNumberOfPlanes(session_, image, &planes);
      if (pose && planes == 3) {
        ColourImage c;
        c.y = y; c.width = w; c.height = h; c.yStride = stride;
        ArImage_getPlaneData(session_, image, 1, &c.u, &ulen);
        ArImage_getPlaneData(session_, image, 2, &c.v, &vlen);
        ArImage_getPlaneRowStride(session_, image, 1, &c.uvStride);
        ArImage_getPlanePixelStride(session_, image, 1, &c.uvStep);
        int need = (h / 2 - 1) * c.uvStride + (w / 2 - 1) * c.uvStep + 1;
        if (c.u && c.v && ulen >= need && vlen >= need) {
          if (mapper.here && !blink_.active && senses_.now >= nextDetect_ && detector_.ready()) {
            detector_.submit(c, *g, *pose);
            nextDetect_ = senses_.now + 1;
          }
          const int cw = w / 2, ch = h / 2;
          colour_.y = picture_;
          colour_.u.resize(size_t(cw) * ch);
          colour_.v.resize(size_t(cw) * ch);
          for (int r = 0; r < ch; r++)
            for (int x = 0; x < cw; x++) {
              colour_.u[size_t(r) * cw + x] = c.u[size_t(r) * c.uvStride + size_t(x) * c.uvStep];
              colour_.v[size_t(r) * cw + x] = c.v[size_t(r) * c.uvStride + size_t(x) * c.uvStep];
            }
          colour_.g = *g;
          colour_.g.px = colour_.y.data();
          colourNew_ = true;
        }
      }
    }
  }
  ArImage_release(image);
}

// Takes one picture, switches the lamp, waits for it to settle, takes another and compares.
void App::blink(const ArCamera* camera, const M4& pose, double now) {
  Blink& b = blink_;
  if (!b.active) {
    if (!autopilot_.on || now < b.next || !mapper.wantsBlink()) return;
    GrayImage g;
    readPicture(camera, &g);
    if (!g.px) return;
    b.px = picture_;
    b.g = g;
    b.g.px = b.px.data();
    b.pose = pose;
    b.lampFirst = torch_;
    b.active = true;
    b.due = now + 0.45;
    setLight(!torch_);
    return;
  }
  if (now < b.due) return;
  GrayImage g;
  readPicture(camera, &g);
  if (!g.px && now < b.due + 1) return;  // try again with the next picture
  bool still = pose.m[8] * b.pose.m[8] + pose.m[9] * b.pose.m[9] + pose.m[10] * b.pose.m[10] > 0.99f;
  if (g.px && still) {
    if (b.lampFirst) mapper.onBlink(g, pose, b.g, b.pose);
    else mapper.onBlink(b.g, b.pose, g, pose);
  }
  setLight(b.lampFirst);
  b.active = false;
  b.next = now + 2.5;
}

// Flat surfaces ARCore found by itself support the walls we know.
void App::readPlanes() {
  ArTrackableList* list = nullptr;
  ArTrackableList_create(session_, &list);
  ArSession_getAllTrackables(session_, AR_TRACKABLE_PLANE, list);
  int32_t n = 0;
  ArTrackableList_getSize(session_, list, &n);
  ArPose* pose = nullptr;
  ArPose_create(session_, nullptr, &pose);
  for (int32_t i = 0; i < n; i++) {
    ArTrackable* t = nullptr;
    ArTrackableList_acquireItem(session_, list, i, &t);
    if (!t) continue;
    ArTrackingState state;
    ArTrackable_getTrackingState(session_, t, &state);
    ArPlane* plane = ArAsPlane(t);
    int32_t size = 0;
    if (state == AR_TRACKING_STATE_TRACKING) ArPlane_getPolygonSize(session_, plane, &size);
    if (size >= 6 && size < 2000) {
      std::vector<float> xz(static_cast<size_t>(size));
      ArPlane_getPolygon(session_, plane, xz.data());
      ArPlane_getCenterPose(session_, plane, pose);
      M4 m;
      ArPose_getMatrix(session_, pose, m.m);
      V3 normal{m.m[4], m.m[5], m.m[6]};
      float x0 = 1e9f, x1 = -1e9f, z0 = 1e9f, z1 = -1e9f;
      for (int k = 0; k + 1 < size; k += 2) {
        x0 = std::min(x0, xz[k]); x1 = std::max(x1, xz[k]);
        z0 = std::min(z0, xz[k + 1]); z1 = std::max(z1, xz[k + 1]);
      }
      if (x1 - x0 < 20 && z1 - z0 < 20)
        for (float x = x0; x <= x1; x += 0.1f)
          for (float z = z0; z <= z1; z += 0.1f) {
            bool inside = false;
            for (int a = 0, c = size - 2; a + 1 < size; c = a, a += 2)
              if ((xz[a + 1] > z) != (xz[c + 1] > z) &&
                  x < (xz[c] - xz[a]) * (z - xz[a + 1]) / (xz[c + 1] - xz[a + 1]) + xz[a]) inside = !inside;
            if (inside) mapper.flatPoint(transform(m, {x, 0, z}), normal);
          }
    }
    ArTrackable_release(t);
  }
  ArPose_destroy(pose);
  ArTrackableList_destroy(list);
}

void App::compass(const float q[4], float declination) {
  if (!sessionRunning_ || !frame_) return;
  int64_t stamp = 0;
  ArFrame_getTimestamp(session_, frame_, &stamp);
  if (stamp == 0) return;  // no camera frame yet
  ArPose* pose = nullptr;
  M4 m;
  ArPose_create(session_, nullptr, &pose);
  ArFrame_getAndroidSensorPose(session_, frame_, pose);
  ArPose_getMatrix(session_, pose, m.m);
  ArPose_destroy(pose);
  // Magnetic east and north as seen by the phone: rows of the rotation vector's matrix.
  float x = q[0], y = q[1], z = q[2], w = q[3];
  V3 e{1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)};
  V3 n{2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)};
  float c = std::cos(declination), s = std::sin(declination);
  V3 te = e * c + n * s, tn = n * c - e * s;  // true east and north
  auto toSession = [&](V3 d) {
    return V3{m.m[0] * d.x + m.m[4] * d.y + m.m[8] * d.z, 0, m.m[2] * d.x + m.m[6] * d.y + m.m[10] * d.z};
  };
  float k = length(north_) > 0 ? 0.04f : 1.f;
  east_ = east_ + (toSession(te) - east_) * k;
  north_ = north_ + (toSession(tn) - north_) * k;
}

void App::updateSun() {
  if (!placeKnown_ || length(north_) < 0.3f || length(east_) < 0.3f) { mapper.setSun({0, -1, 0}); return; }
  double unixTime = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
  V3 s = sunDirection(unixTime, lat_, lon_);
  sunHeight_ = s.z;
  V3 n = normalize(north_), e = normalize(east_);
  mapper.setSun(normalize(e * s.x + n * s.y + V3{0, s.z, 0}));
}

void App::tap(float x, float y) {
  if (walkState_ == 1 && tagKind_ >= 0 && !scene.orbit) { placeTag(x, y); return; }
  V3 o, d;
  if (!mapper.marking()) scene.tap(x, y);
  else if (scene.ray(x, y, &o, &d)) mapper.markAt(o, d);
}

// ---------------------------------------------------------------- walking mode
// Walking needs sharp pictures for photos and far points; rooms work with small ones.
// The session must be stopped while the camera is switched.
void App::pickCamera(bool sharp) {
  if (!session_ || !sessionRunning_) return;
  ArCameraConfigFilter* filter = nullptr;
  ArCameraConfigList* list = nullptr;
  ArCameraConfigFilter_create(session_, &filter);
  ArCameraConfigFilter_setFacingDirection(session_, filter, AR_CAMERA_CONFIG_FACING_DIRECTION_BACK);
  ArCameraConfigFilter_setTargetFps(session_, filter, AR_CAMERA_CONFIG_TARGET_FPS_30);
  ArCameraConfigList_create(session_, &list);
  ArSession_getSupportedCameraConfigsWithFilter(session_, filter, list);
  int32_t n = 0, bestArea = sharp ? 0 : 1 << 30, best = -1;
  ArCameraConfigList_getSize(session_, list, &n);
  ArCameraConfig* c = nullptr;
  ArCameraConfig_create(session_, &c);
  for (int32_t i = 0; i < n; i++) {
    int32_t w = 0, h = 0;
    ArCameraConfigList_getItem(session_, list, i, c);
    ArCameraConfig_getImageDimensions(session_, c, &w, &h);
    int32_t area = w * h;
    if (sharp ? area > bestArea && area <= 1920 * 1440 : area < bestArea && area >= 640 * 480) { bestArea = area; best = i; }
  }
  if (best >= 0) {
    ArCameraConfigList_getItem(session_, list, best, c);
    ArSession_pause(session_);
    if (ArSession_setCameraConfig(session_, c) != AR_SUCCESS) LOGE("camera setting refused");
    configure();
    if (ArSession_resume(session_) != AR_SUCCESS) {
      sessionRunning_ = false;
      setStatus("The camera did not restart. Leave the app and open it again.");
    }
    geometryPending_ = texturePending_ = true;
    lastDepth_ = 0;
  }
  ArCameraConfig_destroy(c);
  ArCameraConfigList_destroy(list);
  ArCameraConfigFilter_destroy(filter);
}

bool App::startWalk(const std::string& folder, double unixTime) {
  if (walkState_ != 0 || !sessionRunning_) return false;
  if (!walk.start(folder, unixTime, seconds())) return false;
  mapper.save();
  if (sound_) setSound(false);
  blink_.active = false;
  torch_ = autopilot_.out.light = autopilot_.out.sound = false;
  walkState_ = 1;
  pickCamera(true);
  walkWorld_.map.clear();
  scene.world = &walkWorld_;
  walkWorld_.map.markAllDirty();
  scene.estimated = nullptr;
  scene.marks = nullptr;
  scene.clearMeasure();
  scene.all = RoomBox();
  scene.pins = &pins_;
  pins_.clear();
  east_ = north_ = V3{};
  tagKind_ = -1;
  tagNote_.clear();
  lostSince_ = 0;
  nextWalkDepth_ = nextPins_ = nextNorth_ = 0;
  return true;
}

void App::stopWalk() {
  if (walkState_ != 1) return;
  walk.finish();
  walkState_ = 2;
}

void App::leaveWalk() {
  walkState_ = 0;
  pickCamera(false);
  scene.world = &mapper.world;
  mapper.world.map.markAllDirty();
  walkWorld_.map.clear();
  scene.pins = nullptr;
  scene.clearMeasure();
  scene.all = RoomBox();
  east_ = north_ = V3{};
  mapper.beginSession();  // the camera restarted: find our place again
}

bool App::grabShot(const ArCamera* camera, const M4& pose, CameraShot* s) {
  ArImage* image = nullptr;
  if (ArFrame_acquireCameraImage(session_, frame_, &image) != AR_SUCCESS) return false;
  int32_t w = 0, h = 0, planes = 0, len[3] = {}, row[3] = {}, step[3] = {1, 1, 1};
  const uint8_t* p[3] = {};
  ArImage_getWidth(session_, image, &w);
  ArImage_getHeight(session_, image, &h);
  ArImage_getNumberOfPlanes(session_, image, &planes);
  bool ok = planes == 3 && w >= 320 && h >= 240;
  w = w / 2 * 2;
  h = h / 2 * 2;
  for (int i = 0; i < 3 && ok; i++) {
    ArImage_getPlaneData(session_, image, i, &p[i], &len[i]);
    ArImage_getPlaneRowStride(session_, image, i, &row[i]);
    ArImage_getPlanePixelStride(session_, image, i, &step[i]);
    int pw = i ? w / 2 : w, ph = i ? h / 2 : h;
    ok = p[i] && len[i] >= (ph - 1) * row[i] + (pw - 1) * step[i] + 1;
  }
  if (ok) {
    Yuv& y = s->picture;
    y.width = w; y.height = h;
    y.y.resize(size_t(w) * h);
    y.u.resize(size_t(w / 2) * (h / 2));
    y.v.resize(size_t(w / 2) * (h / 2));
    for (int r = 0; r < h; r++) memcpy(&y.y[size_t(r) * w], p[0] + size_t(r) * row[0], size_t(w));
    for (int r = 0; r < h / 2; r++)
      for (int c = 0; c < w / 2; c++) {
        y.u[size_t(r) * (w / 2) + c] = p[1][size_t(r) * row[1] + size_t(c) * step[1]];
        y.v[size_t(r) * (w / 2) + c] = p[2][size_t(r) * row[2] + size_t(c) * step[2]];
      }
    ArCameraIntrinsics* k = nullptr;
    ArCameraIntrinsics_create(session_, &k);
    ArCamera_getImageIntrinsics(session_, camera, k);
    int32_t iw = 0, ih = 0;
    GrayImage& g = s->lens;
    ArCameraIntrinsics_getFocalLength(session_, k, &g.fx, &g.fy);
    ArCameraIntrinsics_getPrincipalPoint(session_, k, &g.cx, &g.cy);
    ArCameraIntrinsics_getImageDimensions(session_, k, &iw, &ih);
    ArCameraIntrinsics_destroy(k);
    ok = iw > 0 && ih > 0;
    if (ok) {
      g.fx *= float(w) / iw; g.cx *= float(w) / iw; g.fy *= float(h) / ih; g.cy *= float(h) / ih;
      g.width = w; g.height = h; g.stride = w;
    }
    s->pose = pose;
  }
  ArImage_release(image);
  return ok;
}

void App::walkFrame(const ArCamera* camera, double now) {
  ArPose* pose = nullptr;
  M4 m;
  ArPose_create(session_, nullptr, &pose);
  ArCamera_getPose(session_, camera, pose);
  ArPose_getMatrix(session_, pose, m.m);
  ArPose_destroy(pose);
  walk.onPose(m, now);
  Survey& s = walk.survey;
  if (s.newSegment) {  // old points no longer fit this view; they stay in the survey
    s.newSegment = false;
    walk.clearFar();
    walkWorld_.map.clear();
    east_ = north_ = V3{};
  }
  if (depthOk_ && now >= nextWalkDepth_) {
    nextWalkDepth_ = now + (walk.heat() >= 2 ? 0.5 : 0.2);
    readDepth(camera, now);
  }
  if (walk.wantsPicture(now - 0.6)) {  // no depth just now: far points work without it
    CameraShot shot;
    if (grabShot(camera, m, &shot)) walk.onPicture(std::move(shot), DepthFrame(), now);
  }
  walk.hidePeople(detector_);
  if (now >= nextNorth_) { nextNorth_ = now + 0.5; if (length(east_) > 0.3f) s.north(normalize(east_)); }
  for (V3 p : s.fresh) walkWorld_.map.addPoint(p, ReconMap::kMinHits);
  s.fresh.clear();
  if (scene.orbit && now - lastRoom_ > 4) { lastRoom_ = now; scene.all = walkWorld_.map.estimateRoom(); }

  if (now >= nextPins_) {
    nextPins_ = now + 0.5;
    pins_.clear();
    auto here = [&](int node, V3 q) {
      return s.track.nodes[size_t(node)].segment == s.track.nodes.back().segment ? q : s.toSession(s.track.toEarth(node, q));
    };
    for (auto& t : s.tags) {
      if (t.gone) continue;
      std::string name;
      for (const char* c = tagKey(t.kind); *c; c++) name += *c == '_' ? ' ' : char(toupper(*c));
      if (t.kind == tWidth) { char b[24]; snprintf(b, sizeof b, "%.2fm", length(t.at2 - t.at)); name = b; }
      pins_.push_back({here(t.node, t.at), here(t.node, t.at2), t.kind == tWidth, name, t.kind == tKnown ? 2 : 0});
    }
    const auto& n = s.track.nodes;
    for (size_t i = n.size() > 400 ? n.size() - 400 : 1; i < n.size(); i++)
      if (n[i].segment == n[i - 1].segment && n[i].segment == n.back().segment)
        pins_.push_back({n[i - 1].at - V3{0, 1.3f, 0}, n[i].at - V3{0, 1.3f, 0}, true, "", 1});
  }
  std::string text = s.summary();
  if (s.awaitingSecond()) text += "\nTap the other edge of the road";
  else if (!tagNote_.empty()) text += "\n" + tagNote_;
  if (walk.heat() >= 3) text += "\nPhone very hot: photos and far points paused. Take a break in the shade";
  else if (walk.heat() >= 2) text += "\nPhone warm: working more slowly";
  std::string d = scene.lastMeasure();
  if (!d.empty()) text += "\n" + d;
  setStatus(text);
}

void App::placeTag(float x, float y) {
  V3 eye, dir, ground, seen;
  if (!scene.ray(x, y, &eye, &dir)) return;
  Survey& s = walk.survey;
  float ge = 0;
  bool onGround = s.hitGround(eye, dir, &ground, &ge), onPoint = walkWorld_.map.pick(eye, dir, &seen);
  float r = onPoint ? length(seen - eye) : 0, pe = 0.03f + 0.0015f * r * r;
  // Things on the road sit on the ground; signs, doors and lamps are where they were seen.
  bool flat = tagKind_ == tBump || tagKind_ == tPothole || tagKind_ == tWidth || tagKind_ == tCrossing ||
              tagKind_ == tJunction || tagKind_ == tDrain || tagKind_ == tSidewalk;
  bool useGround = onGround && (!onPoint || (flat && length(ground - eye) < 12));
  if (!useGround && !onPoint) { tagNote_ = "Nothing measured there: go closer or aim lower"; return; }
  int i = s.tag(tagKind_, useGround ? ground : seen, useGround ? ge : pe, seconds());
  nextPins_ = 0;
  if (i < 0) return;
  char t[80];
  snprintf(t, sizeof t, "Tagged: %s, %.1f m away", tagKey(tagKind_), length((useGround ? ground : seen) - eye));
  for (char* c = t; *c; c++) if (*c == '_') *c = ' ';
  tagNote_ = t;
  if (tagKind_ == tKnown) nameFor_ = -(i + 1);
  else if (tagHasName(tagKind_)) nameFor_ = i + 1;
}

void App::nameTag(int i, const std::string& name) {
  if (walk.active() && i >= 0 && size_t(i) < walk.survey.tags.size()) walk.survey.tags[size_t(i)].name = name;
}
void App::knownPoint(int i, LatLon at, bool hasHeight, bool use) {
  if (walk.active()) walk.survey.knownPoint(i, at, hasHeight, use);
}
void App::gps(LatLon at, float h, float v, bool external, double age) {
  if (walk.active()) walk.survey.gps(at, h, v, external, seconds() - age);
}

void App::setLight(bool on) {
  torch_ = on;
  if (sessionRunning_) configure();
}

void App::readDepth(const ArCamera* camera, double now) {
  ArImage* depth = nullptr;
  if (ArFrame_acquireRawDepthImage16Bits(session_, frame_, &depth) != AR_SUCCESS) return;
  int64_t stamp = 0;
  ArImage_getTimestamp(session_, depth, &stamp);
  ArImage* conf = nullptr;
  // Same timestamp = an old depth map re-projected, with nothing new in it.
  if (stamp != lastDepth_ &&
      ArFrame_acquireRawDepthConfidenceImage(session_, frame_, &conf) == AR_SUCCESS) {
    lastDepth_ = stamp;
    DepthFrame f;
    int32_t len = 0, cw = 0, ch = 0;
    ArImage_getWidth(session_, depth, &f.width);
    ArImage_getHeight(session_, depth, &f.height);
    ArImage_getWidth(session_, conf, &cw);
    ArImage_getHeight(session_, conf, &ch);
    ArImage_getPlaneData(session_, depth, 0, &f.depth, &len);
    ArImage_getPlaneRowStride(session_, depth, 0, &f.depthRowStride);
    ArImage_getPlanePixelStride(session_, depth, 0, &f.depthPixelStride);
    ArImage_getPlaneData(session_, conf, 0, &f.conf, &len);
    ArImage_getPlaneRowStride(session_, conf, 0, &f.confRowStride);
    ArImage_getPlanePixelStride(session_, conf, 0, &f.confPixelStride);

    ArCameraIntrinsics* k = nullptr;
    ArCameraIntrinsics_create(session_, &k);
    ArCamera_getTextureIntrinsics(session_, camera, k);
    int32_t iw = 0, ih = 0;
    ArCameraIntrinsics_getFocalLength(session_, k, &f.fx, &f.fy);
    ArCameraIntrinsics_getPrincipalPoint(session_, k, &f.cx, &f.cy);
    ArCameraIntrinsics_getImageDimensions(session_, k, &iw, &ih);
    ArCameraIntrinsics_destroy(k);

    if (f.depth && f.conf && iw > 0 && ih > 0 && cw == f.width && ch == f.height) {
      float sx = float(f.width) / iw, sy = float(f.height) / ih;
      f.fx *= sx; f.cx *= sx; f.fy *= sy; f.cy *= sy;
      ArPose* pose = nullptr;
      M4 m;
      ArPose_create(session_, nullptr, &pose);
      ArCamera_getPose(session_, camera, pose);
      ArPose_getMatrix(session_, pose, m.m);
      ArPose_destroy(pose);
      scene.centre = centreDistance(f);
      if (walkState_ == 1) {
        CameraShot shot;
        if (walk.wantsPicture(now) && grabShot(camera, m, &shot)) walk.onPicture(std::move(shot), f, now);
        walk.onDepth(f, m);
        ArImage_release(conf);
        ArImage_release(depth);
        return;
      }
      int usable = 0, looked = 0;
      for (int v = 0; v < f.height; v += 4)
        for (int u = 0; u < f.width; u += 4, looked++)
          usable += f.mm(u, v) > 0 && f.confidence(u, v) >= ReconMap::kMinConfidence;
      senses_.depthShare += (float(usable) / looked - senses_.depthShare) * 0.1f;
      GrayImage g;
      if (now >= nextPicture_ && !blink_.active) readPicture(camera, &g, &m);
      // ARCore's smoothed depth is partly guessed, so it only supports other evidence.
      ArImage* smooth = nullptr;
      DepthFrame soft;
      if (ArFrame_acquireDepthImage16Bits(session_, frame_, &smooth) == AR_SUCCESS) {
        soft = f;
        soft.conf = nullptr;
        ArImage_getWidth(session_, smooth, &soft.width);
        ArImage_getHeight(session_, smooth, &soft.height);
        ArImage_getPlaneData(session_, smooth, 0, &soft.depth, &len);
        ArImage_getPlaneRowStride(session_, smooth, 0, &soft.depthRowStride);
        ArImage_getPlanePixelStride(session_, smooth, 0, &soft.depthPixelStride);
        float kx = float(soft.width) / f.width, ky = float(soft.height) / f.height;
        soft.fx *= kx; soft.cx *= kx; soft.fy *= ky; soft.cy *= ky;
      }
      mapper.onFrame(f, g, m, now, soft, colourNew_ ? &colour_ : nullptr);
      colourNew_ = false;
      if (smooth) ArImage_release(smooth);
      blink(camera, m, now);
      float w = facingWall(f);
      if (w <= 0 || std::fabs(w - wall_) > 0.025f) { wallSteadySince_ = now; wall_ = w; }
      else wall_ += (w - wall_) * 0.3f;
    }
  }
  if (conf) ArImage_release(conf);
  ArImage_release(depth);
}

// Phones without depth still give ARCore's sparse tracking points.
void App::readSparsePoints() {
  ArPointCloud* pc = nullptr;
  if (mapper.checking()) return;
  M4 cam = rigidInverse(view_);
  V3 eye{cam.m[12], cam.m[13], cam.m[14]};
  if (ArFrame_acquirePointCloud(session_, frame_, &pc) != AR_SUCCESS) return;
  int64_t stamp = 0;
  ArPointCloud_getTimestamp(session_, pc, &stamp);
  if (stamp != lastCloud_) {
    lastCloud_ = stamp;
    int32_t n = 0;
    const float* p = nullptr;
    ArPointCloud_getNumberOfPoints(session_, pc, &n);
    ArPointCloud_getData(session_, pc, &p);
    for (int i = 0; i < n; i++, p += 4)
      if (p[3] > 0.3f) mapper.addSparse({p[0], p[1], p[2]}, eye);
  }
  ArPointCloud_release(pc);
}

void App::updateSound(float wall, double now) {
  if (!sonar_.running()) {
    soundNote_ = "Sound: speaker or microphone unavailable";
    return;
  }
  float echo = 0, loud = 0;
  bool heard = sonar_.poll(&echo, &loud);
  if (heard && wall > 0 && echo > 0 && std::fabs(echo - wall) < 0.12f)
    wallLoudness_ = wallLoudness_ > 0 ? wallLoudness_ + (loud - wallLoudness_) * 0.2f : loud;
  if (heard && mapper.echoTarget() > 0) {
    // In front of a possible window or mirror: does something solid answer at the wall?
    float k = 1, off = -0.03f;
    fit_.solve(&k, &off);
    mapper.onEcho(echo > 0 ? (echo - off) / k : 0, wallLoudness_ <= 0 || loud > 0.35f * wallLoudness_);
    soundNote_ = "Sound: listening for glass";
    return;
  }
  if (heard && echo > 0) {
    soundMetres_ = echo;
    lastEcho_ = now;
    // Only compare when the phone is still and squarely facing one flat surface.
    if (wall > 0 && now - wallSteadySince_ > 0.5) fit_.add(wall, echo);
  }
  float scale, offset;
  char t[128];
  if (fit_.solve(&scale, &offset)) {
    // Below 2.5 % the two agree within what sound itself can resolve.
    mapper.world.scale = std::fabs(scale - 1) > 0.025f ? scale : 1.f;
    mapper.world.scaleChecked = true;
    if (mapper.world.scale != 1)
      snprintf(t, sizeof t, "Sound: distances corrected by %+.1f %%", (scale - 1) * 100);
    else
      snprintf(t, sizeof t, "Sound: confirms the camera's distances");
  } else if (wall <= 0) {
    snprintf(t, sizeof t, "Sound: point straight at a bare wall, 0.5 to 3 m away");
  } else if (now - lastEcho_ > 1) {
    snprintf(t, sizeof t, "Sound: no echo heard, turn the volume up");
  } else {
    snprintf(t, sizeof t, "Sound %.2f m, camera %.2f m (%d readings)\nHold still, then repeat nearer and farther",
             soundMetres_, wall, int(fit_.count()));
  }
  soundNote_ = t;
}

void App::setSound(bool on) {
  sound_ = on;
  soundNote_.clear();
  if (on) { if (sessionRunning_) sonar_.start(); }
  else sonar_.stop();
}

void App::command(int id) {
  switch (id) {  // keep in step with MainActivity
    case 0: mapper.scanning = !mapper.scanning; break;
    case 1: scene.orbit = !scene.orbit; break;
    case 2: scene.showCamera = !scene.showCamera; break;
    case 3: scene.look = Scene::Look((scene.look + 1) % 3); break;
    case 4: autopilot_.on = false; setLight(!torch_); break;
    case 5: scene.undoMeasure(); break;
    case 6:
    case 7:
      if (id == 6) mapper.forgetHere(); else mapper.forgetAll();
      scene.clearMeasure();
      scene.all = RoomBox();
      fit_.clear();
      break;
    case 8:
      autopilot_.on = !autopilot_.on;
      autopilot_.out.light = torch_;
      autopilot_.out.sound = false;
      break;
    case 10: mapper.startMarking(); break;
    case 9: autopilot_.on = false; setSound(!sound_); break;
  }
}

bool App::save(int fd) {
  FILE* f = fdopen(fd, "wb");
  if (!f) { close(fd); return false; }
  World& w = mapper.world;
  w.solid.remesh(1 << 20, {});
  bool ok = w.solid.triangles() ? w.solid.writePly(f, w.scale) : w.map.writePly(f, w.scale);
  return fclose(f) == 0 && ok;
}
