#include "app.h"
#include <unistd.h>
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

int App::resume(JNIEnv* env, jobject context, jobject activity) {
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
  if (sound_) sonar_.start();
  return kReady;
}

void App::pause() {
  sonar_.stop();
  if (sessionRunning_) ArSession_pause(session_);
  sessionRunning_ = false;
}

bool App::configure() {
  ArConfig* c = nullptr;
  ArConfig_create(session_, &c);
  ArConfig_setDepthMode(session_, c, depthOk_ ? AR_DEPTH_MODE_AUTOMATIC : AR_DEPTH_MODE_DISABLED);
  ArConfig_setFocusMode(session_, c, AR_FOCUS_MODE_AUTO);
  ArConfig_setPlaneFindingMode(session_, c, AR_PLANE_FINDING_MODE_DISABLED);
  ArConfig_setLightEstimationMode(session_, c, AR_LIGHT_ESTIMATION_MODE_DISABLED);
  ArConfig_setFlashMode(session_, c, torch_ ? AR_FLASH_MODE_TORCH : AR_FLASH_MODE_OFF);
  // LATEST_CAMERA_IMAGE keeps drawing smooth instead of waiting for the camera.
  ArConfig_setUpdateMode(session_, c, AR_UPDATE_MODE_LATEST_CAMERA_IMAGE);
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

  std::string text;
  if (tracking == AR_TRACKING_STATE_TRACKING) {
    if (depthOk_) readDepth(camera);
    else if (scanning_) readSparsePoints();
    double now = seconds();
    if (now - lastRoom_ > 1) {
      lastRoom_ = now;
      scene.room = scene.map.estimateRoom();
    }
    if (scene.map.full()) text = "Point limit reached. Save or clear.";
    else if (scene.map.points().size() < 3000) text = "Move the phone slowly sideways to start";
    else text = scanning_ ? "Scanning" : "Paused";
    if (!depthOk_) text += "\nNo depth support on this phone: showing sparse points only";
  } else {
    scene.centre = 0;
    ArTrackingFailureReason why;
    ArCamera_getTrackingFailureReason(session_, camera, &why);
    text = why == AR_TRACKING_FAILURE_REASON_INSUFFICIENT_LIGHT ? "Too dark: turn on Light"
         : why == AR_TRACKING_FAILURE_REASON_EXCESSIVE_MOTION ? "Moving too fast: slow down"
         : why == AR_TRACKING_FAILURE_REASON_INSUFFICIENT_FEATURES ? "Too plain: aim at something with texture"
         : "Finding position: move the phone slowly";
  }
  ArCamera_release(camera);

  if (sound_) updateSound(wall_, seconds());

  char t[160];
  if (scene.room.valid) {
    snprintf(t, sizeof t, "\nRoom %.2f x %.2f m, height %.2f m", scene.room.length * scene.scale,
             scene.room.width * scene.scale, scene.room.height * scene.scale);
    text += t;
  }
  std::string m = scene.lastMeasure();
  if (!m.empty()) text += "\n" + m;
  if (sound_) text += "\n" + soundNote_;
  setStatus(text);
  scene.draw(view_, proj_, uv_);
}

void App::readDepth(const ArCamera* camera) {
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
      if (scanning_) scene.map.integrate(f, m);
      if (sound_) {
        float w = facingWall(f);
        if (w <= 0 || std::fabs(w - wall_) > 0.025f) wallSteadySince_ = seconds();
        if (w <= 0 || wall_ <= 0 || std::fabs(w - wall_) > 0.025f) wall_ = w;
        else wall_ += (w - wall_) * 0.3f;
      }
    }
  }
  if (conf) ArImage_release(conf);
  ArImage_release(depth);
}

// Phones without depth still give ARCore's sparse tracking points.
void App::readSparsePoints() {
  ArPointCloud* pc = nullptr;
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
      if (p[3] > 0.3f) scene.map.addPoint({p[0], p[1], p[2]}, ReconMap::kMinHits);
  }
  ArPointCloud_release(pc);
}

void App::updateSound(float wall, double now) {
  if (!sonar_.running()) {
    soundNote_ = "Sound: speaker or microphone unavailable";
    return;
  }
  float echo = 0;
  if (sonar_.poll(&echo) && echo > 0) {
    soundMetres_ = echo;
    lastEcho_ = now;
    // Only compare when the phone is still and squarely facing one flat surface.
    if (wall > 0 && now - wallSteadySince_ > 0.5) fit_.add(wall, echo);
  }
  float scale, offset;
  char t[128];
  if (fit_.solve(&scale, &offset)) {
    // Below 2.5 % the two agree within what sound itself can resolve.
    scene.scale = std::fabs(scale - 1) > 0.025f ? scale : 1.f;
    if (scene.scale != 1)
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
  wall_ = 0;
  if (on) { if (sessionRunning_) sonar_.start(); }
  else sonar_.stop();
}

void App::command(int id) {
  switch (id) {  // keep in step with MainActivity
    case 0: scanning_ = !scanning_; break;
    case 1: scene.orbit = !scene.orbit; break;
    case 2: scene.showCamera = !scene.showCamera; break;
    case 3: scene.colourByHeight = !scene.colourByHeight; break;
    case 4:
      torch_ = !torch_;
      if (sessionRunning_) configure();
      break;
    case 5: scene.undoMeasure(); break;
    case 6: scene.reset(); fit_.clear(); break;
  }
}

bool App::save(int fd) {
  FILE* f = fdopen(fd, "wb");
  if (!f) { close(fd); return false; }
  bool ok = scene.map.writePly(f, scene.scale);
  return fclose(f) == 0 && ok;
}
