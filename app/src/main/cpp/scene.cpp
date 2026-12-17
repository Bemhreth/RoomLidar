// SPDX-License-Identifier: Apache-2.0
#include "scene.h"
#include <GLES2/gl2ext.h>
#include <algorithm>
#include <cstddef>
#include "log.h"

namespace {
const char* kCamVs = R"(#version 300 es
layout(location=0) in vec2 aUv;
out vec2 vUv;
void main() {
  vec2 p = vec2(float(gl_VertexID & 1), float(gl_VertexID >> 1)) * 2.0 - 1.0;
  gl_Position = vec4(p, 0.0, 1.0);
  vUv = aUv;
})";
const char* kCamFs = R"(#version 300 es
#extension GL_OES_EGL_image_external_essl3 : require
precision mediump float;
uniform samplerExternalOES uTex;
in vec2 vUv;
out vec4 o;
void main() { o = vec4(texture(uTex, vUv).rgb * 0.55, 1.0); }  // dimmed so points stand out
)";
const char* kPtsVs = R"(#version 300 es
layout(location=0) in vec4 aPoint;  // xyz + number of sightings
uniform mat4 uViewProj;
uniform vec3 uEye;
uniform vec4 uRange;   // min height, max height, hide above, colour mode
uniform vec2 uDist;    // distance of the first colour, length of the scale
uniform vec4 uPlain;   // one colour for all points if w > 0
uniform vec2 uSize;    // voxel size in pixels at 1 m, minimum sightings
out vec3 vCol;
vec3 rainbow(float t) {  // red (0) -> yellow -> green -> blue (1)
  float h = clamp(t, 0.0, 1.0) * 4.0;
  return clamp(vec3(abs(h - 3.5) - 1.5, 2.0 - abs(h - 2.0), h - 2.0), 0.0, 1.0);
}
void main() {
  float d = distance(aPoint.xyz, uEye);
  if (aPoint.w < uSize.y || aPoint.y > uRange.z) {
    gl_Position = vec4(2.0, 2.0, 2.0, 1.0);  // outside the screen
    gl_PointSize = 1.0;
    vCol = vec3(0.0);
    return;
  }
  gl_Position = uViewProj * vec4(aPoint.xyz, 1.0);
  gl_PointSize = clamp(uSize.x / max(gl_Position.w, 0.05), 1.5, 24.0);
  float t = uRange.w > 0.5
      ? 1.0 - (aPoint.y - uRange.x) / max(uRange.y - uRange.x, 0.05)
      : (d - uDist.x) / uDist.y;
  vCol = uPlain.w > 0.0 ? uPlain.rgb : rainbow(t);
})";
const char* kPtsFs = R"(#version 300 es
precision mediump float;
in vec3 vCol;
out vec4 o;
void main() {
  vec2 p = gl_PointCoord * 2.0 - 1.0;
  if (dot(p, p) > 1.0) discard;
  o = vec4(vCol, 1.0);
})";
const char* kSolidVs = R"(#version 300 es
layout(location=0) in vec3 aPos;
layout(location=1) in vec4 aNormal;
layout(location=2) in vec4 aCol;
uniform mat4 uViewProj;
uniform vec3 uEye;
out vec3 vCol;
out float vY;
void main() {
  gl_Position = uViewProj * vec4(aPos, 1.0);
  vec3 n = normalize(aNormal.xyz + vec3(0.0, 1e-4, 0.0));
  // Mostly the real colour, with soft light so that edges and shapes stay visible.
  float light = 0.72 + 0.18 * abs(dot(n, normalize(uEye - aPos))) + 0.14 * n.y;
  vec3 c = mix(vec3(0.55, 0.5, 0.75), aCol.rgb, clamp(aCol.a * 1.3, 0.0, 1.0));  // guessed areas turn violet
  vCol = c * light;
  vY = aPos.y;
})";
const char* kSolidFs = R"(#version 300 es
precision mediump float;
in vec3 vCol;
in float vY;
uniform highp float uCut;
uniform vec4 uTint;   // w: how much of the real colour is replaced
uniform float uAlpha;
out vec4 o;
void main() {
  if (vY > uCut) discard;
  float grey = dot(vCol, vec3(0.3, 0.59, 0.11));
  o = vec4(mix(vCol, uTint.rgb * (0.6 + 0.6 * grey), uTint.w), uAlpha);
})";
const char* k2dVs = R"(#version 300 es
layout(location=0) in vec2 aPos;
layout(location=1) in vec4 aCol;
uniform vec2 uScreen;
out vec4 vCol;
void main() {
  gl_Position = vec4(aPos.x / uScreen.x * 2.0 - 1.0, 1.0 - aPos.y / uScreen.y * 2.0, 0.0, 1.0);
  vCol = aCol;
})";
const char* k2dFs = R"(#version 300 es
precision mediump float;
in vec4 vCol;
out vec4 o;
void main() { o = vCol; }
)";

GLuint compile(GLenum type, const char* src) {
  GLuint s = glCreateShader(type);
  glShaderSource(s, 1, &src, nullptr);
  glCompileShader(s);
  GLint ok = 0;
  glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
  if (!ok) {
    char log[1024] = "";
    glGetShaderInfoLog(s, sizeof log, nullptr, log);
    LOGE("shader: %s", log);
    glDeleteShader(s);
    return 0;
  }
  return s;
}
GLuint program(const char* vs, const char* fs) {
  GLuint a = compile(GL_VERTEX_SHADER, vs), b = compile(GL_FRAGMENT_SHADER, fs);
  if (!a || !b) return 0;
  GLuint p = glCreateProgram();
  glAttachShader(p, a);
  glAttachShader(p, b);
  glLinkProgram(p);
  glDeleteShader(a);
  glDeleteShader(b);
  GLint ok = 0;
  glGetProgramiv(p, GL_LINK_STATUS, &ok);
  if (!ok) { LOGE("program link failed"); return 0; }
  return p;
}

const float kWhite[4] = {1, 1, 1, 1}, kCyan[4] = {0.3f, 0.95f, 1, 1};
const float kYellow[4] = {1, 0.85f, 0.2f, 1}, kDark[4] = {0, 0, 0, 0.65f};
const float kOrange[4] = {1, 0.6f, 0.25f, 1}, kGrey[4] = {0.6f, 0.6f, 0.65f, 1};
const float kPink[4] = {1, 0.45f, 0.85f, 1}, kGreen[4] = {0.4f, 1, 0.5f, 1};

// Seven-segment digits: bits are top, upper-left, upper-right, middle, lower-left,
// lower-right, bottom.
const uint8_t kDigit[10] = {0b1110111, 0b0100100, 0b1011101, 0b1101101, 0b0101110,
                            0b1101011, 0b1111011, 0b0100101, 0b1111111, 0b1101111};
const float kSeg[7][4] = {{0, 0, 1, 0},   {0, 0, 0, .5f}, {1, 0, 1, .5f}, {0, .5f, 1, .5f},
                          {0, .5f, 0, 1}, {1, .5f, 1, 1}, {0, 1, 1, 1}};
}  // namespace

bool Scene::initGl() {
  progCam_ = program(kCamVs, kCamFs);
  progPts_ = program(kPtsVs, kPtsFs);
  prog2d_ = program(k2dVs, k2dFs);
  progSolid_ = program(kSolidVs, kSolidFs);
  pieces_.clear();

  glGenTextures(1, &camTex_);
  glBindTexture(GL_TEXTURE_EXTERNAL_OES, camTex_);
  glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

  glGenVertexArrays(1, &ptsVao_);
  glGenBuffers(1, &ptsVbo_);
  glBindVertexArray(ptsVao_);
  glBindBuffer(GL_ARRAY_BUFFER, ptsVbo_);
  glBufferData(GL_ARRAY_BUFFER, ReconMap::kMaxPoints * sizeof(MapPoint), nullptr, GL_DYNAMIC_DRAW);
  glEnableVertexAttribArray(0);
  glVertexAttribPointer(0, 4, GL_FLOAT, GL_FALSE, sizeof(MapPoint), nullptr);
  world->map.markAllDirty();

  glGenVertexArrays(1, &estVao_);
  glGenBuffers(1, &estVbo_);
  glBindVertexArray(estVao_);
  glBindBuffer(GL_ARRAY_BUFFER, estVbo_);
  glEnableVertexAttribArray(0);
  glVertexAttribPointer(0, 4, GL_FLOAT, GL_FALSE, sizeof(MapPoint), nullptr);
  estShown_ = -1;

  glGenVertexArrays(1, &dynVao_);
  glGenBuffers(1, &dynVbo_);
  return progCam_ && progPts_ && prog2d_ && progSolid_;
}

void Scene::orbitCamera(M4* view, M4* proj) {
  // Frame the known rooms. Before any room is known, frame the points themselves.
  V3 lo{1e9f, 1e9f, 1e9f}, hi{-1e9f, -1e9f, -1e9f};
  auto add = [&](V3 p) {
    lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
    hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
  };
  if (!world->rooms.empty()) {
    for (auto& r : world->rooms) for (int i = 0; i < 8; i++) add(r.box.corner(i));
  } else if (all.valid) {
    for (V3 c : all.corner) add(c);
  } else {
    add(eye_ - V3{2, 1.5f, 2});
    add(eye_ + V3{2, 1.5f, 2});
  }
  V3 target = (lo + hi) * 0.5f;
  float size = std::min(1500.f, std::max(2.f, length(hi - lo)));
  float aspect = float(w_) / h_;
  float fov = 0.9f, dist = size * 0.55f / std::tan(fov / 2) / std::min(1.f, aspect * 1.2f) * zoom_;
  V3 eye = target + V3{std::cos(pitch_) * std::sin(yaw_), std::sin(pitch_),
                       std::cos(pitch_) * std::cos(yaw_)} * dist;
  *view = rigidInverse(cameraPose(eye, target, {0, 1, 0}));
  *proj = perspective(fov, aspect, std::max(0.05f, dist * 0.01f), dist + size * 3);
  start_ = std::max(0.f, dist - size * 0.5f);
  reach_ = size;
}

void Scene::draw(const M4& view, const M4& proj, const float* uv) {
  view_ = view;
  proj_ = proj;
  start_ = 0;
  reach_ = 5;
  taken_.clear();
  if (orbit) orbitCamera(&view_, &proj_);
  viewProj_ = mul(proj_, view_);
  M4 pose = rigidInverse(view_);
  eye_ = {pose.m[12], pose.m[13], pose.m[14]};

  glDepthMask(GL_TRUE);
  glClearColor(0.02f, 0.02f, 0.04f, 1);
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

  if (!orbit && showCamera && uv) {
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    glUseProgram(progCam_);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_EXTERNAL_OES, camTex_);
    glUniform1i(glGetUniformLocation(progCam_, "uTex"), 0);
    glBindVertexArray(dynVao_);
    glBindBuffer(GL_ARRAY_BUFFER, dynVbo_);
    glBufferData(GL_ARRAY_BUFFER, 8 * sizeof(float), uv, GL_STREAM_DRAW);
    glEnableVertexAttribArray(0);
    glDisableVertexAttribArray(1);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, nullptr);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
  }
  world->solid.remesh(2, eye_);
  if (look == kSolidLook && !world->solid.empty()) drawSolid();
  drawPoints();

  char t[64];
  const float scale = world->scale;  // correction from sound ranging
  if (orbit) {
    for (auto& r : world->rooms) {
      bool mine = r.id == here;
      drawBox(r.box, mine ? 3 : 1.5f, mine ? kWhite : kGrey);
      snprintf(t, sizeof t, "R%d", r.id);
      V3 f = r.box.centre();
      f.y = r.box.y0;
      label3(f, t, mine ? kWhite : kGrey);
      const V3 c0 = r.box.corner(0);
      const float sizes[3] = {r.box.length(), r.box.height(), r.box.width()};
      for (int k = 0; mine && k < 3; k++) {
        snprintf(t, sizeof t, "%.2fm", sizes[k] * scale);
        label3((c0 + r.box.corner(1 << k)) * 0.5f, t, kWhite);
      }
    }
  } else {
    for (auto& i : world->items) {
      if (i.room != here) continue;
      drawBox(i.box, 2, kOrange);
      if (!i.label) continue;
      std::string name;
      for (const char* c = labelName(i.label); *c; c++) name += char(toupper(*c));
      V3 top = i.box.centre();
      top.y = i.box.y1;
      label3(top, name.c_str(), kOrange);
    }
  }
  for (auto& o : world->surf.openings) {
    if (!orbit && o.room != here) continue;
    const float* c = o.kind == kMirror ? kPink : o.kind == kWindow ? kCyan : o.kind == kDoor ? kGreen : kGrey;
    static const int e[4][2] = {{0, 1}, {1, 3}, {3, 2}, {2, 0}};
    for (auto& q : e) line3(o.corner(q[0]), o.corner(q[1]), 4, c);
    std::string name;
    for (const char* p = kindName(o.kind); *p; p++) name += char(toupper(*p));
    if (o.kind == kUnknown) name += '?';
    label3((o.corner(0) + o.corner(3)) * 0.5f, name.c_str(), c);
  }
  if (orbit) {
    for (auto& i : world->items) {
      drawBox(i.box, 2, kOrange);
      if (i.room != here) continue;
      std::string name;
      if (i.label) {
        for (const char* c = labelName(i.label); *c; c++) name += char(toupper(*c));
        name += ' ';
      }
      snprintf(t, sizeof t, "%s%.1fx%.1fx%.1fm", name.c_str(), i.box.length() * scale, i.box.width() * scale,
               i.box.height() * scale);
      V3 top = i.box.centre();
      top.y = i.box.y1;
      label3(top, t, kOrange);
    }
  }
  if (pins)
    for (auto& p : *pins) {
      const float* c = p.tint == 1 ? kGreen : p.tint == 2 ? kCyan : kOrange;
      if (p.line) line3(p.a, p.b, 4, c);
      float x, y;
      if (p.text.empty()) continue;
      if (project(p.a, &x, &y)) { line2(x - 9, y - 9, x + 9, y + 9, 4, c); line2(x - 9, y + 9, x + 9, y - 9, 4, c); }
      label3((p.a + p.b) * 0.5f + V3{0, 0.15f, 0}, p.text.c_str(), c);
    }
  if (marks)
    for (size_t i = 0; i < marks->size(); i++) {
      float x, y;
      if (project((*marks)[i], &x, &y)) { line2(x - 14, y, x + 14, y, 5, kPink); line2(x, y - 14, x, y + 14, 5, kPink); }
      if (i) line3((*marks)[i - 1], (*marks)[i], 4, kPink);
    }
  float r = std::max(8.f, std::min(w_, h_) * 0.014f);
  for (size_t i = 0; i < measure_.size(); i++) {
    float x, y;
    if (project(measure_[i], &x, &y)) {
      line2(x - r, y, x + r, y, 4, kYellow);
      line2(x, y - r, x, y + r, 4, kYellow);
    }
    if (i & 1) {
      line3(measure_[i - 1], measure_[i], 4, kYellow);
      snprintf(t, sizeof t, "%.2fm", length(measure_[i] - measure_[i - 1]) * scale);
      label3((measure_[i - 1] + measure_[i]) * 0.5f, t, kYellow);
    }
  }
  if (!orbit) {
    float x = w_ * 0.5f, y = h_ * 0.5f;
    line2(x - 3 * r, y, x - r, y, 3, kCyan);
    line2(x + r, y, x + 3 * r, y, 3, kCyan);
    line2(x, y - 3 * r, x, y - r, 3, kCyan);
    line2(x, y + r, x, y + 3 * r, 3, kCyan);
    if (centre > 0) {
      snprintf(t, sizeof t, "%.2fm", centre * scale);
      label(x, y + 6.5f * r, t, 3.4f * r, kCyan);
    }
  }
  flush2d();
}

const Room* Scene::current() const {
  for (auto& r : world->rooms) if (r.id == here) return &r;
  return nullptr;
}
void Scene::drawBox(const Box& b, float w, const float c[4]) {
  for (int i = 0; i < 8; i++)
    for (int bit = 1; bit < 8; bit <<= 1)
      if (!(i & bit)) line3(b.corner(i), b.corner(i | bit), w, c);
}

float Scene::ceilingCut() const {
  // Looking down into the room: hide the ceiling so the inside is visible.
  const Room* r = current();
  float lo = r ? r->box.y0 : all.valid ? all.minY : -1.5f, hi = r ? r->box.y1 : all.valid ? all.maxY : 1.5f;
  return orbit && pitch_ > 0.35f && hi - lo > 1.5f && (r || all.valid) ? hi - 0.2f : 1e6f;
}

void Scene::drawSolid() {
  const auto& chunks = world->solid.chunks();
  for (auto it = pieces_.begin(); it != pieces_.end();) {  // left over from another map
    if (chunks.count(it->first)) { ++it; continue; }
    glDeleteVertexArrays(1, &it->second.vao);
    glDeleteBuffers(1, &it->second.vbo);
    glDeleteBuffers(1, &it->second.ibo);
    it = pieces_.erase(it);
  }
  for (auto& c : chunks) {
    Piece& p = pieces_[c.first];
    if (p.version == c.second.version) continue;
    p.version = c.second.version;
    p.count = GLsizei(c.second.i.size());
    if (!p.vao) {
      glGenVertexArrays(1, &p.vao);
      glGenBuffers(1, &p.vbo);
      glGenBuffers(1, &p.ibo);
    }
    glBindVertexArray(p.vao);
    glBindBuffer(GL_ARRAY_BUFFER, p.vbo);
    glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(c.second.v.size() * sizeof(MeshVertex)), c.second.v.data(), GL_DYNAMIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, p.ibo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, GLsizeiptr(c.second.i.size() * 2), c.second.i.data(), GL_DYNAMIC_DRAW);
    for (GLuint i = 0; i < 3; i++) glEnableVertexAttribArray(i);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(MeshVertex), nullptr);
    glVertexAttribPointer(1, 4, GL_BYTE, GL_TRUE, sizeof(MeshVertex), (void*)offsetof(MeshVertex, n));
    glVertexAttribPointer(2, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(MeshVertex), (void*)offsetof(MeshVertex, c));
  }
  glUseProgram(progSolid_);
  glUniformMatrix4fv(glGetUniformLocation(progSolid_, "uViewProj"), 1, GL_FALSE, viewProj_.m);
  glUniform3f(glGetUniformLocation(progSolid_, "uEye"), eye_.x, eye_.y, eye_.z);
  glUniform1f(glGetUniformLocation(progSolid_, "uCut"), ceilingCut());
  // Over the camera picture the surface is a light blue film: painted means scanned.
  const bool film = !orbit && showCamera;
  glUniform4f(glGetUniformLocation(progSolid_, "uTint"), 0.35f, 0.8f, 1, film ? 0.85f : 0);
  glUniform1f(glGetUniformLocation(progSolid_, "uAlpha"), film ? 0.35f : 1);
  glEnable(GL_DEPTH_TEST);
  glDepthFunc(GL_LEQUAL);
  // Only the side facing the room exists, so walls between us and the room are see-through.
  glEnable(GL_CULL_FACE);
  auto all_ = [&] {
    for (auto& p : pieces_) {
      if (!p.second.count) continue;
      glBindVertexArray(p.second.vao);
      glDrawElements(GL_TRIANGLES, p.second.count, GL_UNSIGNED_SHORT, nullptr);
    }
  };
  glDisable(GL_BLEND);
  if (film) {  // nearest surface first, so the film is equally thin everywhere
    glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
    all_();
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
  }
  all_();
  glDisable(GL_CULL_FACE);
  glDisable(GL_BLEND);
  glDepthFunc(GL_LESS);
  glBindVertexArray(0);
}

void Scene::drawPoints() {
  const ReconMap& map = world->map;
  const auto& pts = map.points();
  glBindVertexArray(ptsVao_);
  glBindBuffer(GL_ARRAY_BUFFER, ptsVbo_);
  auto& dirty = world->map.dirtyBlocks();
  for (size_t b = 0; b < dirty.size(); b++) {  // upload only blocks that changed
    if (!dirty[b]) continue;
    dirty[b] = 0;
    size_t first = b * ReconMap::kBlock;
    if (first >= pts.size()) continue;
    size_t n = std::min(ReconMap::kBlock, pts.size() - first);
    glBufferSubData(GL_ARRAY_BUFFER, GLintptr(first * sizeof(MapPoint)),
                    GLsizeiptr(n * sizeof(MapPoint)), &pts[first]);
  }
  if (pts.empty()) return;
  glEnable(GL_DEPTH_TEST);
  glDisable(GL_BLEND);
  glUseProgram(progPts_);
  glUniformMatrix4fv(glGetUniformLocation(progPts_, "uViewProj"), 1, GL_FALSE, viewProj_.m);
  glUniform3f(glGetUniformLocation(progPts_, "uEye"), eye_.x, eye_.y, eye_.z);
  const Room* r = current();
  float lo = r ? r->box.y0 : all.valid ? all.minY : -1.5f, hi = r ? r->box.y1 : all.valid ? all.maxY : 1.5f;
  glUniform4f(glGetUniformLocation(progPts_, "uRange"), lo, hi, ceilingCut(), look == kHeightDots ? 1.f : 0.f);
  glUniform2f(glGetUniformLocation(progPts_, "uSize"),
              ReconMap::kVoxel * 1.3f * proj_.m[5] * h_ * 0.5f, ReconMap::kMinHits);
  glUniform2f(glGetUniformLocation(progPts_, "uDist"), start_, reach_);
  glUniform4f(glGetUniformLocation(progPts_, "uPlain"), 0, 0, 0, 0);
  // Places from older versions and phones without depth only have dots.
  if (look != kSolidLook || world->solid.empty()) glDrawArrays(GL_POINTS, 0, GLsizei(pts.size()));

  // Filled-in surfaces are grey-violet, so they are never mistaken for measured points.
  if (estimated && estShown_ != estimatedVersion) {
    std::vector<MapPoint> e;
    for (V3 p : *estimated) e.push_back({p.x, p.y, p.z, 99});
    glBindBuffer(GL_ARRAY_BUFFER, estVbo_);
    glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(e.size() * sizeof(MapPoint)), e.data(), GL_DYNAMIC_DRAW);
    estCount_ = e.size();
    estShown_ = estimatedVersion;
  }
  if (estCount_) {
    glBindVertexArray(estVao_);
    glUniform4f(glGetUniformLocation(progPts_, "uPlain"), 0.55f, 0.5f, 0.75f, 1);
    glDrawArrays(GL_POINTS, 0, GLsizei(estCount_));
  }
}

bool Scene::project(V3 p, float* x, float* y) const {
  float c[4];
  mulPoint(viewProj_, p, c);
  if (c[3] < 0.05f) return false;
  *x = (c[0] / c[3] + 1) * 0.5f * w_;
  *y = (1 - c[1] / c[3]) * 0.5f * h_;
  return true;
}

void Scene::quad(const float p[8], const float c[4]) {
  static const int order[6] = {0, 1, 2, 2, 1, 3};
  for (int i : order) tri_.push_back({p[i * 2], p[i * 2 + 1], c[0], c[1], c[2], c[3]});
}
void Scene::line2(float x0, float y0, float x1, float y1, float w, const float c[4]) {
  float dx = x1 - x0, dy = y1 - y0, l = std::sqrt(dx * dx + dy * dy);
  if (l < 1e-3f) return;
  dx *= w / 2 / l;
  dy *= w / 2 / l;
  float p[8] = {x0 - dx - dy, y0 - dy + dx, x0 - dx + dy, y0 - dy - dx,
                x1 + dx - dy, y1 + dy + dx, x1 + dx + dy, y1 + dy - dx};
  quad(p, c);
}
void Scene::line3(V3 a, V3 b, float w, const float c[4]) {
  float ca[4], cb[4];
  mulPoint(viewProj_, a, ca);
  mulPoint(viewProj_, b, cb);
  const float n = 0.051f;  // clip the part behind the viewer
  if (ca[3] < n && cb[3] < n) return;
  if (ca[3] < n) a = a + (b - a) * ((n - ca[3]) / (cb[3] - ca[3]));
  if (cb[3] < n) b = b + (a - b) * ((n - cb[3]) / (ca[3] - cb[3]));
  float x0, y0, x1, y1;
  if (project(a, &x0, &y0) && project(b, &x1, &y1)) line2(x0, y0, x1, y1, w, c);
}
void Scene::label3(V3 p, const char* t, const float c[4]) {
  float x, y;
  if (!project(p, &x, &y)) return;
  float h = std::max(18.f, std::min(w_, h_) * 0.03f), half = strlen(t) * h * 0.42f;
  // Shift a label that would cover another one; leave it out if there is no room.
  for (float dy : {0.f, -2.f, 2.f, -4.f, 4.f}) {
    Rect q{x - half, y + dy * h - h * 0.9f, x + half, y + dy * h + h * 0.9f};
    bool free = true;
    for (auto& o : taken_) free &= q.x1 < o.x0 || q.x0 > o.x1 || q.y1 < o.y0 || q.y0 > o.y1;
    if (!free) continue;
    taken_.push_back(q);
    label(x, y + dy * h, t, h, c);
    return;
  }
}
void Scene::label(float cx, float cy, const char* t, float h, const float c[4]) {
  float w = h * 0.5f, gap = h * 0.28f, total = -gap;
  for (const char* s = t; *s; s++) total += (*s == '.' ? 0 : *s == ' ' ? w * 0.6f : *s == 'm' ? w * 1.3f : w) + gap;
  float x = cx - total / 2, y = cy - h / 2, pad = h * 0.35f, lw = std::max(2.f, h * 0.12f);
  float bg[8] = {x - pad, y - pad, x - pad, y + h + pad,
                 x + total + pad, y - pad, x + total + pad, y + h + pad};
  quad(bg, kDark);
  for (; *t; t++) {
    if (*t >= '0' && *t <= '9') {
      for (int s = 0; s < 7; s++)
        if (kDigit[*t - '0'] >> s & 1)
          line2(x + kSeg[s][0] * w, y + kSeg[s][1] * h, x + kSeg[s][2] * w, y + kSeg[s][3] * h, lw, c);
      x += w + gap;
    } else if (*t == '.') {
      line2(x - lw * 0.1f, y + h, x + lw * 0.1f, y + h, lw * 1.3f, c);
      x += gap;
    } else if (*t == 'x') {
      float s = w * 0.8f, o = w * 0.1f;
      line2(x + o, y + h - s, x + o + s, y + h, lw, c);
      line2(x + o + s, y + h - s, x + o, y + h, lw, c);
      x += w + gap;
    } else if ((*t >= 'A' && *t <= 'Z') || *t == '?') {
      // Strokes on a 3 x 5 grid, as pairs of column and row; '|' lifts the pen.
      static const char* kLetter[27] = {
          "0401102124|0222", "040010211202|12231404", "201001031424", "04001021231404", "20000424|0212",
          "200004|0212", "2010010314242212", "0004|2024|0222", "1014", "20231403", "0004|200224", "000424",
          "0400122024", "04002420", "10010314232110", "040010211202", "10010314232110|1324",
          "040010211202|1224", "20100112231404", "0020|1014", "0003142320", "001420", "0004122420",
          "0024|2004", "001220|1214", "00200424", "01102112|1314"};
      const char* k = kLetter[*t == '?' ? 26 : *t - 'A'];
      float px = 0, py = 0;
      for (bool down = false; *k; k++) {
        if (*k == '|') { down = false; continue; }
        float nx = x + (*k - '0') * w / 2, ny = y + (k[1] - '0') * h / 4;
        if (down) line2(px, py, nx, ny, lw, c);
        px = nx; py = ny; down = true;
        k++;
      }
      x += w + gap;
    } else if (*t == ' ') {
      x += w * 0.6f + gap;
    } else if (*t == 'm') {
      float mw = w * 1.3f, top = y + h * 0.45f;
      line2(x, top, x + mw, top, lw, c);
      for (int i = 0; i < 3; i++) line2(x + mw * i / 2, top, x + mw * i / 2, y + h, lw, c);
      x += mw + gap;
    }
  }
}
void Scene::flush2d() {
  if (tri_.empty()) return;
  glDisable(GL_DEPTH_TEST);
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
  glUseProgram(prog2d_);
  glUniform2f(glGetUniformLocation(prog2d_, "uScreen"), float(w_), float(h_));
  glBindVertexArray(dynVao_);
  glBindBuffer(GL_ARRAY_BUFFER, dynVbo_);
  glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(tri_.size() * sizeof(Vertex2)), tri_.data(), GL_STREAM_DRAW);
  glEnableVertexAttribArray(0);
  glEnableVertexAttribArray(1);
  glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex2), nullptr);
  glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(Vertex2), (void*)offsetof(Vertex2, r));
  glDrawArrays(GL_TRIANGLES, 0, GLsizei(tri_.size()));
  tri_.clear();
}

bool Scene::ray(float px, float py, V3* origin, V3* dir) const {
  if (proj_.m[0] == 0) return false;  // nothing drawn yet
  // The m[8], m[9] terms handle an off-centre projection.
  float nx = px / w_ * 2 - 1, ny = 1 - py / h_ * 2;
  V3 c{(nx + proj_.m[8]) / proj_.m[0], (ny + proj_.m[9]) / proj_.m[5], -1};
  *origin = eye_;
  *dir = normalize(transform(rigidInverse(view_), c) - eye_);
  return true;
}
void Scene::tap(float px, float py) {
  V3 o, d, hit;
  if (ray(px, py, &o, &d) && (world->solid.pick(o, d, &hit) || world->map.pick(o, d, &hit))) measure_.push_back(hit);
}
void Scene::drag(float dx, float dy) {
  yaw_ -= dx * 0.006f;
  pitch_ = std::min(1.5f, std::max(-1.5f, pitch_ + dy * 0.006f));
}
void Scene::zoom(float f) {
  if (f > 0) zoom_ = std::min(4.f, std::max(0.1f, zoom_ / f));
}
void Scene::undoMeasure() {
  if (!measure_.empty()) measure_.pop_back();
  if (measure_.size() & 1) measure_.pop_back();
}
void Scene::move(const M4& t) {
  for (auto& p : measure_) p = transform(t, p);
}
std::string Scene::lastMeasure() const {
  if (measure_.size() & 1) return "Tap the second point";
  if (measure_.empty()) return "";
  char t[48];
  snprintf(t, sizeof t, "Last measurement: %.2f m", length(measure_.back() - measure_[measure_.size() - 2]) * world->scale);
  return t;
}
