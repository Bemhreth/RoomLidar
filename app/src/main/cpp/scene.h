// SPDX-License-Identifier: Apache-2.0
// Draws the scan with raw OpenGL ES 3 and owns the measurements and 3D viewer state.
#pragma once
#include <GLES3/gl3.h>
#include <string>
#include <vector>
#include "mapper.h"

class Scene {
 public:
  World* world = nullptr;     // the map being shown
  int here = 0;               // current room id
  const std::vector<V3>* estimated = nullptr;  // filled-in plain surfaces
  int estimatedVersion = 0;
  const std::vector<V3>* marks = nullptr;      // corners being marked
  struct Pin { V3 a, b; bool line; std::string text; int tint; };  // tint: 0 orange, 1 green, 2 cyan
  const std::vector<Pin>* pins = nullptr;
  RoomBox all;                // box around the whole map
  bool orbit = false;         // false: through the camera, true: free 3D viewer
  bool showCamera = true;     // camera picture behind the points
  enum Look { kSolidLook, kDistanceDots, kHeightDots } look = kSolidLook;
  float centre = 0;           // live distance at the crosshair, metres


  bool initGl();              // call whenever a new GL context appears
  GLuint cameraTexture() const { return camTex_; }
  void resize(int w, int h) { w_ = w; h_ = h; glViewport(0, 0, w, h); }

  // cameraUv: 4 texture coordinates for the screen corners, or null for no picture.
  void draw(const M4& view, const M4& proj, const float* cameraUv);

  void tap(float px, float py);               // place a measuring point
  bool ray(float px, float py, V3* origin, V3* dir) const;  // screen pixel -> map ray
  void drag(float dx, float dy);              // rotate the 3D viewer
  void zoom(float factor);
  void undoMeasure();
  void clearMeasure() { measure_.clear(); }
  void move(const M4& t);     // the map was moved: move the measurements along
  std::string lastMeasure() const;

 private:
  struct Vertex2 { float x, y, r, g, b, a; };
  void orbitCamera(M4* view, M4* proj);
  struct Rect { float x0, y0, x1, y1; };
  std::vector<Rect> taken_;    // labels already drawn in this picture
  float reach_ = 5, start_ = 0;  // distances covered by the colour scale
  void drawPoints();
  void drawSolid();
  float ceilingCut() const;   // height above which the 3D view hides things
  void drawBox(const Box& b, float w, const float c[4]);
  const Room* current() const;
  void quad(const float p[8], const float c[4]);
  void line2(float x0, float y0, float x1, float y1, float w, const float c[4]);
  void line3(V3 a, V3 b, float w, const float c[4]);
  void label(float cx, float cy, const char* text, float h, const float c[4]);
  void label3(V3 p, const char* text, const float c[4]);
  bool project(V3 p, float* x, float* y) const;
  void flush2d();

  int w_ = 1, h_ = 1;
  M4 view_{}, proj_{}, viewProj_{};
  V3 eye_{};
  float yaw_ = 0.7f, pitch_ = 0.9f, zoom_ = 1;
  std::vector<V3> measure_;   // consecutive pairs
  std::vector<Vertex2> tri_;
  GLuint camTex_ = 0, progCam_ = 0, progPts_ = 0, prog2d_ = 0;
  struct Piece { GLuint vao = 0, vbo = 0, ibo = 0; GLsizei count = 0; int version = 0; };
  std::unordered_map<uint64_t, Piece> pieces_;  // the surface on the graphics chip
  GLuint progSolid_ = 0;
  GLuint estVao_ = 0, estVbo_ = 0;
  int estShown_ = -1;
  size_t estCount_ = 0;
  GLuint ptsVao_ = 0, ptsVbo_ = 0, dynVao_ = 0, dynVbo_ = 0;
};
