// SPDX-License-Identifier: Apache-2.0
// Tiny maths helpers. Matrices are column-major float[16], as OpenGL and ARCore use.
#pragma once
#include <cmath>
#include <cstring>

struct V3 { float x, y, z; };
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(V3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(V3 a, V3 b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float length(V3 a) { return std::sqrt(dot(a, a)); }
inline V3 normalize(V3 a) { float l = length(a); return l > 0 ? a * (1 / l) : a; }

struct M4 { float m[16]; };

inline M4 mul(const M4& a, const M4& b) {
  M4 r;
  for (int c = 0; c < 4; c++)
    for (int i = 0; i < 4; i++) {
      float s = 0;
      for (int k = 0; k < 4; k++) s += a.m[k * 4 + i] * b.m[c * 4 + k];
      r.m[c * 4 + i] = s;
    }
  return r;
}
inline void mulPoint(const M4& a, V3 p, float out[4]) {
  for (int i = 0; i < 4; i++)
    out[i] = a.m[i] * p.x + a.m[4 + i] * p.y + a.m[8 + i] * p.z + a.m[12 + i];
}
inline M4 perspective(float fovy, float aspect, float n, float f) {
  float t = 1 / std::tan(fovy / 2);
  M4 r{};
  r.m[0] = t / aspect; r.m[5] = t; r.m[10] = (f + n) / (n - f);
  r.m[11] = -1; r.m[14] = 2 * f * n / (n - f);
  return r;
}
// Camera-to-world pose looking from eye to target.
inline M4 cameraPose(V3 eye, V3 target, V3 up) {
  V3 z = normalize(eye - target), x = normalize(cross(up, z)), y = cross(z, x);
  return {{x.x, x.y, x.z, 0, y.x, y.y, y.z, 0, z.x, z.y, z.z, 0, eye.x, eye.y, eye.z, 1}};
}
// Inverse of a rotation + translation matrix (pose <-> view).
inline M4 rigidInverse(const M4& a) {
  M4 r{};
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) r.m[j * 4 + i] = a.m[i * 4 + j];
  for (int i = 0; i < 3; i++)
    r.m[12 + i] = -(a.m[i * 4] * a.m[12] + a.m[i * 4 + 1] * a.m[13] + a.m[i * 4 + 2] * a.m[14]);
  r.m[15] = 1;
  return r;
}
