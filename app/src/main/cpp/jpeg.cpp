// SPDX-License-Identifier: Apache-2.0
#include "jpeg.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <ctime>

namespace {
const uint8_t kZig[64] = {0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48,
                          41, 34, 27, 20, 13, 6, 7, 14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23,
                          30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63};
const uint8_t kQY[64] = {16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55, 14, 13, 16, 24, 40, 57,
                         69, 56, 14, 17, 22, 29, 51, 87, 80, 62, 18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64,
                         81, 104, 113, 92, 49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99};
const uint8_t kQC[64] = {17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99, 24, 26, 56, 99, 99, 99,
                         99, 99, 47, 66, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
                         99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99};
// Standard Huffman tables: how many codes of each length, then the symbols.
const uint8_t kDcYn[16] = {0, 1, 5, 1, 1, 1, 1, 1, 1}, kDcCn[16] = {0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1};
const uint8_t kDc[12] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};
const uint8_t kAcYn[16] = {0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d};
const uint8_t kAcCn[16] = {0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77};
const char* kAcYs =
    "01020300041105122131410613516107227114328191a1082342b1c11552d1f02433627282090a161718191a25262728292a3435363738"
    "393a434445464748494a535455565758595a636465666768696a737475767778797a838485868788898a92939495969798999aa2a3a4a5"
    "a6a7a8a9aab2b3b4b5b6b7b8b9bac2c3c4c5c6c7c8c9cad2d3d4d5d6d7d8d9dae1e2e3e4e5e6e7e8e9eaf1f2f3f4f5f6f7f8f9fa";
const char* kAcCs =
    "0001020311040521310612415107617113223281081442 91a1b1c109233352f0156272d10a162434e125f11718191a262728292a353637"
    "38393a434445464748494a535455565758595a636465666768696a737475767778797a82838485868788898a92939495969798999aa2a3"
    "a4a5a6a7a8a9aab2b3b4b5b6b7b8b9bac2c3c4c5c6c7c8c9cad2d3d4d5d6d7d8d9dae2e3e4e5e6e7e8e9eaf2f3f4f5f6f7f8f9fa";
std::vector<uint8_t> hex(const char* s) {
  std::vector<uint8_t> v;
  int n = 0, x = 0;
  for (; *s; s++) {
    if (*s == ' ') continue;
    x = x * 16 + (*s <= '9' ? *s - '0' : *s - 'a' + 10);
    if (++n % 2 == 0) { v.push_back(uint8_t(x)); x = 0; }
  }
  return v;
}
struct Huff {
  uint16_t code[256] = {};
  uint8_t len[256] = {};
  Huff(const uint8_t n[16], const uint8_t* sym) {
    int c = 0, k = 0;
    for (int l = 1; l <= 16; l++, c <<= 1)
      for (int i = 0; i < n[l - 1]; i++, k++) { code[sym[k]] = uint16_t(c++); len[sym[k]] = uint8_t(l); }
  }
};
struct Bits {
  std::vector<uint8_t>& out;
  uint32_t acc = 0;
  int n = 0;
  void put(uint32_t v, int bits) {
    acc = acc << bits | (v & ((1u << bits) - 1));
    n += bits;
    while (n >= 8) {
      uint8_t b = uint8_t(acc >> (n - 8));
      out.push_back(b);
      if (b == 255) out.push_back(0);
      n -= 8;
    }
  }
};
void block(Bits& b, const uint8_t* p, int stride, const float q[64], int* dc, const Huff& hd, const Huff& ha) {
  static float c[8][8];
  static bool ready = false;
  if (!ready) {
    for (int u = 0; u < 8; u++)
      for (int x = 0; x < 8; x++) c[u][x] = float((u ? 0.5 : 0.353553390593) * std::cos((2 * x + 1) * u * M_PI / 16));
    ready = true;
  }
  float t[8][8], f[64];
  for (int y = 0; y < 8; y++)
    for (int u = 0; u < 8; u++) {
      float s = 0;
      for (int x = 0; x < 8; x++) s += (p[y * stride + x] - 128.f) * c[u][x];
      t[y][u] = s;
    }
  for (int v = 0; v < 8; v++)
    for (int u = 0; u < 8; u++) {
      float s = 0;
      for (int y = 0; y < 8; y++) s += t[y][u] * c[v][y];
      f[v * 8 + u] = s;
    }
  auto size = [](int v) { v = std::abs(v); int n = 0; while (v) { n++; v >>= 1; } return n; };
  int d = int(std::lround(f[0] * q[0])), diff = d - *dc, n = size(diff);
  *dc = d;
  b.put(hd.code[n], hd.len[n]);
  if (n) b.put(uint32_t(diff > 0 ? diff : diff + (1 << n) - 1), n);
  int run = 0;
  for (int i = 1; i < 64; i++) {
    int v = int(std::lround(f[kZig[i]] * q[i]));
    v = std::min(1023, std::max(-1023, v));
    if (!v) { run++; continue; }
    for (; run > 15; run -= 16) b.put(ha.code[0xF0], ha.len[0xF0]);
    n = size(v);
    b.put(ha.code[run << 4 | n], ha.len[run << 4 | n]);
    b.put(uint32_t(v > 0 ? v : v + (1 << n) - 1), n);
    run = 0;
  }
  if (run) b.put(ha.code[0], ha.len[0]);
}

}  // namespace

// EXIF: a tiny TIFF file with the picture's orientation, time, position and direction.
std::vector<uint8_t> exifBlock(const PhotoInfo& o) {
  std::vector<uint8_t> d, extra;
  auto b16 = [](std::vector<uint8_t>& v, uint32_t x) { v.push_back(uint8_t(x >> 8)); v.push_back(uint8_t(x)); };
  auto b32 = [&](std::vector<uint8_t>& v, uint32_t x) { b16(v, x >> 16); b16(v, x & 0xFFFF); };
  struct Entry { uint16_t tag, type; uint32_t count; std::vector<uint8_t> data; };
  auto rat = [&](std::vector<uint8_t>& v, double x, uint32_t den) { b32(v, uint32_t(std::llround(x * den))); b32(v, den); };
  auto ascii = [](uint16_t tag, const std::string& s) {
    Entry e{tag, 2, uint32_t(s.size() + 1), std::vector<uint8_t>(s.begin(), s.end())};
    e.data.push_back(0);
    return e;
  };
  time_t sec = time_t(o.unixTime);
  tm g{};
  gmtime_r(&sec, &g);
  char t[32], day[16];
  strftime(t, sizeof t, "%Y:%m:%d %H:%M:%S", &g);
  strftime(day, sizeof day, "%Y:%m:%d", &g);

  std::vector<Entry> main, gps;
  Entry orient{0x0112, 3, 1, {}};
  b16(orient.data, uint32_t(o.orientation));
  main.push_back(orient);
  main.push_back(ascii(0x0131, "Room Lidar"));
  main.push_back(ascii(0x0132, t));
  if (o.located) {
    Entry version{0, 1, 4, {2, 3, 0, 0}};
    gps.push_back(version);
    auto angle = [&](uint16_t tag, double v) {
      Entry e{tag, 5, 3, {}};
      v = std::fabs(v);
      double deg = std::floor(v), min = std::floor((v - deg) * 60);
      rat(e.data, deg, 1); rat(e.data, min, 1); rat(e.data, ((v - deg) * 60 - min) * 60, 100000);
      return e;
    };
    gps.push_back(ascii(1, o.at.lat < 0 ? "S" : "N"));
    gps.push_back(angle(2, o.at.lat));
    gps.push_back(ascii(3, o.at.lon < 0 ? "W" : "E"));
    gps.push_back(angle(4, o.at.lon));
    gps.push_back({5, 1, 1, {uint8_t(o.at.alt < 0)}});
    Entry alt{6, 5, 1, {}};
    rat(alt.data, std::fabs(o.at.alt), 1000);
    gps.push_back(alt);
    Entry clock{7, 5, 3, {}};
    rat(clock.data, g.tm_hour, 1); rat(clock.data, g.tm_min, 1); rat(clock.data, g.tm_sec, 1);
    gps.push_back(clock);
    if (o.heading >= 0) {
      gps.push_back(ascii(16, "T"));
      Entry dir{17, 5, 1, {}};
      rat(dir.data, std::fmod(o.heading, 360), 100);
      gps.push_back(dir);
    }
    gps.push_back(ascii(29, day));
    Entry err{31, 5, 1, {}};
    rat(err.data, o.error, 1000);
    gps.push_back(err);
    Entry link{0x8825, 4, 1, {}};
    b32(link.data, 0);  // filled in below
    main.push_back(link);
  }
  auto write = [&](std::vector<Entry>& list, uint32_t at) {
    std::vector<uint8_t> dir, tail;
    uint32_t after = at + 2 + uint32_t(list.size()) * 12 + 4;
    b16(dir, uint32_t(list.size()));
    for (auto& e : list) {
      b16(dir, e.tag); b16(dir, e.type); b32(dir, e.count);
      if (e.data.size() <= 4) { e.data.resize(4); dir.insert(dir.end(), e.data.begin(), e.data.end()); }
      else { b32(dir, after + uint32_t(tail.size())); tail.insert(tail.end(), e.data.begin(), e.data.end()); if (tail.size() & 1) tail.push_back(0); }
    }
    b32(dir, 0);
    dir.insert(dir.end(), tail.begin(), tail.end());
    return dir;
  };
  std::vector<uint8_t> first = write(main, 8);
  if (o.located) {
    main.back().data.clear();
    b32(main.back().data, 8 + uint32_t(first.size()));
    first = write(main, 8);
  }
  const uint8_t head[14] = {'E', 'x', 'i', 'f', 0, 0, 'M', 'M', 0, 42, 0, 0, 0, 8};
  d.assign(head, head + 14);
  d.insert(d.end(), first.begin(), first.end());
  if (o.located) {
    auto second = write(gps, 8 + uint32_t(first.size()));
    d.insert(d.end(), second.begin(), second.end());
  }
  return d;
}

std::vector<uint8_t> encodeJpeg(const Yuv& p, const PhotoInfo& info, int quality) {
  static const std::vector<uint8_t> acY = hex(kAcYs), acC = hex(kAcCs);
  static const Huff dy(kDcYn, kDc), dc(kDcCn, kDc), ay(kAcYn, acY.data()), ac(kAcCn, acC.data());
  std::vector<uint8_t> o;
  o.reserve(size_t(p.width) * p.height / 4);
  auto b16 = [&](int v) { o.push_back(uint8_t(v >> 8)); o.push_back(uint8_t(v)); };
  auto marker = [&](int m, size_t len) { o.push_back(255); o.push_back(uint8_t(m)); b16(int(len) + 2); };
  o.push_back(255); o.push_back(0xD8);
  auto e = exifBlock(info);
  marker(0xE1, e.size());
  o.insert(o.end(), e.begin(), e.end());
  float q[2][64];
  int scale = quality < 50 ? 5000 / quality : 200 - 2 * quality;
  marker(0xDB, 130);
  for (int t = 0; t < 2; t++) {
    o.push_back(uint8_t(t));
    for (int i = 0; i < 64; i++) {
      int v = std::min(255, std::max(1, ((t ? kQC : kQY)[kZig[i]] * scale + 50) / 100));
      o.push_back(uint8_t(v));
      q[t][i] = 1.f / v;
    }
  }
  marker(0xC0, 15);
  o.push_back(8); b16(p.height); b16(p.width); o.push_back(3);
  const uint8_t comp[9] = {1, 0x22, 0, 2, 0x11, 1, 3, 0x11, 1};
  o.insert(o.end(), comp, comp + 9);
  auto table = [&](int id, const uint8_t n[16], const uint8_t* s, size_t count) {
    marker(0xC4, 17 + count);
    o.push_back(uint8_t(id));
    o.insert(o.end(), n, n + 16);
    o.insert(o.end(), s, s + count);
  };
  table(0x00, kDcYn, kDc, 12); table(0x10, kAcYn, acY.data(), acY.size());
  table(0x01, kDcCn, kDc, 12); table(0x11, kAcCn, acC.data(), acC.size());
  marker(0xDA, 10);
  const uint8_t scan[10] = {3, 1, 0, 2, 0x11, 3, 0x11, 0, 63, 0};
  o.insert(o.end(), scan, scan + 10);

  Bits b{o};
  int last[3] = {};
  const int cw = p.width / 2, ch = p.height / 2;
  uint8_t tmp[64];
  auto piece = [&](const std::vector<uint8_t>& pl, int w, int h, int x, int y, int k, int t) {
    if (x + 8 <= w && y + 8 <= h) { block(b, &pl[size_t(y) * w + x], w, q[t], &last[k], t ? dc : dy, t ? ac : ay); return; }
    for (int j = 0; j < 8; j++)
      for (int i = 0; i < 8; i++) tmp[j * 8 + i] = pl[size_t(std::min(h - 1, y + j)) * w + std::min(w - 1, x + i)];
    block(b, tmp, 8, q[t], &last[k], t ? dc : dy, t ? ac : ay);
  };
  for (int y = 0; y < p.height; y += 16)
    for (int x = 0; x < p.width; x += 16) {
      for (int k = 0; k < 4; k++) piece(p.y, p.width, p.height, x + (k & 1) * 8, y + (k >> 1) * 8, 0, 0);
      piece(p.u, cw, ch, x / 2, y / 2, 1, 1);
      piece(p.v, cw, ch, x / 2, y / 2, 2, 1);
    }
  b.put(127, 7);
  o.push_back(255); o.push_back(0xD9);
  return o;
}

void pixelate(Yuv* p, int x0, int y0, int x1, int y1) {
  auto plane = [](std::vector<uint8_t>& d, int w, int h, int ax, int ay, int bx, int by, int step) {
    ax = std::max(0, ax); ay = std::max(0, ay); bx = std::min(w, bx); by = std::min(h, by);
    for (int y = ay; y < by; y += step)
      for (int x = ax; x < bx; x += step) {
        int ex = std::min(bx, x + step), ey = std::min(by, y + step), s = 0;
        for (int j = y; j < ey; j++) for (int i = x; i < ex; i++) s += d[size_t(j) * w + i];
        uint8_t m = uint8_t(s / ((ex - x) * (ey - y)));
        for (int j = y; j < ey; j++) for (int i = x; i < ex; i++) d[size_t(j) * w + i] = m;
      }
  };
  int step = std::max(16, std::max(x1 - x0, y1 - y0) / 5) / 2 * 2;
  plane(p->y, p->width, p->height, x0, y0, x1, y1, step);
  plane(p->u, p->width / 2, p->height / 2, x0 / 2, y0 / 2, (x1 + 1) / 2, (y1 + 1) / 2, step / 2);
  plane(p->v, p->width / 2, p->height / 2, x0 / 2, y0 / 2, (x1 + 1) / 2, (y1 + 1) / 2, step / 2);
}
