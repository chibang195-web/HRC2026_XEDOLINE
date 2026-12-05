#include "sensors.h"
#include <math.h>

namespace sensors {

int popcount8(uint8_t x) {
  int c = 0;
  while (x) { x &= (uint8_t)(x - 1); c++; }
  return c;
}

bool contiguous(uint8_t x) {
  if (!x) return false;
  while (!(x & 1)) x >>= 1;
  return (x & (uint8_t)(x + 1)) == 0;
}

float centroid(uint8_t m) {
  int c = 0;
  float s = 0;
  for (int i = 0; i < N; i++)
    if (m & (1 << i)) { s += (float)i - HALF; c++; }
  return c ? s / (float)c : 0.0f;
}

uint8_t maskFromIr(const float ir[NUM_SENSORS], float thr) {
  uint8_t m = 0;
  for (int i = 0; i < N; i++)
    if (ir[i] >= thr) m |= (uint8_t)(1 << i);
  return m;
}

int findClusters(uint8_t m, Cluster out[4]) {
  int n = 0;
  uint8_t cur = 0;
  for (int i = 0; i <= N; i++) {
    if (i < N && ((m >> i) & 1)) {
      cur |= (uint8_t)(1 << i);
    } else if (cur) {
      if (n < 4) {
        out[n].mask = cur;
        out[n].width = (uint8_t)popcount8(cur);
        out[n].centroid = centroid(cur);
        n++;
      }
      cur = 0;
    }
  }
  return n;
}

bool singleLine(uint8_t lineBits, float& c) {
  uint8_t w = lineBits & ALL;
  for (int i = 0; i < N && ((w >> i) & 1); i++)      w &= (uint8_t)~(1 << i);   // bo dai cham S1
  for (int i = N - 1; i >= 0 && ((w >> i) & 1); i--) w &= (uint8_t)~(1 << i);   // bo dai cham mat cuoi
  int n = popcount8(w);
  if (n < 1 || n > 3 || !contiguous(w)) return false;
  if (popcount8(invert(lineBits)) < N - 3) return false;
  c = centroid(w);
  return true;
}

LineFeatures extract(uint8_t m, float lastErr, float acuteMinSep) {
  LineFeatures f;
  m &= ALL;
  f.any = m != 0;
  f.leftWide  = (m & LEFT_WIDE) == LEFT_WIDE;
  f.rightWide = (m & RIGHT_WIDE) == RIGHT_WIDE;
  // vach ngang that la 1 dai lien; 2 dai cham 2 mep (vao vung dao mau) khong phai vach ngang
  f.fullBar   = popcount8(m) >= FULL_BAR && contiguous(m);
  f.count = (uint8_t)findClusters(m, f.clusters);
  if (f.count == 0) return f;
  if (f.count == 1) { f.mainErr = f.clusters[0].centroid; return f; }

  // 2 cum cham ca 2 mep: dang qua mep vung dao mau (nen den 2 ben) -> giu huong cu
  if ((f.clusters[0].mask & EDGE_L) && (f.clusters[f.count - 1].mask & EDGE_R)) {
    f.mainErr = lastErr;
    return f;
  }

  int best = 0;
  float bestD = 1e9f;
  for (int k = 0; k < f.count; k++) {
    float d = fabsf(f.clusters[k].centroid - lastErr);
    if (d < bestD) { bestD = d; best = k; }
  }
  f.mainErr = f.clusters[best].centroid;

  float far = 0;
  for (int k = 0; k < f.count; k++) {
    if (k == best) continue;
    float d = fabsf(f.clusters[k].centroid - f.mainErr);
    if (d > far) { far = d; f.splitSide = (f.clusters[k].centroid < f.mainErr) ? 'L' : 'R'; }
  }
  f.hasSplit = far >= acuteMinSep;
  if (!f.hasSplit) f.splitSide = 0;
  return f;
}

void toBits(uint8_t m, char* out) {
  for (int i = 0; i < N; i++) out[i] = ((m >> i) & 1) ? '1' : '0';
  out[N] = 0;
}

}  // namespace sensors
