// Xu ly mang cam bien: mat na bit, cum line, nhan dang vung dao mau.
// Bit i = cam bien S(i+1), bit 0 = S1 (ngoai cung ben TRAI). So mat = NUM_SENSORS (hal_types.h).
// Moi mat na duoi day tu tinh theo NUM_SENSORS. Voi 7 mat (S4 o giua):
//   ALL 0x7F | LEFT_WIDE S1..S4 0x0F | RIGHT_WIDE S4..S7 0x78 | AHEAD S3..S5 0x1C | CENTER S4 0x08
#pragma once
#include <stdint.h>
#include "hal_types.h"

namespace sensors {

constexpr int     N    = NUM_SENSORS;
constexpr uint8_t ALL  = (uint8_t)((1u << N) - 1);
constexpr float   HALF = (N - 1) * 0.5f;          // vi tri mat ngoai cung (7 mat: 3.0)

constexpr uint8_t bitRange(int lo, int hi) {      // bit lo..hi (gom ca 2 dau)
  return (uint8_t)(((1u << (hi + 1)) - 1) & ~((1u << lo) - 1));
}
constexpr int     WIDE_BITS   = (N + 1) / 2;                       // nua trai/phai (gom mat giua neu le)
constexpr uint8_t LEFT_WIDE   = bitRange(0, WIDE_BITS - 1);
constexpr uint8_t RIGHT_WIDE  = bitRange(N - WIDE_BITS, N - 1);
constexpr uint8_t AHEAD_MASK  = bitRange((N - 1) / 2 - 1, N / 2 + 1);  // giua +-1 mat
constexpr uint8_t MID_MASK    = AHEAD_MASK;
constexpr uint8_t CENTER_MASK = bitRange((N - 1) / 2, N / 2);      // le: 1 mat giua; chan: 2 mat giua
constexpr int     FULL_BAR    = N - 1;                             // >= N-1 mat LIEN NHAU = vach ngang du
constexpr uint8_t OUTER_L     = bitRange(0, (N - 1) / 2 - 1);       // 7 mat: S1..S3 (0x07)
constexpr uint8_t OUTER_R     = bitRange(N / 2 + 1, N - 1);         // 7 mat: S5..S7 (0x70)
constexpr uint8_t EDGE_L = 0x01;
constexpr uint8_t EDGE_R = (uint8_t)(1u << (N - 1));

inline uint8_t invert(uint8_t m) { return (uint8_t)(~m & ALL); }    // doi mau (chi trong N bit)

struct Cluster {
  uint8_t mask = 0;
  uint8_t width = 0;
  float   centroid = 0;   // -HALF .. +HALF (am = ben trai)
};

struct LineFeatures {
  Cluster clusters[4];
  uint8_t count = 0;        // so cum
  bool    any = false;      // co it nhat 1 bit line
  float   mainErr = 0;      // cum gan lastErr nhat
  bool    hasSplit = false; // co cum phu cach xa >= acuteMinSep (dau hieu goc nhon)
  char    splitSide = 0;    // 'L' / 'R': phia cum phu
  bool    leftWide = false, rightWide = false, fullBar = false;
  bool    wide() const { return leftWide || rightWide || fullBar; }
};

int     popcount8(uint8_t x);
bool    contiguous(uint8_t x);
float   centroid(uint8_t m);                       // trung binh trong so; m != 0
uint8_t maskFromIr(const float ir[NUM_SENSORS], float thr = 0.5f);
int     findClusters(uint8_t m, Cluster out[4]);

// true neu, sau khi bo cac dai cung mau line CHAM MEP (S1 hoac mat cuoi), con dung 1 dai rong
// 1..3 mat va nen chiem >= N-3 mat. Dung cho ca line den (bits = raw) va line trang (invert(raw)).
bool singleLine(uint8_t lineBits, float& c);

LineFeatures extract(uint8_t lineMask, float lastErr, float acuteMinSep);

// "0001000": ky tu thu i = mat S(i+1). out phai co >= N+1 phan tu.
void toBits(uint8_t m, char* out);

}  // namespace sensors
