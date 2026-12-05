#include "navigator.h"

uint8_t Navigator::optBit(char c) { return c == 'L' ? 1 : c == 'S' ? 2 : c == 'R' ? 4 : 0; }
char    Navigator::upper(char c)  { return (c >= 'a' && c <= 'z') ? (char)(c - 32) : c; }

static int routeLen(const char* r) { int n = 0; if (r) while (r[n]) n++; return n; }

bool Navigator::nextIsCrossing(const char* route) const {
  if (routeIdx >= routeLen(route)) return false;
  char c = route[routeIdx];
  return c >= 'a' && c <= 'z';
}

char Navigator::nextChoice(const char* route, char defChoice, char defT, bool L, bool S, bool R) {
  char c = (routeIdx < routeLen(route)) ? upper(route[routeIdx++]) : defChoice;
  if (c == 'S' && S) return 'S';
  if (c == 'L' && L) return 'L';
  if (c == 'R' && R) return 'R';
  if (c == 'B') return 'B';
  if (S) return 'S';
  if (L && R) return defT;
  return L ? 'L' : 'R';
}

// Quy uoc: vao nut theo huong BAC. L = tay, S = bac, R = dong, B = nam.
// Quay ve tu nhanh 'came' -> dang di nguoc huong nhanh do.
char Navigator::relFromReturn(char came, char target) {
  if (came == 'L') return target == 'S' ? 'L' : target == 'R' ? 'S' : 'R';   // dang di dong
  if (came == 'S') return target == 'R' ? 'L' : target == 'B' ? 'S' : 'R';   // dang di nam
  return target == 'B' ? 'L' : target == 'L' ? 'S' : 'R';                    // came R: dang di tay
}

bool Navigator::push(uint8_t opts, char chosen) {
  bool room = top < STACK_MAX;
  if (!room) {                     // backtrack chi can cac nut gan day nhat
    for (int i = 1; i < STACK_MAX; i++) stack[i - 1] = stack[i];
    top = STACK_MAX - 1;
  }
  JunctionNode& n = stack[top++];
  n.opts = opts;
  n.tried = optBit(chosen);
  n.chosen = chosen;
  return room;
}

char Navigator::backtrackStep(const char* pref, char& target) {
  JunctionNode& n = stack[top - 1];
  target = 'B';
  for (const char* p = pref; p && *p; p++)
    if ((n.opts & optBit(*p)) && !(n.tried & optBit(*p))) { target = *p; break; }
  char rel = relFromReturn(n.chosen, target);
  if (target != 'B') {
    n.tried |= optBit(target);
    n.chosen = target;
    backtracking = false;          // vao nhanh moi chua thu
  } else {
    top--;                         // ca cay con la ngo cut -> tiep tuc ve nut cha
    backtracking = top > 0;
  }
  cornersAfterJ = 0;
  return rel;
}
