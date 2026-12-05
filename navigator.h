// Lo trinh tai nut giao (ROUTE) + ngan xep DFS de thoat duong cut long nhau.
// Huong L/S/R tinh theo huong xe LUC DI VAO nut giao; 'B' = quay lai duong da den.
#pragma once
#include <stdint.h>

struct JunctionNode {
  uint8_t opts = 0;    // bit 1=L 2=S 4=R: nhanh co o nut
  uint8_t tried = 0;   // nhanh da thu
  char    chosen = 'S';  // nhanh dang di (de biet huong khi quay ve)
};

struct Navigator {
  static const int STACK_MAX = 32;   // 3 byte/nut. Day -> bo nut cu nhat (xem push)
  JunctionNode stack[STACK_MAX];
  int  top = 0;              // so nut trong stack
  int  routeIdx = 0;
  int  junctionCount = 0;
  int  cornersAfterJ = 0;
  bool backtracking = false;

  static uint8_t optBit(char c);
  static char upper(char c);
  bool nextIsCrossing(const char* route) const;
  // Chon nhanh theo ROUTE (tieu thu 1 ky tu). Lenh khong hop le -> uu tien thang.
  char nextChoice(const char* route, char defChoice, char defT, bool L, bool S, bool R);
  // Dang quay ve nut tu nhanh 'came', muon vao nhanh 'target' (L/S/R/B) -> lenh re tuong doi
  static char relFromReturn(char came, char target);

  // Nut giao moi: day vao stack. Stack day -> bo nut CU nhat, van nhan nut moi, tra ve false.
  // (Truoc day: day thi KHONG nhan nut moi -> backtrack sau do dung nham nut cu o xa.)
  bool push(uint8_t opts, char chosen);

  // Ve toi nut tren dinh khi dang backtrack. Tra ve lenh re tuong doi ('L','S','R').
  // target = nhanh se thu ('B' = ca nut da het nhanh -> pop, tiep tuc backtrack ve nut cha).
  char backtrackStep(const char* pref, char& target);
};
