// Diem vao duy nhat cua thuat toan: MotorCommand robotStep(ctx, in).
// TOAN BO trang thai nam trong RobotContext -> chay giong het tren ESP32 va tren PC.
#pragma once
#include "config.h"
#include "hal_types.h"
#include "sensors.h"
#include "odometry.h"
#include "controller.h"
#include "navigator.h"

// Ring buffer su kien (loi ghi, main.cpp doc va in)
struct EventRing {
  static const int N = 32;
  RobotEvent buf[N];
  uint8_t head = 0, tail = 0;
  uint16_t dropped = 0;
  void push(const RobotEvent& e);
  bool pop(RobotEvent& e);
};

// Trang thai cua 1 luot chay. Luot moi = RunState{} (khong sot bien cu).
struct RunState {
  uint32_t runStartMs = 0;

  // nhan dang
  bool     inverted = false;
  uint8_t  invTicks = 0;
  uint32_t probeLockUntilMs = 0;
  uint8_t  lineMask = 0;
  uint8_t  lastSeen = 0;
  bool     lineEverSeen = false;
  uint8_t  lostTicks = 0;
  uint8_t  wideTicks = 0;
  uint8_t  splitTicks = 0;
  bool     allBlack = false;
  uint32_t allBlackSinceMs = 0;
  uint8_t  obsHits = 0;

  LineController ctl;
  MotorCommand   holdCmd;          // lenh giu nguyen trong luc chop mat line

  // goc nhon
  char  acuteSide = 0;
  float acuteStartMm = 0;
  float acuteLastSplitMm = 0;

  // PROBE
  bool  seenL = false, seenR = false, seenFull = false, probeBrake = false;
  bool  wideEnded = false;
  float wideEndMm = 0;
  uint8_t aheadHist = 0;           // 3 bit: S3..S5 co line o 3 chu ky gan nhat (bo phieu 2/3)
  uint8_t probeInvTicks = 0;       // dem chu ky lien tiep thay line dao mau trong PROBE

  // SEARCH: dong ho khong dem lai khi chi chop thay line roi mat ngay
  uint32_t searchStartMs = 0;
  float    searchFoundMm = -1e9f;  // odo.pathMm luc TIM THAY LINE gan nhat
  float bumpQuietUntilMm = -1e9f;

  // ALIGN / TURN / UTURN
  char  turnDir = 'L';
  bool  turnNeedClear = false;
  bool  turnCountsCorner = false;
  float turnMinDeg = 25;
  bool  turnCaught = false;        // mat ngoai phia re da bat line -> dang quay cham dua line ve S4
  uint32_t turnCatchMs = 0;
  uint8_t uturnPhase = 0;
  float uturnSeenMm = 0;

  Navigator nav;

  // ve dich
  bool  armed = false;
  bool  finPendingArm = false;     // da xac nhan dung goc truoc dich -> kich hoat ARM ngay khi quay xong
  float lastCornerMm = 0;          // odo.pathMm tai goc gan nhat (de do doan muot truoc goc dich)
  float armMm = 0;
  uint8_t finPhase = 0;
  float finMoveMm = 0;
};

struct RobotContext {
  Params   p;
  Odometry odo;
  RunState run;
  EventRing events;

  State    state = State::WAIT_START;
  uint32_t nowMs = 0;
  uint32_t stateStartMs = 0;
  float    stateStartMm = 0;        // odo.pathMm khi vao state
  float    stateStartDeg = 0;       // odo.headingDeg khi vao state
  uint8_t  raw = 0;                 // bit = 1: cam bien thay DEN
  sensors::LineFeatures feat;
  MotorCommand lastCmd;

  bool     autoStartUsed = false;   // luot sau phai bam nut (hoac tat/bat nguon)
  bool     lineStable = false;
  uint32_t lineStableSinceMs = 0;
};

void robotInit(RobotContext& ctx, const Params& p);
MotorCommand robotStep(RobotContext& ctx, const SensorInput& in);

// tien ich cho fsm.cpp / test
void setState(RobotContext& ctx, State s);
void emit(RobotContext& ctx, Ev code, char a = 0, int16_t v = 0);
float stateMm(const RobotContext& ctx);    // quang duong tuyet doi tu luc vao state
float stateDeg(const RobotContext& ctx);   // |goc quay| tu luc vao state
uint32_t stateMs(const RobotContext& ctx);
bool isRunning(State s);
