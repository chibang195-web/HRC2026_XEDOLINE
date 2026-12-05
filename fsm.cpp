#include "fsm.h"
#include <math.h>

using namespace sensors;

namespace fsm {

// ---------------------------------------------------------------------------
// Tien ich
// ---------------------------------------------------------------------------
static MotorCommand wheels(int l, int r) {
  MotorCommand c;
  c.pwmL = (int16_t)l;
  c.pwmR = (int16_t)r;
  c.coast = false;
  return c;
}

static float pathMm(const RobotContext& ctx) { return ctx.odo.pathMm; }
static void restartClock(RobotContext& ctx) { setState(ctx, ctx.state); }
static bool centerOn(const RobotContext& ctx) { return (ctx.run.lineMask & CENTER_MASK) != 0; }

static void stopRun(RobotContext& ctx, Ev why) {
  emit(ctx, why);
  setState(ctx, State::STOPPED);
}

static bool canArmAtCorner(const RobotContext& ctx, char dir, float clearMm) {
  const RunState& r = ctx.run;
  const Params& p = ctx.p;
  if (r.armed || r.nav.backtracking) return false;
  if (p.finCornerDir && dir != p.finCornerDir) return false;
  if (r.nav.junctionCount < p.finAfterJunctions) return false;
  if (r.nav.cornersAfterJ < p.finAfterCorners) return false;
  if (ctx.nowMs - r.runStartMs < p.finMinRunMs) return false;
  if (pathMm(ctx) < p.finMinPathMm) return false;
  if (clearMm < p.finMinClearMm) return false;
  return true;
}

static void armFinishNow(RobotContext& ctx) {
  RunState& r = ctx.run;
  if (r.armed) return;
  r.armed = true;
  r.finPendingArm = false;
  r.armMm = pathMm(ctx);
  emit(ctx, Ev::ARMED);
}

static void checkArm(RobotContext& ctx) {
  RunState& r = ctx.run;
  if (r.finPendingArm) armFinishNow(ctx);
}

void setInverted(RobotContext& ctx, bool inv) {
  RunState& r = ctx.run;
  r.inverted = inv;
  r.invTicks = 0;
  r.lineMask = inv ? invert(ctx.raw) : ctx.raw;
  r.probeLockUntilMs = ctx.nowMs + ctx.p.invProbeLockMs;
  emit(ctx, inv ? Ev::INV_ENTER : Ev::INV_EXIT);
}

void resumeFollow(RobotContext& ctx, bool keepSpeed) {
  RunState& r = ctx.run;
  LineFeatures f = extract(r.lineMask, r.ctl.lastErr, ctx.p.acuteMinSep);
  r.ctl.reset(f.any ? f.mainErr : 0.0f, keepSpeed ? -1 : ctx.p.speedSharp);
  r.wideTicks = 0;
  r.lostTicks = 0;
  r.splitTicks = 0;
  r.acuteSide = 0;
  r.holdCmd = straight(r.ctl.curBase);
  setState(ctx, State::FOLLOW);
}

void startRun(RobotContext& ctx) {
  ctx.autoStartUsed = true;
  ctx.run = RunState{};
  ctx.odo.reset();
  RunState& r = ctx.run;
  r.runStartMs = ctx.nowMs;
  float c;
  r.inverted = !singleLine(ctx.raw, c) && singleLine(invert(ctx.raw), c);
  r.lineMask = r.inverted ? invert(ctx.raw) : ctx.raw;
  emit(ctx, Ev::RUN_START, r.inverted ? 'I' : 'N');
  resumeFollow(ctx, false);
}

// align = true: chay thang alignMm truoc khi quay (cam bien nam xa truoc truc banh)
static void startTurn(RobotContext& ctx, char dir, bool align, bool countsCorner, float minDeg) {
  RunState& r = ctx.run;
  r.turnDir = dir;
  r.turnCountsCorner = countsCorner;
  r.turnMinDeg = minDeg;
  r.turnCaught = false;
  r.searchFoundMm = -1e9f;         // thao tac re moi: khong de dong ho SEARCH cu con hieu luc
  if (align && ctx.p.alignMm > 0) {
    setState(ctx, State::ALIGN);
  } else {
    r.turnNeedClear = centerOn(ctx);
    setState(ctx, State::TURN);
  }
}

static void startUturn(RobotContext& ctx) {
  ctx.run.uturnPhase = 0;
  ctx.run.turnCaught = false;
  ctx.run.searchFoundMm = -1e9f;
  setState(ctx, State::UTURN);
}

static void enterSearch(RobotContext& ctx, bool resetClock = false) {
  RunState& r = ctx.run;
  // Vua TIM THAY LINE nhung bam chua duoc searchProgressMm da mat lai -> van la lan tim cu,
  // giu nguyen dong ho (truoc day dem lai tu 0 moi lan -> mat ngoai chop line la quay mai).
  // Rieng khi vao tu TURN_TIMEOUT (pathMm khong tang khi quay tai cho): luon reset dong ho.
  if (resetClock || pathMm(ctx) - r.searchFoundMm >= ctx.p.searchProgressMm) r.searchStartMs = ctx.nowMs;
  emit(ctx, Ev::SEARCH_ENTER);
  setState(ctx, State::SEARCH);
}

static void enterFinish(RobotContext& ctx, Ev why, float moveMm) {
  emit(ctx, why);
  ctx.run.finMoveMm = moveMm;
  ctx.run.finPhase = 0;
  setState(ctx, State::FINISH);
}

static void enterProbe(RobotContext& ctx, const LineFeatures& f) {
  RunState& r = ctx.run;
  r.seenL = f.leftWide;
  r.seenR = f.rightWide;
  r.seenFull = f.fullBar;
  r.probeBrake = ctx.p.probeBrakeMs > 0 && r.ctl.curBase > ctx.p.speedMed;
  r.wideEnded = false;
  r.wideTicks = 0;
  r.aheadHist = 0;
  r.probeInvTicks = 0;
  setState(ctx, State::PROBE);
}

// ---------------------------------------------------------------------------
// Nut giao: thu tu uu tien theo spec 6.1.3
// ---------------------------------------------------------------------------
void decideJunction(RobotContext& ctx) {
  RunState& r = ctx.run;
  const Params& p = ctx.p;
  Navigator& nav = r.nav;

  // 0) "Vach ngang" thuc ra la mep vung dao mau -> can xac nhan >= invConfirm chu ky lien tiep
  //    trong PROBE (tranh 1 chu ky nhieu / loa tren nga 3-4 lam lat nham dao mau)
  if (r.probeInvTicks >= p.invConfirm) {
    setInverted(ctx, !r.inverted);
    resumeFollow(ctx, true);
    return;
  }

  // "Con line phia truoc": bo phieu 2/3 chu ky cuoi sau khi qua vach ngang
  uint8_t h = r.aheadHist & 7;
  bool ahead = r.wideEnded && (((h & 1) + ((h >> 1) & 1) + ((h >> 2) & 1)) >= 2);
  // Xe vao cheo: nua trai / nua phai thay vach o 2 chu ky khac nhau -> van la vach du.
  // (Truoc day cung 1 nga 4: vao thang -> "vach ngang, di thang"; vao cheo -> nut giao, re.)
  bool full = r.seenFull || (r.seenL && r.seenR);
  bool canL = r.seenL || full;
  bool canR = r.seenR || full;

  // 1) Vien o dich la vach den
  if (full && r.armed && p.finMode == FinishMode::CROSSBAR) {
    enterFinish(ctx, Ev::FINISH_CROSSBAR, p.finCrossbarMoveMm);
    return;
  }

  // 2) Goc 1 huong - xet TRUOC backtrack (goc trong nhanh cut khi quay ve khong phai nut giao)
  if (!ahead && canL != canR) {
    char d = canL ? 'L' : 'R';
    bool counts = !nav.backtracking;
    if (counts) nav.cornersAfterJ++;
    float clearMm = pathMm(ctx) - r.lastCornerMm;
    r.lastCornerMm = pathMm(ctx);
    if (counts && canArmAtCorner(ctx, d, clearMm)) r.finPendingArm = true;
    emit(ctx, Ev::CORNER, d, (int16_t)nav.cornersAfterJ);
    startTurn(ctx, d, true, counts, p.turnMinDeg);
    return;
  }

  if (!ahead && !canL && !canR) { resumeFollow(ctx, false); return; }

  // 3) Dang quay ve tu duong cut -> chon nhanh chua thu.
  //    Neu gap vach ngang/go giam toc (full && ahead) ma nut tren dinh stack KHONG phai nga 4
  //    (opts != 7) va dang bat ignoreCrossbars -> do la go giam toc / nga 4 da bo qua luc vao,
  //    KHONG duoc pop nham nut nga 3 tren stack.
  if (nav.backtracking && nav.top > 0) {
    bool topIsFourWay = (nav.stack[nav.top - 1].opts == 7);
    if (full && ahead && p.ignoreCrossbars && !topIsFourWay) {
      emit(ctx, Ev::CROSSBAR_IGNORED);
      r.bumpQuietUntilMm = pathMm(ctx) + p.bumpQuietMm;
      resumeFollow(ctx, true);
      return;
    }
    char target;
    char rel = nav.backtrackStep(p.backtrackPref, target);
    emit(ctx, Ev::BACKTRACK, target, (int16_t)rel);
    if (rel == 'S') resumeFollow(ctx, true);
    else startTurn(ctx, rel, true, false, p.turnMinDeg);
    return;
  }

  // 4) Go giam toc / nga tu di thang: khong tinh vao ROUTE
  if (full && ahead && p.ignoreCrossbars && !nav.nextIsCrossing(p.route)) {
    emit(ctx, Ev::CROSSBAR_IGNORED);
    r.bumpQuietUntilMm = pathMm(ctx) + p.bumpQuietMm;
    resumeFollow(ctx, true);
    return;
  }

  // 5) Nut giao co lua chon
  char ch = nav.nextChoice(p.route, p.defaultChoice, p.defaultTChoice, canL, ahead, canR);
  uint8_t opts = (uint8_t)((canL ? 1 : 0) | (ahead ? 2 : 0) | (canR ? 4 : 0));
  nav.junctionCount++;
  nav.cornersAfterJ = 0;
  if (!nav.push(opts, ch)) emit(ctx, Ev::STACK_FULL);
  emit(ctx, Ev::JUNCTION, ch, (int16_t)opts);

  if (ch == 'S')      resumeFollow(ctx, true);
  else if (ch == 'B') startUturn(ctx);
  else                startTurn(ctx, ch, true, false, p.turnMinDeg);
  checkArm(ctx);
}

// ---------------------------------------------------------------------------
// Tung state
// ---------------------------------------------------------------------------
static MotorCommand doFollow(RobotContext& ctx, const SensorInput& in, float dt, float ds) {
  RunState& r = ctx.run;
  const Params& p = ctx.p;
  const LineFeatures& f = ctx.feat;

  if (!f.any) {                                     // mat line
    if (++r.lostTicks < p.lostConfirm) return r.holdCmd;
    r.lostTicks = 0;
    if (r.armed && p.finMode == FinishMode::LINE_END) {
      enterFinish(ctx, Ev::FINISH_LINE_END, p.finLineEndMoveMm);
      return brakeCmd();
    }
    if (!r.lineEverSeen || (r.lastSeen & MID_MASK)) {   // line ket thuc phia truoc
      emit(ctx, Ev::GAP_ENTER);
      setState(ctx, State::GAP);
      return straight(p.speedGap);
    }
    enterSearch(ctx);                               // vang ra mep (truot o cua)
    return r.holdCmd;
  }
  r.lostTicks = 0;
  r.lastSeen = r.lineMask;
  r.lineEverSeen = true;

  // Khi da ARM che do RUN (doan thang cuoi vao o dich): tat PROBE va ACUTE_PREP
  // de vien mong cua o dich 300x300 khong kich hoat nham nut giao/goc lam xe be ra ngoai o.
  bool finalRun = r.armed && p.finMode == FinishMode::RUN;

  // Vach ngang / goc / nut giao
  if (!finalRun && f.wide() && ctx.nowMs >= r.probeLockUntilMs) {
    bool quiet = f.fullBar && pathMm(ctx) < r.bumpQuietUntilMm && !r.nav.nextIsCrossing(p.route);
    if (quiet) {
      r.wideTicks = 0;
    } else if (++r.wideTicks >= p.wideConfirm) {
      enterProbe(ctx, f);
      return straight(p.speedProbe);
    }
  } else {
    r.wideTicks = 0;
  }

  // Goc nhon: 2 cum tach roi
  if (!finalRun && f.hasSplit) {
    if (++r.splitTicks >= p.acuteConfirm) {
      r.acuteSide = f.splitSide;
      r.acuteStartMm = r.acuteLastSplitMm = pathMm(ctx);
      emit(ctx, Ev::ACUTE_PREP, f.splitSide);
      setState(ctx, State::ACUTE_PREP);
    }
  } else {
    r.splitTicks = 0;
  }

  // Vat can (HY-SRF05) - khung: dung lai khi thay vat gan (vong qua chua lam)
  if (p.useObstacle && in.obsFresh) {
    bool hit = in.obsFront_mm > 0 && in.obsFront_mm <= p.avStartMm && fabsf(f.mainErr) <= 1.5f;
    r.obsHits = hit ? (uint8_t)(r.obsHits + 1) : 0;
    if (r.obsHits >= 2) {
      emit(ctx, Ev::OBSTACLE, 0, in.obsFront_mm);
      setState(ctx, State::AVOID);
      return brakeCmd();
    }
  }

  // Ve dich - line chay xuyen o: dung sau finRunMm tinh tu luc arm
  if (r.armed && p.finMode == FinishMode::RUN && pathMm(ctx) - r.armMm >= p.finRunMm) {
    enterFinish(ctx, Ev::FINISH_RUN, 0);
    return brakeCmd();
  }

  int cap = r.armed ? p.speedFinish : -1;
  MotorCommand c = r.ctl.step(f.mainErr, dt, ds, cap, p);
  r.holdCmd = c;
  return c;
}

static MotorCommand acuteTurn(RobotContext& ctx) {
  RunState& r = ctx.run;
  char d = r.acuteSide;
  bool counts = !r.nav.backtracking;
  if (counts) r.nav.cornersAfterJ++;
  r.lastCornerMm = pathMm(ctx);
  emit(ctx, Ev::ACUTE_TURN, d, (int16_t)r.nav.cornersAfterJ);
  startTurn(ctx, d, false, counts, 30.0f);
  return pivotCmd(d, ctx.p.speedTurn);
}

static MotorCommand doAcutePrep(RobotContext& ctx, float dt, float ds) {
  RunState& r = ctx.run;
  const Params& p = ctx.p;
  const LineFeatures& f = ctx.feat;

  if (!f.any) {                                     // het nhanh chinh -> quay ve nhanh phu
    if (++r.lostTicks < 2) return r.holdCmd;
    return acuteTurn(ctx);
  }
  r.lostTicks = 0;
  r.lastSeen = r.lineMask;
  if (f.wide()) return acuteTurn(ctx);              // toi dinh goc: 2 nhanh nhap lai
  // chi con 1 cum va no nhay sang phia nhanh phu -> nhanh chinh da het
  if (f.count == 1 && fabsf(f.mainErr - r.ctl.lastErr) >= 0.8f * p.acuteMinSep) return acuteTurn(ctx);

  if (f.hasSplit) r.acuteLastSplitMm = pathMm(ctx);
  if (pathMm(ctx) - r.acuteLastSplitMm >= p.acuteClearMm || pathMm(ctx) - r.acuteStartMm >= p.acuteMaxMm) {
    emit(ctx, Ev::ACUTE_CANCEL);
    resumeFollow(ctx, true);
  }
  MotorCommand c = r.ctl.step(f.mainErr, dt, ds, p.speedAcute, p);
  r.holdCmd = c;
  return c;
}

static MotorCommand doProbe(RobotContext& ctx) {
  RunState& r = ctx.run;
  const Params& p = ctx.p;
  const LineFeatures& f = ctx.feat;
  r.seenL |= f.leftWide;
  r.seenR |= f.rightWide;
  r.seenFull |= f.fullBar;

  float c;
  bool invOk = r.inverted ? singleLine(ctx.raw, c) : singleLine(invert(ctx.raw), c);
  r.probeInvTicks = invOk ? (uint8_t)(r.probeInvTicks + 1) : 0;

  bool wideNow = f.wide();
  if (wideNow) {
    r.wideEnded = false;
    r.aheadHist = 0;               // khong de bit cua chinh vach ngang lan vao aheadHist
  } else {
    if (!r.wideEnded) {
      r.wideEnded = true;
      r.wideEndMm = pathMm(ctx);
    }
    r.aheadHist = (uint8_t)((r.aheadHist << 1) | ((r.lineMask & AHEAD_MASK) ? 1 : 0));
  }
  if ((r.wideEnded && pathMm(ctx) - r.wideEndMm >= p.probeAfterMm) || stateMm(ctx) >= p.probeMaxMm) {
    decideJunction(ctx);
    return straight(p.speedProbe);
  }
  if (r.probeBrake && stateMs(ctx) < p.probeBrakeMs) return brakeCmd();
  if (!wideNow && f.count == 1) return mixDrive(p.speedProbe, 0.5f * p.Kp * f.mainErr, 0, p);
  return straight(p.speedProbe);
}

static MotorCommand doAlign(RobotContext& ctx) {
  RunState& r = ctx.run;
  const Params& p = ctx.p;
  const LineFeatures& f = ctx.feat;
  if (stateMm(ctx) >= p.alignMm) {
    r.turnNeedClear = centerOn(ctx);
    setState(ctx, State::TURN);
    return pivotCmd(r.turnDir, p.speedTurn);
  }
  // Giu thang theo nhanh truoc mat (neu co) trong 150 mm ALIGN de khong troi lech khi khong co encoder
  if (f.count == 1 && !f.wide()) return mixDrive(p.speedProbe, 0.5f * p.Kp * f.mainErr, 0, p);
  return straight(p.speedProbe);
}

static MotorCommand doTurn(RobotContext& ctx) {
  RunState& r = ctx.run;
  const Params& p = ctx.p;
  bool center = centerOn(ctx);
  float deg = stateDeg(ctx);
  // Nua cam bien phia re (re phai: S5..S7) quet toi line moi truoc; line cu (duong thang o nga 3)
  // nam o nua ben kia nen khong bi nham.
  uint8_t lead = (r.turnDir == 'L') ? OUTER_L : OUTER_R;
  uint8_t trail = (r.turnDir == 'L') ? OUTER_R : OUTER_L;

  if (r.turnNeedClear) {
    if (!center) r.turnNeedClear = false;
  } else if (deg >= r.turnMinDeg) {
    // Neu mat ngoai phia re da bat line (turnCaught) ma line vuot qua S4 sang nua ben kia (trail)
    // thi cung thoat ngay de PD keo ve, tranh quay lo them 1000 ms roi TURN_TIMEOUT.
    if (center || (r.turnCaught && (r.lineMask & trail))) {
      bool counted = r.turnCountsCorner;
      resumeFollow(ctx, false);
      if (counted) checkArm(ctx);
      return brakeCmd();           // ham da xoay nhe 1 nhip thay vi tiep tuc pivotCmd
    }
    if (!r.turnCaught && (r.lineMask & lead)) {    // pha 2: mat ngoai da bat line
      r.turnCaught = true;
      r.turnCatchMs = ctx.nowMs;
      emit(ctx, Ev::TURN_CATCH, r.turnDir);
    }
  }

  // Pha 1 (quet nhanh) bi gioi han goc/thoi gian. Pha 2 (da thay line) chi bi gioi han thoi gian
  // rieng: khong bo cuoc khi line da nam o mat ngoai, chi con vai do nua la toi S4.
  bool timeout = r.turnCaught ? (ctx.nowMs - r.turnCatchMs >= p.turnCatchMs)
                              : (deg >= p.turnMaxDeg || stateMs(ctx) >= p.turnMaxMs);
  if (timeout) {
    emit(ctx, Ev::TURN_TIMEOUT, r.turnDir);
    r.ctl.lastErr = (r.turnDir == 'L') ? -3.0f : 3.0f;
    enterSearch(ctx, true);
    return coastCmd();
  }
  return pivotCmd(r.turnDir, r.turnCaught ? p.speedTurnSlow : p.speedTurn);
}

static MotorCommand doGap(RobotContext& ctx) {
  RunState& r = ctx.run;
  const Params& p = ctx.p;
  if (r.lineMask) {
    emit(ctx, Ev::GAP_FOUND);
    resumeFollow(ctx, true);
    return straight(p.speedGap);
  }
  bool graceOver = r.lineEverSeen || pathMm(ctx) >= p.startGraceMm;
  if (stateMm(ctx) >= p.deadEndMm && graceOver) {
    emit(ctx, Ev::DEAD_END, 0, (int16_t)r.nav.top);
    if (r.nav.top > 0) r.nav.backtracking = true;
    startUturn(ctx);
    return brakeCmd();
  }
  return straight(p.speedGap);
}

// Pha 0: lui ve dau line. Pha 1: lui them chut. Pha 2: quay tai cho ~180 do, 2 pha bat line.
static MotorCommand doUturn(RobotContext& ctx) {
  RunState& r = ctx.run;
  const Params& p = ctx.p;
  if (r.uturnPhase == 0) {
    if (stateMs(ctx) < 24) return coastCmd();      // giam xung dong truoc khi dao chieu lui
    if (r.lineMask) {
      r.uturnPhase = 1;
      r.uturnSeenMm = pathMm(ctx);
    } else if (stateMm(ctx) >= p.deadEndMm + 60.0f) {
      r.uturnPhase = 2;
      r.turnNeedClear = false;
      r.turnCaught = false;
      restartClock(ctx);
    } else {
      return straight(-p.speedGap);
    }
  }
  if (r.uturnPhase == 1) {
    if (pathMm(ctx) - r.uturnSeenMm < p.uturnBackExtraMm) return straight(-p.speedGap);
    r.uturnPhase = 2;
    r.turnNeedClear = (r.lineMask != 0);           // cho tat ca mat roi khoi line cu
    r.turnCaught = false;
    restartClock(ctx);
  }
  if (stateMs(ctx) < 20) return coastCmd();        // giam xung dong truoc khi quay tai cho
  bool center = centerOn(ctx);
  float deg = stateDeg(ctx);
  uint8_t lead = (p.uturnDir == 'L') ? OUTER_L : OUTER_R;
  uint8_t trail = (p.uturnDir == 'L') ? OUTER_R : OUTER_L;
  if (r.turnNeedClear) {
    if (!r.lineMask) r.turnNeedClear = false;
  } else if (deg >= p.uturnMinDeg) {
    if (center || (r.turnCaught && (r.lineMask & trail))) {
      emit(ctx, Ev::UTURN_DONE);
      resumeFollow(ctx, false);
      return brakeCmd();
    }
    if (!r.turnCaught && (r.lineMask & lead)) {
      r.turnCaught = true;
      r.turnCatchMs = ctx.nowMs;
      emit(ctx, Ev::TURN_CATCH, p.uturnDir);
    }
  }
  bool timeout = r.turnCaught ? (ctx.nowMs - r.turnCatchMs >= p.turnCatchMs)
                              : (deg >= p.uturnMaxDeg || stateMs(ctx) >= 4000);
  if (timeout) { stopRun(ctx, Ev::UTURN_FAIL); return brakeCmd(); }
  return pivotCmd(p.uturnDir, r.turnCaught ? p.speedTurnSlow : p.speedTurn);
}

static MotorCommand doSearch(RobotContext& ctx) {
  RunState& r = ctx.run;
  const Params& p = ctx.p;
  if (r.lineMask) {
    emit(ctx, Ev::SEARCH_FOUND);
    r.searchFoundMm = pathMm(ctx);
    resumeFollow(ctx, false);
    if (r.finPendingArm) armFinishNow(ctx);        // du phong neu TURN o goc dich bi timeout sang SEARCH
    return straight(p.speedTurnSlow);
  }
  if (ctx.nowMs - r.searchStartMs >= p.searchMaxMs) { stopRun(ctx, Ev::SEARCH_TIMEOUT); return brakeCmd(); }
  if (r.ctl.lastErr < 0) return wheels(-p.speedSearchIn, p.speedSearch);   // line o ben trai
  return wheels(p.speedSearch, -p.speedSearchIn);
}

static MotorCommand doAvoid(RobotContext& ctx) {
  // Chua co vong qua vat can (SRF05 chua lap): phanh roi dung han.
  if (stateMs(ctx) >= 300) { setState(ctx, State::STOPPED); }
  return brakeCmd();
}

static MotorCommand doFinish(RobotContext& ctx) {
  RunState& r = ctx.run;
  const Params& p = ctx.p;
  if (r.finPhase == 0) {                       // phanh han
    if (stateMs(ctx) < p.finBrakeMs) return brakeCmd();
    r.finPhase = (fabsf(r.finMoveMm) < 1.0f) ? 2 : 1;
    restartClock(ctx);
  }
  if (r.finPhase == 1) {                       // can chinh vi tri
    if (stateMm(ctx) < fabsf(r.finMoveMm)) {
      const LineFeatures& f = ctx.feat;
      if (r.finMoveMm > 0 && f.count == 1 && !f.wide())
        return mixDrive(p.speedFinish, 0.5f * p.Kp * f.mainErr, 0, p);
      return straight(r.finMoveMm > 0 ? p.speedFinish : -p.speedFinish);
    }
    r.finPhase = 2;
  }
  stopRun(ctx, Ev::FINISH_DONE);
  return brakeCmd();
}

MotorCommand step(RobotContext& ctx, const SensorInput& in, float dt, float ds) {
  switch (ctx.state) {
    case State::FOLLOW:     return doFollow(ctx, in, dt, ds);
    case State::ACUTE_PREP: return doAcutePrep(ctx, dt, ds);
    case State::PROBE:      return doProbe(ctx);
    case State::ALIGN:      return doAlign(ctx);
    case State::TURN:       return doTurn(ctx);
    case State::GAP:        return doGap(ctx);
    case State::SEARCH:     return doSearch(ctx);
    case State::UTURN:      return doUturn(ctx);
    case State::AVOID:      return doAvoid(ctx);
    case State::FINISH:     return doFinish(ctx);
    default:                return coastCmd();
  }
}

}  // namespace fsm
