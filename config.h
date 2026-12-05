// Tham so thuat toan. Moi quang duong tinh bang mm (doi ra thoi gian qua odometry).
// Gia tri hien tai: sa ban SHOWOFF (ban ve 23/11/2026), chua hieu chinh tren san that.
#pragma once
#include <stdint.h>

enum class FinishMode : uint8_t {
  RUN,        // line chay XUYEN o dich: dung sau finRunMm tinh tu luc arm (Showoff)
  LINE_END,   // line KET THUC trong o: het line -> phanh ngay -> tien/lui finLineEndMoveMm
  CROSSBAR    // vien o la vach den day: thay vach -> chay them finCrossbarMoveMm
};

struct Params {
  // ---------------- Hinh hoc robot (mm) ----------------
  float robotLengthMm      = 237.0f;  // 10 (cam bien nho) + 207 (khung) + 20 (banh lo sau truc)
  float robotWidthMm       = 175.0f;  // 135 + 2 x 20 (banh)
  float wheelTrackMm       = 155.0f;  // tam banh trai -> tam banh phai
  float sensorAheadMm      = 212.0f;  // truc banh -> hang cam bien
  float sensorBackFromNose = 5.0f;    // s: hang cam bien nam sau mui xe bao nhieu

  // ---------------- Mo hinh toc do (hieu chinh bang lenh v/k o console) ----------------
  // v(pwm) = mmPerPwm * (|pwm| - pwmDead)  [mm/s], tre bac 1 voi hang so tauMs
  float mmPerPwm   = 3.2f;    // uoc luong ban dau: ~450 mm/s o PWM 180
  float pwmDead    = 40.0f;
  float tauMs      = 60.0f;
  float pivotSlip  = 0.85f;   // quay tai cho banh truot -> goc thuc nho hon goc tinh

  // ---------------- Toc do (PWM 0..255, DRV8833 slow decay) ----------------
  int pwmMax        = 255;
  int speedBoost    = 255;   // doan thang dai
  int speedStraight = 230;   // |e| <= 0.5
  int speedSharp    = 150;   // cua gat (severity >= 3)
  int speedMed      = 200;   // > muc nay khi vao nut giao -> phanh nhe
  int speedAcute    = 140;   // dang theo nhanh chinh cua goc nhon
  int speedProbe    = 150;   // qua nut giao / ALIGN
  int speedTurn     = 180;   // quay tai cho
  int speedTurnSlow = 120;   // sap bat lai line
  int speedGap      = 170;   // qua khoang mat line, lui khi quay dau
  int speedSearch   = 180;
  int speedSearchIn = 60;    // banh trong khi tim (lui)
  int speedFinish   = 140;   // sau khi arm: cham + on dinh -> dung chinh xac
  int reverseLimit  = -150;  // FOLLOW khong cho banh lui nhanh hon muc nay
  int rampStep      = 6;     // tang toc toi da moi chu ky

  // ---------------- PD bam line (e: don vi vi tri cam bien, 7 mat: -3..+3) ----------------
  float Kp     = 35.0f;
  float Kd     = 0.20f;      // nhan voi de/dt (don vi/s)
  float dAlpha = 0.35f;      // loc thong thap dao ham
  float curveDWeight  = 5.0f;   // trong so |de| moi chu ky trong "nang luong cong"
  float boostAfterMm  = 150.0f; // thang on dinh bao xa thi tang len speedBoost

  // ---------------- Nhan dang ----------------
  int   wideConfirm     = 2;     // chu ky xac nhan vach ngang
  int   invConfirm      = 3;     // > wideConfirm
  float invContMax      = 1.0f;  // line dao mau moi phai gan lastErr
  uint32_t invProbeLockMs = 50;  // sau khi doi mau: khong PROBE
  int   lostConfirm     = 4;     // mat line lien tuc 4 chu ky moi xu ly
  float acuteMinSep     = 2.5f;  // 2 cum cach >= 2.5 vi tri cam bien = goc nhon
  int   acuteConfirm    = 2;
  float acuteClearMm    = 40.0f; // het tach cum chung nay -> bao nham, ve FOLLOW
  float acuteMaxMm      = 250.0f;
  uint32_t liftMs       = 700;   // toan den lau -> bi nhac len -> dung

  // ---------------- Nut giao / goc ----------------
  float probeAfterMm   = 15.0f;  // het vach ngang -> chay them roi moi xet "con line phia truoc"
  float probeMaxMm     = 80.0f;
  uint32_t probeBrakeMs = 0;     // 0: bo phanh cung khi vao PROBE (tranh sut ap/khung o nut giao)
  // Chay thang truoc khi quay (cam bien cach truc 212 mm): de truc banh toi gan vach nhanh roi
  // moi quay -> cam bien bat line thang huong. Mo phong 2D (lech khi thoat TURN):
  //   motor tre 60 ms: 90 -> ~23 do, 150 -> ~6 do | tre 100 ms: 90 -> ~16 do, 150 -> ~0 do.
  // Van re nghieng vao trong -> tang them; quay xong phai be nguoc lai -> giam.
  float alignMm        = 150.0f;  // truoc: 90
  float turnMinDeg     = 45.0f;  // ~30 do that: tranh bat nham nhanh thang o nga 3/4 (truoc: 25)
  // Goc UOC LUONG (odometry bao du ~1.5 lan, nhu uturnMinDeg 280 ~ 180 that):
  // 240 uoc luong ~ 160 that. Khong de cao hon: quay ~170 that se bat lai chinh line vua di toi.
  float turnMaxDeg     = 240.0f;  // pha quet nhanh (truoc: 200 ~ 133 that)
  uint32_t turnMaxMs   = 2500;    // pha quet nhanh (truoc: 1500)
  uint32_t turnCatchMs = 1000;    // mat ngoai da bat line -> toi da bay lau de quay cham dua ve S4
  float bumpQuietMm    = 250.0f; // sau 1 vach ngang da bo qua: 3 go cach 100 mm khong PROBE lai
  bool  ignoreCrossbars = true;

  // ---------------- Mat line / duong cut ----------------
  float deadEndMm      = 110.0f; // > 70 mm (khoang mat line dai nhat) + du phong
  float startGraceMm   = 250.0f; // xuat phat chua thay line: cu di thang
  float uturnBackExtraMm = 15.0f;
  float uturnMinDeg    = 240.0f;  // goc UOC LUONG (~160 that; truoc: 280): co du du phong khi pin day
  float uturnMaxDeg    = 440.0f;  // pha quet nhanh (truoc: 350): tranh UTURN_FAIL khi pin yeu/san rit
  char  uturnDir       = 'L';
  uint32_t searchMaxMs = 1500;
  // Tim thay line nhung bam chua duoc bay nhieu mm da mat lai -> coi la cung 1 lan tim,
  // khong dem lai searchMaxMs. 0 = nhu ban cu (dem lai moi lan -> co the quay mai).
  float searchProgressMm = 100.0f;

  // ---------------- Lo trinh ----------------
  // 'S' thang, 'L' trai, 'R' phai, 'B' quay dau. Chu thuong = lenh cho nga tu (vach ngang du).
  // Goc 1 huong khong tinh. Rong = moi nut dung defaultChoice.
  // Uu tien TRAI truoc: L -> S -> R (ca luc vao nut lan dau lan luc backtrack).
  // Showoff: nga ba canh duoi = thang + nhanh phai (bay), khong co trai -> van di thang.
  const char* route = "";
  char defaultChoice  = 'L';     // nhanh khong co -> S -> R
  char defaultTChoice = 'L';     // nga ba chu T (khong co duong thang)
  const char* backtrackPref = "LSR";

  // ---------------- Ve dich ----------------
  // Arm khi: >= finAfterJunctions nut giao, sau nut giao cuoi >= finAfterCorners goc, va da
  // chay >= finMinRunMs. Chi xet ngay sau khi xong 1 goc -> diem moc quang duong ro rang.
  // DEM GOC TU LOG lan chay thu: cua R80 co the duoc tinh la goc.
  int      finAfterJunctions = 1;
  int      finAfterCorners   = 1;
  uint32_t finMinRunMs       = 8000;   // dat ~85% thoi gian 1 vong do duoc
  FinishMode finMode         = FinishMode::RUN;
  // RUN: = d(diem arm -> tam o) + (L/2 - s) - o. Showoff: 713 + 113 - d_arm - o (do lai!)
  float finRunMm           = 760.0f;
  float finLineEndMoveMm   = -37.0f;   // mep xa: -(150 + s - L/2 + o); mep gan: +(150 - s + L/2 - o)
  float finCrossbarMoveMm  = 264.0f;   // 150 - s + L/2 - o
  uint32_t finBrakeMs      = 150;
  uint32_t stopBrakeMs     = 250;

  // ---------------- Xuat phat ----------------
  bool     autoStart        = true;    // bat nguon = kich hoat (the le: tat nguon vao START)
  uint32_t autoStartStableMs = 300;
  uint32_t countdownMs      = 300;     // chi khi xuat phat bang nut

  // ---------------- Vat can (HY-SRF05 chua lap) ----------------
  bool useObstacle = false;
  int  avStartMm   = 150;
};
