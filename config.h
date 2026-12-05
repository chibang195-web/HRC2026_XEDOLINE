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
  // Do thuc te: PWM 140 -> 120 mm/s (PWM 150 = 136 mm/s, PWM 230 = 235 mm/s)
  float mmPerPwm   = 1.237f;
  float pwmDead    = 40.0f;
  float tauMs      = 60.0f;
  float pivotSlip  = 0.85f;   // quay tai cho banh truot -> goc thuc nho hon goc tinh

  // ---------------- Toc do (PWM 0..255, DRV8833 slow decay) ----------------
  // Da giam ~30% toc do thuc theo mo hinh v(pwm) = mmPerPwm*(pwm - 40), giu san >= 135-140 tranh khong quay noi.
  int pwmMax        = 255;
  int speedBoost    = 190;   // doan thang dai (-30% tu 255 -> ~186 mm/s)
  int speedStraight = 175;   // |e| <= 0.5 (-30% tu 230 -> ~167 mm/s)
  int speedSharp    = 135;   // cua gat (san an toan tranh stall, ~118 mm/s)
  int speedMed      = 155;   // -30% tu 200
  int speedAcute    = 135;   // dang theo nhanh chinh cua goc nhon
  int speedProbe    = 135;   // qua nut giao / ALIGN
  int speedTurn     = 160;   // quay tai cho (giam tu 180, giu du mo-men xoay)
  int speedTurnSlow = 140;   // sap bat lai line (giu 140 de khong khung/stutter)
  int speedGap      = 140;   // qua khoang mat line, lui khi quay dau
  int speedSearch   = 155;
  int speedSearchIn = 60;    // banh trong khi tim (lui)
  int speedFinish   = 140;   // giu dung muc PWM da do v140 (120 mm/s) -> finRunMm chinh xac nhat
  int reverseLimit  = -130;  // FOLLOW khong cho banh lui nhanh hon muc nay
  int rampStep      = 4;     // tang toc muot hon (giam tu 6 -> it soc dong/on dinh hon)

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
  float alignMm        = 150.0f;  // odometry da chuan: 150 + ~30 PROBE = 180 mm (truc sat goc 212 mm)
  float turnMinDeg     = 35.0f;   // goc that (~35 do): tranh bat nham nhanh thang o nga 3/4
  float turnMaxDeg     = 155.0f;  // goc that (~155 do): khong quay qua 170 do bat lai line cu
  uint32_t turnMaxMs   = 2500;    // pha quet nhanh
  uint32_t turnCatchMs = 1000;    // mat ngoai da bat line -> toi da bay lau de quay cham dua ve S4
  float bumpQuietMm    = 250.0f; // sau 1 vach ngang da bo qua: 3 go cach 100 mm khong PROBE lai
  bool  ignoreCrossbars = true;

  // ---------------- Mat line / duong cut ----------------
  float deadEndMm      = 110.0f; // > 70 mm (khoang mat line dai nhat) + du phong
  float startGraceMm   = 250.0f; // xuat phat chua thay line: cu di thang
  float uturnBackExtraMm = 15.0f;
  float uturnMinDeg    = 130.0f;  // goc da chuan theo mmPerPwm = 1.237
  float uturnMaxDeg    = 260.0f;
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
  const char* route = "S";
  char defaultChoice  = 'L';     // nhanh khong co -> S -> R
  char defaultTChoice = 'L';     // nga ba chu T (khong co duong thang)
  const char* backtrackPref = "LSR";

  // ---------------- Ve dich (hardcode sa ban SHOWOFF 23/11/2026) ----------------
  // Chi ARM dung tai goc vuong 90 do PHAI tren-phai (truoc o dich 713 mm):
  //   - huong goc phai la 'R' (bo qua cua 'L' o R80 va cho chuyen R500 -> thang tren)
  //   - tong quang >= finMinPathMm (4100 mm: cao hon R80 cuoi, thap hon goc tren-phai ca khi k140 doc thieu)
  //   - doan muot truoc goc >= finMinClearMm (550 mm: loai sach chuoi R80 cach nhau ~200-350 mm)
  int      finAfterJunctions = 0;      // khong phu thuoc dem nut giao (nhung route="S" van di thang qua nut)
  int      finAfterCorners   = 1;
  char     finCornerDir      = 'R';    // chi arm o goc re PHAI (0 = bat ky)
  uint32_t finMinRunMs       = 4000;   // chan nham goc duoi-phai luc moi xuat phat (~1.5 s)
  float    finMinPathMm      = 4100.0f; // an toan ca khi 1 diem k140 doc thieu o toc cao (R80 <= 3500, goc dich ~4800-6650)
  float    finMinClearMm     = 550.0f;  // R80 cach nhau <= 350 mm; doan thang truoc goc dich >= 650-1000 mm
  FinishMode finMode         = FinishMode::RUN;
  // Hinh hoc truc banh: tam o cach goc tren-phai 713 mm; xe dai 237 mm (217 truoc truc, 20 sau truc)
  // -> truc banh dung o 614.5 mm cach goc tren-phai la giua o 300x300 (du +-31.5 mm 2 dau).
  // Chay o speedFinish=140 (dung muc da do v140=120 mm/s), tru quang phanh ~10 mm -> 605 mm.
  float finRunMm           = 605.0f;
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
