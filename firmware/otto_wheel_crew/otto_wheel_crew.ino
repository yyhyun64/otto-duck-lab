/*
 * otto_wheel_crew — 바퀴 오또(영현 자율주행 오또) 펌웨어. OTTO CREW 웹(web/otto-crew.html)이 보내는 명령을 그대로 알아듣는다.
 *
 * 걷는 오또(firmware/otto_nano_walk)와 명령 · 대답 형식을 맞췄다. 웹은 고치지 않는다.
 * 원래 올라가 있던 AutoDrivingRobot_Crew 펌웨어는 backup/에 통째로 떠 둠 (되돌리는 법은 README.md).
 *
 * 하드웨어 (원래 펌웨어를 읽어서 알아낸 것):
 *   바퀴   연속회전 서보  왼쪽 D9 · 오른쪽 D10      고개  서보 D11 (90 정면, 클수록 왼쪽)
 *   초음파 Trig D7 · Echo D8                       바닥 센서  A0(왼) · A1(오른), 50 아래 = 반사 적음
 *   블루투스 모듈  소프트시리얼 RX D2 · TX D12 (9600)   USB 시리얼 9600도 같은 명령
 *   도트 표정 · 부저 없음 → e(표정) · n(음) · z(소리)는 조용히 무시
 *
 * 명령 (줄 끝 \n):
 *   w b l r [주기 수]          앞 · 뒤 · 왼쪽 돌기 · 오른쪽 돌기 (기본 4주기)
 *   u s m k [주기 수]          위아래(앞뒤 흔들) · 좌우 흔들 · 문워크 · 까치발(잔걸음)
 *   dn <동작 번호> <ms>        크루 웹 춤: 1 앞 2 뒤 3 왼 4 오 5 updown 6 swing 7 문워크L 8 문워크R
 *                              9 tiptoe 10 bounce 11 wave 12 twist 13 shuffle 14 pose_l 15 pose_r 16 kick
 *   bpm <n>   p <ms>   a <0~100>   show   v <10~100>  바퀴 최고 속도 상한 (EEPROM, 기본 10 — USB 전원용, 고개도 같이 작게)
 *   x · h  멈춤(차렷)          off  서보 힘 빼기          wheels on|off  바퀴 끄고 고개만
 *   mode off|guard|follow|line|react    dist  거리 · 바닥 센서
 *   dbg [on|off]  전압 대답    safe …  (받기만, 항상 천천히 출발)    i  하드웨어 정보
 *
 * 손으로 노래 고르기 (블루투스 없이, 아래 "손으로 노래 고르기" 부분):
 *   초음파 앞에서 손을 N번 흔들면 N번 노래 (번호 = 크루 화면 곡 카드 순서, songs.h)
 *   song                 지금 설정 · 상태          song on|off   켜기 · 끄기 (EEPROM, 기본 켬)
 *   song <번호>          손 대신 번호로 고르기      song stop     춤 멈추기        songs  노래 목록
 *   near <5~40>          손을 '가까이'로 볼 거리 cm (EEPROM, 기본 12)
 *   ht <-60~60>          고개 영점 (서보 90이 정면이 아닐 때, + = 왼쪽, EEPROM)
 *   hl <5~85>  hr <5~85>  고개 왼쪽 · 오른쪽 끝 (정면에서 몇 도, EEPROM, 기본 35) — 춤 · 신호는 이 안에서만.  hs <n> 양쪽 같이
 *   head <0~180>         고개를 그 각도로 (끝 찾기용: 끝 제한 없이 천천히). 멈춘 고개는 0.4초 뒤 힘 뺌
 *   서보 초기화 (새 서보 · 고개 끼우기 전, BPLab 가이드): ht 0 → head 90 으로 서보를 90도에 세우고 고개를 정면으로 끼움
 *   hand on|off          초음파 값 보기 (#U <거리cm> <손 1/0> <센 수> <들어오는 선> <나가는 선>, 0.06초마다) — web/wheel-debug.html
 *   보내는 줄: #W <센 수>  #SONG <번호> <key>  #STOP  #S <상태 0~4>  (크루 화면 · 디버그 화면이 들음)
 */
#include <Servo.h>
#include <SoftwareSerial.h>
#include <EEPROM.h>
#include "types.h"
#include "songs.h"

// ── 핀 ──
static const uint8_t WHEEL_L = 9, WHEEL_R = 10, HEAD = 11;
static const uint8_t US_TRIG = 7, US_ECHO = 8;
static const uint8_t LINE_L = A0, LINE_R = A1;
static const uint8_t BT_RX = 2, BT_TX = 12;

// ── 바퀴 보정: 원래 펌웨어 값 그대로 (멈춤점 왼 90 · 오른 88, 오른쪽은 거꾸로 달려 있음) ──
static inline int wheelAngleL(int v) { return 90 + (long)v * 30 / 100; }
static inline int wheelAngleR(int v) { return 88 - v / 4; }

static const int16_t RAMP_PER_TICK = 3;    // 20ms마다 바퀴 속도 최대 변화 (갑자기 켜서 전류가 몰리는 것 막기)
static const int16_t HEAD_PER_TICK = 3;    // 20ms마다 고개 최대 변화 (도)
// 바퀴 최고 속도 상한 % (v 명령, EEPROM 저장). USB 전원만 쓸 때는 낮게: 기본 10 (소리 거의 안 남)
static const uint8_t EE_VMAX_ADDR = 42, EE_VMAX_MAGIC = 0x5C, VMAX_DEFAULT = 10;
uint8_t vmaxPct = VMAX_DEFAULT;
// 고개 영점: 서보 뿔을 끼운 각도 때문에 90이 정면이 아닐 때 (ht 명령, EEPROM 47 표시 · 48 값+64)
// 고개 끝: 정면에서 왼쪽 headL도 · 오른쪽 headR도까지만 (hl · hr 명령, EEPROM 49 · 50). 끝에 부딪혀 서보가 버티면 '지잉' 소리 · 큰 전류 · 재시작
//   (12-11: 고개 정면이 서보 90에서 크게 벗어난 채로 춤 포즈 140/40도를 보내 한쪽이 몸에 부딪힘 → 양쪽 끝을 실물에서 따로 재서 저장)
static const uint8_t EE_HEAD_ADDR = 47, EE_HEAD_MAGIC = 0x5E, HEAD_END_DEFAULT = 35;
static const uint16_t HEAD_REST_MS = 400;   // 고개가 멈춘 뒤 이만큼 지나면 서보 힘 빼기 (가만히 버티는 소리 · 전류 없애기)
int8_t  headTrim = 0;
uint8_t headL = HEAD_END_DEFAULT, headR = HEAD_END_DEFAULT;   // 정면에서 왼쪽 · 오른쪽 끝 (도)
bool    headFree = false;   // head 명령(끝 찾기) 중: 끝 제한 없이 1도씩 천천히
uint32_t headMoved = 0;

Servo wl, wr, head;
SoftwareSerial bt(BT_RX, BT_TX);

// 대답은 마지막으로 명령을 보낸 쪽(USB 또는 블루투스)으로만. 처음 켤 때는 둘 다.
Stream *replyTo = &Serial;
class Both : public Print {
 public:
  bool all = false;
  size_t write(uint8_t c) override {
    if (all) { Serial.write(c); bt.write(c); return 1; }
    return replyTo->write(c);
  }
} out;

// ── 동작 ──

// 크루 웹 ACTIONS 배열과 같은 순서 · 같은 이름 (웹의 🕺 춤 시험이 "bounce" 글자를 찾음)
const char N0[] PROGMEM = "home", N1[] PROGMEM = "walk_fwd", N2[] PROGMEM = "walk_back", N3[] PROGMEM = "turn_left",
           N4[] PROGMEM = "turn_right", N5[] PROGMEM = "updown", N6[] PROGMEM = "swing", N7[] PROGMEM = "moonwalk_left",
           N8[] PROGMEM = "moonwalk_right", N9[] PROGMEM = "tiptoe", N10[] PROGMEM = "bounce", N11[] PROGMEM = "wave",
           N12[] PROGMEM = "twist", N13[] PROGMEM = "shuffle", N14[] PROGMEM = "pose_l", N15[] PROGMEM = "pose_r",
           N16[] PROGMEM = "kick";
const char *const ACTION_NAMES[ACT_COUNT] PROGMEM = { N0, N1, N2, N3, N4, N5, N6, N7, N8, N9, N10, N11, N12, N13, N14, N15, N16 };
void printActName(uint8_t a) { out.print((const __FlashStringHelper *)pgm_read_ptr(&ACTION_NAMES[a])); }

const char *const MODE_NAMES[M_COUNT] = { "off", "guard", "follow", "line", "react" };

uint16_t periodMs = 1000;   // 한 주기 = 2박
uint8_t  ampPct = 100;      // 세기
bool     wheelsOn = true;
Mode     mode = M_OFF;

Action   curAct = ACT_HOME;
uint32_t actStart = 0, actDuration = 0, lastTick = 0;

// 목표 → 지금 (천천히 따라감)
int16_t tgtF = 0, tgtT = 0, tgtHead = 90;   // 앞뒤 · 회전(+ 오른쪽) · 고개 각도
int16_t curL = 0, curR = 0, curHead = 90;
bool    servosOff = false;

// ── 전압 (otto_nano_walk/debug.h와 같은 방법: 내부 1.1V를 AVcc 기준으로 재서 거꾸로 계산) ──
uint8_t bootResetFlags __attribute__((section(".noinit")));
void grabResetFlags() __attribute__((naked, used, section(".init0")));
void grabResetFlags() { __asm__ __volatile__("sts bootResetFlags, r2\n"); }
static const uint8_t EE_BOOT_ADDR = 40;   // 40~41번지: 켠 횟수 (원래 펌웨어 EEPROM과 겹치지 않게 뒤쪽)
uint16_t vccNow = 0, vccMin = 0xFFFF;
uint16_t readVcc() {
  ADMUX = _BV(REFS0) | 0x0E;
  delay(2);
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC)) {}
  uint16_t r = ADC;
  return r ? (uint16_t)(1125300UL / r) : 0;
}
void sampleVcc() { vccNow = readVcc(); if (vccNow && vccNow < vccMin) vccMin = vccNow; }

// ── 서보 ──
void writeWheels(int16_t l, int16_t r) {
  if (!wheelsOn) { l = r = 0; }
  if (l == 0 && r == 0) {   // 멈출 땐 힘을 빼서 슬금슬금 가지 않게 (원래 펌웨어와 같음)
    if (wl.attached()) wl.detach();
    if (wr.attached()) wr.detach();
    return;
  }
  if (!wl.attached()) wl.attach(WHEEL_L);
  if (!wr.attached()) wr.attach(WHEEL_R);
  wl.write(wheelAngleL(l));
  wr.write(wheelAngleR(r));
}
void writeHead(int16_t a) {   // a: 90 = 정면, 클수록 왼쪽. 끝 밖은 잘라내고(끝 찾기 중 빼고), 영점을 더해서 서보로
  if (!head.attached()) head.attach(HEAD);
  if (!headFree) a = constrain(a, 90 - headR, 90 + headL);
  head.write(constrain(a + headTrim, 2, 178));
  headMoved = millis();
}
void saveHead() {   // 영점 · 끝을 EEPROM에 (47 표시 · 48 영점+64 · 49 왼쪽 끝 · 50 오른쪽 끝)
  EEPROM.update(EE_HEAD_ADDR, EE_HEAD_MAGIC); EEPROM.update(EE_HEAD_ADDR + 1, headTrim + 64);
  EEPROM.update(EE_HEAD_ADDR + 2, headL); EEPROM.update(EE_HEAD_ADDR + 3, headR);
}
static inline int16_t stepTo(int16_t cur, int16_t tgt, int16_t maxStep) {
  return cur + constrain(tgt - cur, -maxStep, maxStep);
}
// 20ms마다: 목표 앞뒤 · 회전 → 왼 · 오른 바퀴, 천천히 따라가기
void tickServos() {
  if (servosOff) return;
  int16_t tl = (long)constrain(tgtF + tgtT, -100, 100) * vmaxPct / 100, tr = (long)constrain(tgtF - tgtT, -100, 100) * vmaxPct / 100;
  int16_t nl = stepTo(curL, tl, RAMP_PER_TICK), nr = stepTo(curR, tr, RAMP_PER_TICK);
  if (nl != curL || nr != curR || ((nl || nr) && !wl.attached())) { curL = nl; curR = nr; writeWheels(curL, curR); }
  int16_t nh = stepTo(curHead, tgtHead, headFree ? 1 : HEAD_PER_TICK);
  if (nh != curHead) { curHead = nh; writeHead(curHead); }
  else if (head.attached() && millis() - headMoved > HEAD_REST_MS) head.detach();   // 멈춘 고개는 힘 빼기
}
void drive(int16_t f, int16_t t, int16_t h) {   // 세기(a) 적용
  tgtF = (long)f * ampPct / 100;
  tgtT = (long)t * ampPct / 100;
  tgtHead = 90 + (long)(h - 90) * ampPct / 100 * max(vmaxPct, (uint8_t)20) / 100;   // 고개도 상한 따라 작게 (최소 20%)
  servosOff = false; headFree = false;
}
void stopAll() { curAct = ACT_HOME; drive(0, 0, 90); }

// 사각파: 주기 w ms 동안 앞 절반 +1, 뒤 절반 -1 (앞뒤로 같은 만큼 → 제자리)
static inline int8_t sqw(uint32_t t, uint32_t w) { return (t % w) < w / 2 ? 1 : -1; }
// 사인 (-100~100)
static inline int16_t snw(uint32_t t, uint32_t w) { return (int16_t)(100.0f * sin(6.2831853f * (float)(t % w) / w)); }

// 동작마다 목표 (춤은 앞뒤 · 좌우가 같은 만큼이라 무대 밖으로 안 나감)
void actionTarget(Action a, uint32_t t) {
  uint32_t P = periodMs, beat = P / 2;
  switch (a) {
    case ACT_WALK_FWD:       drive(100, 0, 90); break;
    case ACT_WALK_BACK:      drive(-100, 0, 90); break;
    case ACT_TURN_LEFT:      drive(0, -100, 115); break;   // 제자리 돌기는 바퀴 둘이 같이 세게 → 고개는 조금만
    case ACT_TURN_RIGHT:     drive(0, 100, 65); break;
    case ACT_UPDOWN:         drive(50 * sqw(t, beat), 0, 90); break;                          // 박마다 앞 · 뒤
    case ACT_SWING:          drive(0, (int32_t)snw(t, P) * 40 / 100, 90 + (int32_t)snw(t, P) * 40 / 100); break;   // 고개 · 몸 좌우
    case ACT_MOONWALK_LEFT:  drive(45 * sqw(t, beat), -25 * sqw(t, beat), 130); break;   // 앞뒤로 미끄러지며 왼쪽 보기 (제자리)
    case ACT_MOONWALK_RIGHT: drive(45 * sqw(t, beat), 25 * sqw(t, beat), 50); break;
    case ACT_TIPTOE:         drive(35 * sqw(t, beat / 2), 0, 90); break;                       // 잔걸음
    case ACT_BOUNCE: {                                                                       // 박 앞부분에 툭 · 툭
      uint32_t ph = t % beat;
      drive(ph < beat / 4 ? 70 : ph < beat / 2 ? -70 : 0, 0, 90);
    } break;
    case ACT_WAVE:           drive(0, (int32_t)snw(t + P / 4, P) * 50 / 100, 90 + (int32_t)snw(t, P) * 45 / 100); break;
    case ACT_TWIST:          drive(0, 80 * sqw(t, beat), 90 - 35 * sqw(t, beat)); break;        // 박마다 좌우로 비틀기
    case ACT_SHUFFLE:        drive(40 * sqw(t, beat), 40 * sqw(t, beat), 90 + 25 * sqw(t, beat)); break;
    case ACT_POSE_L:         drive(0, 0, 140); break;
    case ACT_POSE_R:         drive(0, 0, 40); break;
    case ACT_KICK: {                                                                         // 앞으로 툭 차고 돌아오기
      uint32_t ph = t % P;
      drive(ph < P / 5 ? 100 : ph < 2 * P / 5 ? -100 : 0, 0, 90);
    } break;
    default: drive(0, 0, 90);
  }
}

void startAction(Action a, uint32_t ms, uint8_t times) {
  mode = M_OFF;
  curAct = a;
  actStart = millis();
  actDuration = constrain(ms, 100UL, 60000UL);
  out.print(F("> ")); printActName(a);
  out.print(F(" x")); out.print(times); out.print(F(", 주기 ")); out.print(periodMs); out.println(F("ms"));
}

void tickAction() {
  if (curAct == ACT_HOME) return;
  uint32_t t = millis() - actStart;
  if (t >= actDuration) { stopAll(); out.println(F("> 끝, 차렷")); return; }
  actionTarget(curAct, t);
}

// ── 센서 ──
uint16_t readCm() {
  digitalWrite(US_TRIG, LOW); delayMicroseconds(2);
  digitalWrite(US_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(US_TRIG, LOW);
  uint32_t us = pulseIn(US_ECHO, HIGH, 25000UL);
  return us ? us / 58 : 0;
}

uint32_t nextSense = 0, reactUntil = 0;
void tickMode() {
  if (mode == M_OFF || millis() < nextSense) return;
  nextSense = millis() + 60;
  if (mode == M_LINE) {   // 원래 펌웨어와 같은 규칙
    int l = analogRead(LINE_L), r = analogRead(LINE_R);
    if (l >= 50 && r >= 50)  drive(80, 0, 90);
    else if (l >= 50)        drive(0, -70, 120);
    else if (r >= 50)        drive(0, 70, 60);
    else                     drive(0, 0, 90);
    return;
  }
  uint16_t d = readCm();
  if (mode == M_GUARD) {
    if (d && d < 20) { drive(-60, -60, 130); nextSense = millis() + 600; }   // 막히면 뒤로 돌며 비켜 가기
    else drive(70, 0, 90);
  } else if (mode == M_FOLLOW) {
    if (!d || d > 50)  drive(0, 0, 90);
    else if (d < 12)   drive(-50, 0, 90);
    else if (d > 20)   drive(50, 0, 90);
    else               drive(0, 0, 90);
  } else if (mode == M_REACT) {
    if (millis() < reactUntil) { uint32_t t = reactUntil - millis(); drive(0, 70 * sqw(t, 500), 90 - 40 * sqw(t, 500)); }
    else if (d && d < 10) { out.println(F("> 반가워!")); reactUntil = millis() + 2000; }
    else drive(0, 0, 90);
  }
}

// ═══════════ 손으로 노래 고르기 (초음파, 블루투스 없이) ═══════════
// 초음파 앞에서 손을 N번 흔들면 N번 노래. 번호 = 크루 화면 곡 카드 순서 (songs.h ← tools/gen_wheel_songs.py)
//   흔들기 1번 = 손이 nearCm(기본 12) 안으로 들어왔다가, 가장 가까웠던 곳보다 10cm 넘게(최소 nearCm+4) 빠지는 것.
//     들어오는 선과 나가는 선을 다르게 둠 → 손이 경계에 걸쳐 있어도 들어왔다 나갔다로 떨리지 않음
//     (12-11 실험: 손을 3~5cm까지 넣고 1~1.7초 머문 뒤 20cm쯤까지만 빼는 사람도 있음 → 나가는 선을 손 위치에 맞춤)
//   초음파는 가끔 튀거나 반사가 안 옴 → 3번 잰 값의 가운데 값(중앙값)을 쓰고, 같은 판단이 2번 이어져야 바꿈
//     손이 센서에 너무 붙어도 반사가 안 옴 → 손이 있던 중의 '반사 없음'은 4번 이어질 때까지 무시
//   세는 동안은 고개를 움직이지 않음: 센서가 고개에 달려 있어서, 까딱하면 센서가 손에서 벗어났다 돌아오며
//     '손 넣었다 뺌'으로 한 번 더 셈 (12-11 실험: 3번 흔들었는데 7번으로 셈). 센 수는 #W로 웹 화면에, 보드 L 불은 손이 보일 때 켜짐
//   마지막으로 흔들고 2.5초 동안 손이 없으면 확정 → 고른 번호만큼 고개 까딱 → "#SONG <번호> <key>"
//     크루 화면(USB · 블루투스)이 듣고 있으면 화면이 그 곡 카드를 눌러 음악 + 춤 지휘 (bpm · dn을 보내옴)
//     1초 안에 화면 명령이 없으면 혼자: 고개로 4박 세고 songs.h 안무로 춤 (음악은 폰 등에서 같이 틀기)
//   춤추는 동안 손을 센서 바로 앞(10cm 안)에 1초쯤 대고 있으면 멈춤 ("#STOP" → 화면도 멈춤)
//   센 뒤에 손을 3초 넘게 대고 있으면 센 것 취소 (고개 크게 두 번)
static const uint8_t  EE_SONG_ADDR = 44, EE_SONG_MAGIC = 0x5D;   // 44 표시 · 45 켬/끔 · 46 가까이 cm
static const uint16_t SONG_SENSE_MS = 60;       // 초음파 재는 간격 (앞 소리의 메아리가 사라지게 60ms 이상)
static const uint16_t SONG_CONFIRM_MS = 2500;   // 마지막 흔들기 뒤 이만큼 손이 없으면 확정 (흔들기 사이 1.7초 쉬는 사람도 있음)
static const uint16_t SONG_CANCEL_MS = 3000;    // 이보다 오래 대고 있던 손은 흔들기가 아님 (센 것도 취소)
static const uint16_t SONG_HOST_WAIT_MS = 1000; // 확정 뒤 화면 명령을 기다리는 시간
static const uint32_t SONG_SOLO_MS = 200000UL;  // 혼자 춤 길이 (크루 화면 기본 200초와 같음)
static const uint8_t  LEAVE_CM = 10;            // 가장 가까웠던 곳보다 이만큼 빠지면 '손 뺌'
static const uint8_t  STOP_CM = 10, STOP_SCORE = 16;   // 10cm 안이면 +1, 아니면 -1 → 16(약 1초)이 되면 멈춤

bool     songOn = true, handLog = false;
uint8_t  nearCm = 12;
SongSt   ss = SS_LISTEN;
uint8_t  waves = 0, nearRun = 0, farRun = 0, stopScore = 0, zeroRun = 0;
bool     handNear = false;
uint16_t nearMin = 0;               // 손이 들어와 있는 동안 가장 가까웠던 거리
uint16_t usBuf[3] = { 999, 999, 999 };
uint8_t  usPos = 0;
uint32_t nextSong = 0, quietUntil = 0, nearSince = 0, lastWave = 0, stateUntil = 0, hostLast = 0;
SongInfo cur;                       // 고른 노래 (songs.h에서 복사)
uint16_t stepI = 0;
uint32_t stepEnd = 0, soloEnd = 0;

// ── 고개 신호: 정면(90) ↔ 오른쪽으로 deg만큼, n번 ──
uint8_t  nodLeft = 0, nodDeg = 15;
bool     nodOut = false;
uint16_t nodHalf = 120;
uint32_t nodNext = 0;
void headNod(uint8_t n, uint8_t deg, uint16_t halfMs) { nodLeft = n; nodDeg = deg; nodHalf = halfMs; nodOut = false; nodNext = millis(); }
void tickNod() {
  if (!nodLeft || millis() < nodNext) return;
  nodOut = !nodOut;
  tgtF = tgtT = 0; tgtHead = nodOut ? 90 - nodDeg : 90; servosOff = false; headFree = false;   // 세기 · 속도 상한과 상관없이 고개만
  nodNext = millis() + nodHalf;
  if (!nodOut) nodLeft--;
}
bool headBusy() { return nodLeft || millis() < nodNext + 120; }   // 돌아온 뒤 0.12초는 흔들림이 남음

// ── 손 판단 ──
uint16_t usMedian() { uint16_t a = usBuf[0], b = usBuf[1], c = usBuf[2]; return max(min(a, b), min(max(a, b), c)); }
uint16_t handCm() {   // 3번 잰 값의 가운데 값. 반사 없음 = 아주 멂(999)
  uint16_t d = readCm();
  if (d) zeroRun = 0;
  else if (handNear && ++zeroRun < 4) return usMedian();   // 손이 센서에 붙어서 반사가 안 온 것일 수 있음
  usBuf[usPos] = d ? d : 999; usPos = (usPos + 1) % 3;
  return usMedian();
}
void handForget() { usBuf[0] = usBuf[1] = usBuf[2] = 999; nearRun = farRun = zeroRun = 0; }
uint16_t leaveCm() { return max((uint16_t)(nearCm + 4), (uint16_t)(nearMin + LEAVE_CM)); }
uint8_t handStep(uint16_t f, uint32_t now) {   // 0 그대로 · 1 손이 들어옴 · 2 손이 나감
  if (!handNear) {
    nearRun = f <= nearCm ? nearRun + 1 : 0;
    if (nearRun >= 2) { handNear = true; nearSince = now; nearMin = f; farRun = 0; return 1; }
  } else {
    if (f < nearMin) nearMin = f;
    farRun = f >= leaveCm() ? farRun + 1 : 0;
    if (farRun >= 2) { handNear = false; nearRun = 0; zeroRun = 0; return 2; }
  }
  return 0;
}

void songTell(const __FlashStringHelper *tag, int v) {   // 크루 화면 · 디버그 화면용 줄은 USB · 블루투스 둘 다로
  out.all = true; out.print(tag); out.println(v); out.all = false;
}
void songState(SongSt s) { ss = s; songTell(F("#S "), s); }   // #S 0 듣는 중 · 1 화면 기다림 · 2 화면 지휘 · 3 4박 세기 · 4 혼자 춤

void songShow() {
  out.print(F("> 손 노래 ")); out.print(songOn ? F("켬") : F("끔"));
  out.print(F(", 손을 ")); out.print(nearCm); out.print(F("cm 안에 넣었다 ")); out.print(LEAVE_CM); out.print(F("cm 넘게 빼면 1번"));
  out.print(F(", 노래 ")); out.print(SONG_COUNT); out.print(F("곡, 지금 "));
  switch (ss) {
    case SS_LISTEN:   out.println(F("듣는 중")); break;
    case SS_WAITHOST: out.println(F("화면 기다림")); break;
    case SS_HOST:     out.println(F("화면이 지휘")); break;
    case SS_COUNTIN:  out.println(F("4박 세는 중")); break;
    default:          out.println(F("혼자 춤")); break;
  }
}

void songList() {
  for (uint8_t i = 0; i < SONG_COUNT; i++) {
    SongInfo s; memcpy_P(&s, &SONG_LIST[i], sizeof s);
    out.print(i + 1); out.print(F(". ")); out.print((const __FlashStringHelper *)s.name);
    out.print(F(" (")); out.print((const __FlashStringHelper *)s.key); out.print(F(") ")); out.print(s.bpm10 / 10); out.println(F(" BPM"));
  }
}

uint16_t songBeatMs() { return 600000UL / cur.bpm10; }

// 노래 확정: 번호만큼 고개 까딱 + 화면에 알리고 기다림 (화면이 받으면 까딱은 거기서 그침)
void songPick(uint8_t i) {
  memcpy_P(&cur, &SONG_LIST[i], sizeof cur);
  waves = 0; stopScore = 0; nodLeft = 0;
  headNod(i + 1, 20, 160);
  out.all = true;
  out.print(F("#SONG ")); out.print(i + 1); out.print(' '); out.println((const __FlashStringHelper *)cur.key);
  out.print(F("> ")); out.print(i + 1); out.print(F("번 노래 ")); out.print((const __FlashStringHelper *)cur.name);
  out.print(' '); out.print(cur.bpm10 / 10); out.println(F(" BPM (화면이 안 받으면 1초 뒤 혼자 춤)"));
  out.all = false;
  songState(SS_WAITHOST); stateUntil = millis() + max((uint32_t)SONG_HOST_WAIT_MS, (uint32_t)(i + 1) * 320UL + 300UL);   // 까딱이 끝난 뒤
}

void soloStep(uint32_t t0) {   // 안무 한 칸 시작 (끝나는 시각은 박으로 계산 → 밀리지 않음)
  SongStep s; memcpy_P(&s, &SONG_STEPS[cur.first + stepI % cur.count], sizeof s);
  uint32_t dur = (uint32_t)s.beats * 600000UL / cur.bpm10;
  ampPct = s.amp; curAct = (Action)s.act; actStart = t0; actDuration = dur + 500;
  stepEnd = t0 + dur;
}

// 노래 끝 · 멈춤 → 다시 듣기
void songBack(const __FlashStringHelper *msg, bool tellHost) {
  if (tellHost) { out.all = true; out.println(F("#STOP")); out.all = false; }
  if (ss == SS_HOST || ss == SS_COUNTIN || ss == SS_SOLO) { stopAll(); ampPct = 100; }
  songState(SS_LISTEN); waves = 0; nodLeft = 0; stopScore = 0;
  quietUntil = millis() + 2000;
  handNear = true; nearSince = 0; nearMin = 0;   // 손을 대서 멈췄으면, 손을 뗄 때 흔들기로 세지 않게
  if (msg) out.println(msg);
}

// 받은 명령이 손 노래에 주는 영향: 화면이 춤을 맡거나(bpm · dn …) 멈추거나(x · h)
// 움직이는 명령만 영향을 줌. 보기만 하는 명령(show · dbg · song · ht …)은 손 세기를 방해하지 않음 (디버그 화면이 자주 물어봄)
void songSawCmd(const char *c) {
  uint32_t now = millis();
  if (!strcmp(c, "x") || !strcmp(c, "h") || !strcmp(c, "off") || !strcmp(c, "mode")) {
    quietUntil = now + 2000; waves = 0;
    if (ss != SS_LISTEN) songBack(nullptr, false);
    return;
  }
  if (!strcmp(c, "head") || !strcmp(c, "wheels")) { quietUntil = now + 1500; waves = 0; return; }   // 고개가 움직이면 센서도 움직임
  static const char *const DRIVE[] = { "bpm", "dn", "a", "w", "b", "l", "r", "u", "s", "m", "k", "p" };
  for (uint8_t i = 0; i < sizeof DRIVE / sizeof DRIVE[0]; i++) if (!strcmp(c, DRIVE[i])) {
    quietUntil = now + 2000; waves = 0;   // 화면 · 시리얼로 조종하는 동안은 손을 세지 않음
    if (ss == SS_WAITHOST || ss == SS_COUNTIN || ss == SS_SOLO) { songState(SS_HOST); nodLeft = 0; out.println(F("> 화면이 지휘해요")); }
    hostLast = now;
    return;
  }
}

void tickSong() {
  uint32_t now = millis();
  tickNod();
  if (ss == SS_WAITHOST && now >= stateUntil) {   // 화면 대답 없음 → 혼자: 고개로 4박 세기
    periodMs = constrain(1200000UL / ((uint32_t)cur.bpm10 * cur.danceX), 400UL, 3000UL);
    headNod(4, 20, songBeatMs() / 2);
    songState(SS_COUNTIN); stateUntil = now + 4UL * songBeatMs();
    out.println(F("> 혼자 춤: 고개로 4박 세고 시작"));
  }
  if (ss == SS_COUNTIN && now >= stateUntil) { songState(SS_SOLO); stepI = 0; nodLeft = 0; soloEnd = stateUntil + SONG_SOLO_MS; soloStep(stateUntil); }
  if (ss == SS_SOLO) {
    if (now >= soloEnd) { songBack(F("> 노래 끝"), true); return; }
    while (now >= stepEnd) { stepI++; soloStep(stepEnd); }
  }
  if (ss == SS_HOST && curAct == ACT_HOME && now - hostLast > 6000) songBack(F("> 화면 지휘 끝"), false);

  if (now < nextSong) return;
  nextSong = now + SONG_SENSE_MS;
  if (!songOn) return;

  if (ss == SS_LISTEN) {
    if (mode != M_OFF || curAct != ACT_HOME || now < quietUntil) { digitalWrite(LED_BUILTIN, LOW); return; }
    if (headBusy()) { handForget(); return; }
    uint16_t f = handCm();
    now = millis();   // 초음파를 재는 동안(최대 25ms) 시간이 흘렀으니 다시 읽음 → 아래 시간 빼기가 거꾸로 되지 않게
    uint8_t ev = handStep(f, now);
    digitalWrite(LED_BUILTIN, handNear);
    if (handLog) {   // #U <거리cm> <손 있음 1/0> <센 수> <들어오는 선cm> <나가는 선cm>
      out.print(F("#U ")); out.print(f); out.print(' '); out.print(handNear ? 1 : 0); out.print(' '); out.print(waves);
      out.print(' '); out.print(nearCm); out.print(' '); out.println(handNear ? leaveCm() : nearCm + 4);
    }
    if (ev == 2 && nearSince && now - nearSince < SONG_CANCEL_MS) {   // 흔들기 한 번 (고개는 가만히)
      if (waves < SONG_COUNT) waves++;
      lastWave = now;
      songTell(F("#W "), waves);
    }
    if (handNear && waves && now - nearSince > SONG_CANCEL_MS) {   // 센 뒤 손을 오래 댐 → 취소 (손이 아직 있으니 고개는 가만히)
      waves = 0; nearSince = 0;
      songTell(F("#W "), 0);
      out.println(F("> 센 것 취소"));
    }
    if (!handNear && waves && now - lastWave > SONG_CONFIRM_MS) songPick(waves - 1);
    return;
  }
  if (ss == SS_WAITHOST) return;
  // 춤 · 4박 세기 · 화면 지휘 중: 손을 바로 앞에 대고 있으면 멈춤
  uint16_t f = handCm();
  if (f <= STOP_CM) { if (stopScore < STOP_SCORE) stopScore++; } else if (stopScore) stopScore--;
  digitalWrite(LED_BUILTIN, f <= STOP_CM);
  if (handLog) {   // 춤추는 동안: 센 수 자리에 멈춤 점수(0~16), 선은 멈춤 거리
    out.print(F("#U ")); out.print(f); out.print(' '); out.print(f <= STOP_CM ? 1 : 0); out.print(' '); out.print(stopScore);
    out.print(' '); out.print(STOP_CM); out.print(' '); out.println(STOP_CM);
  }
  if (stopScore >= STOP_SCORE) songBack(F("> 손을 대서 멈춤"), true);
}

// ── 명령 ──
void show() {
  out.print(F("주기 ")); out.print(periodMs); out.print(F("ms, 세기 ")); out.print(ampPct);
  out.print(F("%, 모드 ")); out.print(MODE_NAMES[mode]); out.print(F(", 바퀴 ")); out.print(wheelsOn ? F("켬") : F("끔")); out.print(F(", 최고 속도 ")); out.print(vmaxPct); out.print(F("%, 손 노래 ")); out.println(songOn ? F("켬") : F("끔"));
}

void handle(char *line) {
  char *cmd = strtok(line, " ");
  if (!cmd) return;
  char *a1 = strtok(nullptr, " "), *a2 = strtok(nullptr, " ");
  uint8_t n = a1 ? constrain(atoi(a1), 1, 20) : 4;
  songSawCmd(cmd);

  // ── 손으로 노래 고르기 ──
  if (!strcmp(cmd, "song")) {
    if (!a1) { songShow(); return; }
    if (!strcmp(a1, "on") || !strcmp(a1, "off")) {
      songOn = !strcmp(a1, "on");
      EEPROM.update(EE_SONG_ADDR, EE_SONG_MAGIC); EEPROM.update(EE_SONG_ADDR + 1, songOn); EEPROM.update(EE_SONG_ADDR + 2, nearCm);
      if (!songOn && ss != SS_LISTEN) songBack(nullptr, true);
      songShow(); return;
    }
    if (!strcmp(a1, "stop")) { songBack(F("> 노래 멈춤"), true); return; }
    int k = atoi(a1);
    if (k >= 1 && k <= SONG_COUNT) { if (ss != SS_LISTEN) songBack(nullptr, false); mode = M_OFF; stopAll(); songPick(k - 1); return; }
    out.print(F("? song | song on|off | song stop | song <1~")); out.print(SONG_COUNT); out.println('>'); return;
  }
  if (!strcmp(cmd, "songs")) { songList(); return; }
  if (!strcmp(cmd, "ht")) {   // ht <-60~60>  고개 영점 (+ 쪽 = 왼쪽으로), EEPROM 저장
    if (a1) {
      headTrim = constrain(atoi(a1), -60, 60);
      saveHead();
      writeHead(curHead);
    }
    out.print(F("> 고개 영점 ")); out.println(headTrim); return;
  }
  if (!strcmp(cmd, "hl") || !strcmp(cmd, "hr") || !strcmp(cmd, "hs")) {   // 고개 끝: hl 왼쪽 · hr 오른쪽 · hs 양쪽 (정면에서 5~85도), EEPROM 저장
    if (a1) {
      uint8_t v = constrain(atoi(a1), 5, 85);
      if (cmd[1] != 'r') headL = v;
      if (cmd[1] != 'l') headR = v;
      saveHead();
    }
    out.print(F("> 고개 끝 왼쪽 ")); out.print(headL); out.print(F(" 오른쪽 ")); out.println(headR); return;
  }
  if (!strcmp(cmd, "head") && a1) {   // head <0~180>  고개를 그 각도로 (확인용, 90 = 정면)
    tgtHead = constrain(atoi(a1), 0, 180); servosOff = false; headFree = true;
    out.print(F("> 고개 ")); out.println(tgtHead); return;
  }
  if (!strcmp(cmd, "hand") && a1) { handLog = !strcmp(a1, "on"); out.println(handLog ? F("> 초음파 값 보기: #U <거리cm> <손 있음 1/0>") : F("> 초음파 값 끔")); return; }
  if (!strcmp(cmd, "near")) {
    if (a1) {
      nearCm = constrain(atoi(a1), 5, 40);
      EEPROM.update(EE_SONG_ADDR, EE_SONG_MAGIC); EEPROM.update(EE_SONG_ADDR + 1, songOn); EEPROM.update(EE_SONG_ADDR + 2, nearCm);
    }
    songShow(); return;
  }

  // 크루 웹이 늘 보내지만 바퀴 오또엔 없는 것: 조용히 무시 (대답이 많으면 9600bps가 막힘)
  if (!strcmp(cmd, "e") || !strcmp(cmd, "n") || !strcmp(cmd, "z") || !strcmp(cmd, "mute") || !strcmp(cmd, "unmute") ||
      !strcmp(cmd, "eco") || !strcmp(cmd, "watch")) return;

  if (!strcmp(cmd, "x") || !strcmp(cmd, "h")) { mode = M_OFF; stopAll(); out.println(F("> 차렷")); return; }
  if (!strcmp(cmd, "off")) {
    mode = M_OFF; curAct = ACT_HOME; tgtF = tgtT = 0; curL = curR = 0; servosOff = true;
    wl.detach(); wr.detach(); head.detach(); out.println(F("> 서보 힘 뺌")); return;
  }
  if (!strcmp(cmd, "dn") && a1) {   // dn <동작 번호> <ms>: 차렷 없이 다음 동작
    int ai = atoi(a1);
    if (ai <= ACT_HOME || ai >= ACT_COUNT) return;
    startAction((Action)ai, a2 ? (uint32_t)atol(a2) : periodMs, 1);
    return;
  }
  if (!strcmp(cmd, "bpm") && a1) {
    periodMs = constrain(120000L / max(atoi(a1), 1), 400L, 3000L);
    out.print(F("> BPM ")); out.print(a1); out.print(F(", 주기 ")); out.print(periodMs); out.println(F("ms")); return;
  }
  if (!strcmp(cmd, "p") && a1) { periodMs = constrain(atoi(a1), 400, 3000); show(); return; }
  if (!strcmp(cmd, "a") && a1) { ampPct = constrain(atoi(a1), 0, 100); return; }   // 크루가 동작마다 보냄 → 대답 없음
  if (!strcmp(cmd, "show")) { show(); return; }
  if (!strcmp(cmd, "v") && a1) {   // v <10~100>  바퀴 최고 속도 상한 (EEPROM 저장)
    vmaxPct = constrain(atoi(a1), 10, 100); EEPROM.update(EE_VMAX_ADDR, EE_VMAX_MAGIC); EEPROM.update(EE_VMAX_ADDR + 1, vmaxPct);
    show(); return;
  }
  if (!strcmp(cmd, "safe")) { out.println(F("> 안전: 바퀴 오또는 늘 천천히 출발")); return; }
  if (!strcmp(cmd, "dbg")) {
    sampleVcc();
    out.print(F("> 디버그 기록 끔, 지금 전압 ")); out.print(vccNow); out.print(F("mV, 최저 ")); out.print(vccMin); out.println(F("mV"));
    return;
  }
  if (!strcmp(cmd, "i")) {
    out.println(F("> otto_wheel_crew: 바퀴 D9(왼) D10(오른) · 고개 D11 · 초음파 D7/D8 · 바닥 A0/A1 · BT D2/D12"));
    return;
  }
  if (!strcmp(cmd, "wheels") && a1) {
    wheelsOn = strcmp(a1, "off") != 0;
    if (!wheelsOn) { curL = curR = 0; writeWheels(0, 0); }
    out.println(wheelsOn ? F("> 바퀴 켬") : F("> 바퀴 끔, 고개만 움직여요")); return;
  }
  if (!strcmp(cmd, "mode") && a1) {
    for (uint8_t i = 0; i < M_COUNT; i++) if (!strcmp(a1, MODE_NAMES[i])) {
      stopAll(); mode = (Mode)i; out.print(F("> 센서 모드 ")); out.println(MODE_NAMES[i]); return;
    }
    out.println(F("? mode off | guard | follow | line | react")); return;
  }
  if (!strcmp(cmd, "dist")) {
    uint16_t d = readCm();
    out.print(F("거리 ")); out.print(d); out.print(F("cm, 바닥 왼 ")); out.print(analogRead(LINE_L));
    out.print(F(" / 오른 ")); out.println(analogRead(LINE_R)); return;
  }
  uint32_t dur = (uint32_t)n * periodMs;
  if      (!strcmp(cmd, "w")) startAction(ACT_WALK_FWD, dur, n);
  else if (!strcmp(cmd, "b")) startAction(ACT_WALK_BACK, dur, n);
  else if (!strcmp(cmd, "l")) startAction(ACT_TURN_LEFT, dur, n);
  else if (!strcmp(cmd, "r")) startAction(ACT_TURN_RIGHT, dur, n);
  else if (!strcmp(cmd, "u")) startAction(ACT_UPDOWN, dur, n);
  else if (!strcmp(cmd, "s")) startAction(ACT_SWING, dur, n);
  else if (!strcmp(cmd, "m")) startAction(ACT_MOONWALK_LEFT, dur, n);
  else if (!strcmp(cmd, "k")) startAction(ACT_TIPTOE, dur, n);
  else out.println(F("? 명령: w b l r u s m k x off dn bpm p a show mode dist wheels v dbg i / song songs near hand"));
}

// USB · 블루투스 각각 한 줄씩 모으기
char bufU[48], bufB[48];
uint8_t lenU = 0, lenB = 0;
void readPort(Stream &s, char *buf, uint8_t &len) {
  while (s.available()) {
    char c = s.read();
    if (c == '\n' || c == '\r') {
      if (len) { buf[len] = 0; replyTo = &s; handle(buf); len = 0; }
    } else if (len < 47) buf[len++] = c;
  }
}

void setup() {
  Serial.begin(9600);
  bt.begin(9600);
  pinMode(US_TRIG, OUTPUT); pinMode(US_ECHO, INPUT);
  pinMode(LINE_L, INPUT); pinMode(LINE_R, INPUT);
  writeHead(90);

  uint16_t boots = EEPROM.read(EE_BOOT_ADDR) | (EEPROM.read(EE_BOOT_ADDR + 1) << 8);
  if (boots == 0xFFFF) boots = 0;
  boots++;
  EEPROM.update(EE_BOOT_ADDR, boots & 0xFF); EEPROM.update(EE_BOOT_ADDR + 1, boots >> 8);
  uint8_t rst = bootResetFlags | MCUSR; MCUSR = 0;
  readVcc(); sampleVcc();
  if (EEPROM.read(EE_VMAX_ADDR) == EE_VMAX_MAGIC) vmaxPct = constrain(EEPROM.read(EE_VMAX_ADDR + 1), 10, 100);
  if (EEPROM.read(EE_SONG_ADDR) == EE_SONG_MAGIC) { songOn = EEPROM.read(EE_SONG_ADDR + 1) != 0; nearCm = constrain(EEPROM.read(EE_SONG_ADDR + 2), 5, 40); }
  if (EEPROM.read(EE_HEAD_ADDR) == EE_HEAD_MAGIC) {
    headTrim = constrain((int)EEPROM.read(EE_HEAD_ADDR + 1) - 64, -60, 60);
    uint8_t l = EEPROM.read(EE_HEAD_ADDR + 2), r = EEPROM.read(EE_HEAD_ADDR + 3);
    if (l >= 5 && l <= 85) headL = l;
    headR = (r >= 5 && r <= 85) ? r : headL;   // 예전 펌웨어(hs 하나)에서 올라오면 양쪽 같게
    writeHead(90);
  }
  pinMode(LED_BUILTIN, OUTPUT);
  quietUntil = millis() + 1500;   // 켜자마자 고개가 자리 잡는 동안은 손을 세지 않음

  out.all = true;
  out.println(F("otto_wheel_crew 준비 (바퀴 오또). 크루 명령(w b l r x dn bpm mode ...)을 받아요"));
  out.print(F("#B boot=")); out.print(boots); out.print(F(" rst=")); out.print(rst, HEX); out.print(F(" vcc=")); out.println(vccNow);
  if (songOn) { out.print(F("> 손 노래 켬: 초음파 앞에서 손을 N번 흔들면 N번 노래 (1~")); out.print(SONG_COUNT); out.println(F("), song off로 끔")); }
  out.all = false;
}

void loop() {
  readPort(Serial, bufU, lenU);
  readPort(bt, bufB, lenB);
  uint32_t now = millis();
  if (now - lastTick >= 20) {   // 50Hz
    lastTick = now;
    tickSong();     // 손 노래: 혼자 춤의 다음 칸을 먼저 정해야 tickAction이 '끝'으로 보지 않음
    tickAction();
    tickMode();
    tickServos();
  }
}
