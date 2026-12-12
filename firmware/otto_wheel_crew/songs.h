// songs.h — 자동 생성 파일. 고치지 말고 `python tools/gen_wheel_songs.py`를 다시 돌린다.
// 원본: web/otto-music.js의 CATALOG (크루 화면 곡 카드 순서 = 번호). spin_l/spin_r은 제자리 돌기로.
#pragma once
#include <Arduino.h>

struct SongStep { uint8_t act, beats, amp; };   // 동작 번호(types.h Action), 박 수, 세기 %
struct SongInfo { const char *key; const char *name; uint16_t bpm10; uint8_t danceX; uint16_t first; uint8_t count; };

const SongStep SONG_STEPS[] PROGMEM = {
  /* redred */ {10,8,65}, {13,8,80}, {12,4,90}, {14,2,100}, {15,2,100}, {16,4,100}, {13,4,100}, {12,4,100}, {15,2,100}, {14,2,100}, {3,8,100}, {5,8,80}, {11,4,75}, {7,4,85}, {16,4,100}, {12,4,100}, {14,2,100}, {15,2,100},
  /* neon */ {9,4,65}, {11,4,80}, {10,4,90}, {14,1,100}, {15,1,100}, {3,4,100}, {16,2,100}, {10,4,100}, {12,2,95}, {15,1,100}, {14,1,100}, {6,4,85}, {7,2,85}, {8,2,85}, {4,4,100}, {10,2,100}, {14,1,100}, {15,1,100},
  /* love */ {9,8,70}, {12,8,90}, {6,4,85}, {14,2,100}, {15,2,100}, {11,8,80}, {12,4,100}, {9,4,90}, {3,8,100}, {15,2,100}, {14,2,100}, {12,8,100}, {6,4,90}, {9,4,85}, {14,2,100}, {15,2,100},
  /* bad */ {10,4,95}, {12,4,100}, {14,1,100}, {15,1,100}, {10,2,100}, {13,8,95}, {5,4,90}, {3,8,100}, {10,4,100}, {15,1,100}, {14,1,100}, {12,2,100}, {6,4,90}, {13,4,100}, {16,4,85}, {10,4,100}, {14,2,100}, {15,2,100},
  /* apt */ {5,8,100}, {10,8,100}, {3,4,100}, {16,4,100}, {13,8,100}, {14,2,100}, {15,2,100}, {5,4,100}, {4,4,100}, {16,4,100}, {15,2,100}, {14,2,100},
  /* supershy */ {9,8,100}, {10,8,100}, {3,4,100}, {16,4,100}, {9,4,100}, {6,8,100}, {14,2,100}, {15,2,100}, {4,4,100}, {16,4,100}, {10,4,100},
  /* hypeboy */ {10,8,100}, {9,4,100}, {16,4,100}, {6,8,100}, {14,2,100}, {15,2,100}, {3,4,100}, {10,4,100}, {9,4,100}, {16,4,100}, {15,2,100}, {14,2,100},
  /* lovedive */ {11,8,100}, {14,2,100}, {15,2,100}, {9,8,100}, {3,4,100}, {6,8,100}, {16,4,100}, {11,4,100}, {4,4,100}, {15,2,100}, {14,2,100},
  /* dynamite */ {10,8,100}, {6,8,100}, {3,4,100}, {14,2,100}, {15,2,100}, {11,8,100}, {16,4,100}, {10,4,100}, {7,4,100}, {4,4,100}, {15,2,100}, {14,2,100},
  /* butter */ {6,8,100}, {7,4,100}, {8,4,100}, {11,8,100}, {3,4,100}, {14,2,100}, {15,2,100}, {12,4,100}, {16,4,100}, {6,4,100}, {15,2,100}, {14,2,100},
  /* ddudu */ {12,8,100}, {14,2,100}, {15,2,100}, {16,4,100}, {13,8,100}, {3,4,100}, {5,4,100}, {12,4,100}, {16,4,100}, {4,4,100}, {14,2,100}, {15,2,100},
};

const char SONG_K0[] PROGMEM = "redred"; const char SONG_N0[] PROGMEM = "REDRED";
const char SONG_K1[] PROGMEM = "neon"; const char SONG_N1[] PROGMEM = "NEON";
const char SONG_K2[] PROGMEM = "love"; const char SONG_N2[] PROGMEM = "연애의 조건";
const char SONG_K3[] PROGMEM = "bad"; const char SONG_N3[] PROGMEM = "BAD";
const char SONG_K4[] PROGMEM = "apt"; const char SONG_N4[] PROGMEM = "APT.";
const char SONG_K5[] PROGMEM = "supershy"; const char SONG_N5[] PROGMEM = "Super Shy";
const char SONG_K6[] PROGMEM = "hypeboy"; const char SONG_N6[] PROGMEM = "Hype Boy";
const char SONG_K7[] PROGMEM = "lovedive"; const char SONG_N7[] PROGMEM = "LOVE DIVE";
const char SONG_K8[] PROGMEM = "dynamite"; const char SONG_N8[] PROGMEM = "Dynamite";
const char SONG_K9[] PROGMEM = "butter"; const char SONG_N9[] PROGMEM = "Butter";
const char SONG_K10[] PROGMEM = "ddudu"; const char SONG_N10[] PROGMEM = "뚜두뚜두";

const SongInfo SONG_LIST[] PROGMEM = {
  {SONG_K0, SONG_N0, 1210, 1, 0, 18},   // 1번 REDRED 121 BPM
  {SONG_K1, SONG_N1, 867, 2, 18, 18},   // 2번 NEON 86.7 BPM
  {SONG_K2, SONG_N2, 1230, 1, 36, 16},   // 3번 연애의 조건 123 BPM
  {SONG_K3, SONG_N3, 1240, 1, 52, 18},   // 4번 BAD 124 BPM
  {SONG_K4, SONG_N4, 1490, 1, 70, 12},   // 5번 APT. 149 BPM
  {SONG_K5, SONG_N5, 1500, 1, 82, 11},   // 6번 Super Shy 150 BPM
  {SONG_K6, SONG_N6, 1000, 1, 93, 12},   // 7번 Hype Boy 100 BPM
  {SONG_K7, SONG_N7, 1180, 1, 105, 11},   // 8번 LOVE DIVE 118 BPM
  {SONG_K8, SONG_N8, 1140, 1, 116, 12},   // 9번 Dynamite 114 BPM
  {SONG_K9, SONG_N9, 1100, 1, 128, 12},   // 10번 Butter 110 BPM
  {SONG_K10, SONG_N10, 1400, 1, 140, 12},   // 11번 뚜두뚜두 140 BPM
};
const uint8_t SONG_COUNT = 11;
