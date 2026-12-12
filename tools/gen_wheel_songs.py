"""gen_wheel_songs.py — 크루 화면 곡 목록(web/otto-music.js의 CATALOG)을 바퀴 오또 펌웨어용 표로 바꾼다.

    python tools/gen_wheel_songs.py

→ firmware/otto_wheel_crew/songs.h 를 새로 쓴다.
곡 순서 = 크루 화면 곡 카드 순서 (1번 = 첫 카드). 바퀴 오또는 손을 N번 흔들면 N번 곡을 고른다.
CATALOG에 곡을 더하거나 안무(pat)를 바꾸면 이 스크립트를 다시 돌리고 펌웨어를 다시 올린다.
"""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SRC = ROOT / "web" / "otto-music.js"
OUT = ROOT / "firmware" / "otto_wheel_crew" / "songs.h"

# 펌웨어 types.h의 Action 순서와 같아야 한다 (크루 웹 ACTIONS와도 같음)
ACTIONS = ["home", "walk_fwd", "walk_back", "turn_left", "turn_right", "updown", "swing",
           "moonwalk_left", "moonwalk_right", "tiptoe", "bounce", "wave", "twist", "shuffle",
           "pose_l", "pose_r", "kick"]
ALIAS = {"spin_l": "turn_left", "spin_r": "turn_right"}   # 크루 웹 realAct()와 같음


def parse_catalog(js: str):
    start = js.index("export const CATALOG=[")
    end = js.index("\n];", start)
    body = js[start:end]
    chunks = re.split(r"\n\s*\{key:", body)[1:]
    songs = []
    for ch in chunks:
        ch = "{key:" + ch
        key = re.search(r"key:'([^']+)'", ch).group(1)
        name = re.search(r"name:'([^']+)'", ch).group(1)
        bpm = float(re.search(r"bpm:([\d.]+)", ch).group(1))
        dx = re.search(r"danceX:(\d+)", ch)
        pat_m = re.search(r"pat:\[(.*?)\]\]", ch, re.S)
        if not pat_m:
            sys.exit(f"{key}: pat(안무)를 못 찾았어요")
        steps = []
        for act, beats, amp in re.findall(r"\['(\w+)',\s*(\d+)(?:,\s*(\d+))?\]", pat_m.group(1) + "]"):
            act = ALIAS.get(act, act)
            if act not in ACTIONS:
                sys.exit(f"{key}: 펌웨어에 없는 동작 '{act}'")
            steps.append((ACTIONS.index(act), int(beats), int(amp) if amp else 100))
        songs.append({"key": key, "name": name, "bpm": bpm, "dx": int(dx.group(1)) if dx else 1, "steps": steps})
    return songs


def c_str(s: str) -> str:
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"'


def main():
    songs = parse_catalog(SRC.read_text(encoding="utf-8"))
    if not songs:
        sys.exit("CATALOG에서 곡을 못 찾았어요")
    lines = [
        "// songs.h — 자동 생성 파일. 고치지 말고 `python tools/gen_wheel_songs.py`를 다시 돌린다.",
        "// 원본: web/otto-music.js의 CATALOG (크루 화면 곡 카드 순서 = 번호). spin_l/spin_r은 제자리 돌기로.",
        "#pragma once",
        "#include <Arduino.h>",
        "",
        "struct SongStep { uint8_t act, beats, amp; };   // 동작 번호(types.h Action), 박 수, 세기 %",
        "struct SongInfo { const char *key; const char *name; uint16_t bpm10; uint8_t danceX; uint16_t first; uint8_t count; };",
        "",
        "const SongStep SONG_STEPS[] PROGMEM = {",
    ]
    first = 0
    for s in songs:
        body = ", ".join(f"{{{a},{b},{p}}}" for a, b, p in s["steps"])
        lines.append(f"  /* {s['key']} */ {body},")
        s["first"] = first
        first += len(s["steps"])
    lines.append("};")
    lines.append("")
    for i, s in enumerate(songs):
        lines.append(f"const char SONG_K{i}[] PROGMEM = {c_str(s['key'])}; const char SONG_N{i}[] PROGMEM = {c_str(s['name'])};")
    lines.append("")
    lines.append("const SongInfo SONG_LIST[] PROGMEM = {")
    for i, s in enumerate(songs):
        lines.append(f"  {{SONG_K{i}, SONG_N{i}, {round(s['bpm'] * 10)}, {s['dx']}, {s['first']}, {len(s['steps'])}}},   // {i + 1}번 {s['name']} {s['bpm']:g} BPM")
    lines.append("};")
    lines.append(f"const uint8_t SONG_COUNT = {len(songs)};")
    lines.append("")
    with open(OUT, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines))
    print(f"{OUT.relative_to(ROOT)}: {len(songs)}곡, 동작 {first}개")
    for i, s in enumerate(songs):
        print(f"  {i + 1:2}번 {s['name']} ({s['key']}) {s['bpm']:g} BPM, 동작 {len(s['steps'])}개")


if __name__ == "__main__":
    main()
