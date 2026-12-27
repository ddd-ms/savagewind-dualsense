# Savage Wind DualSense Immersion Engine (`savagewind-dualsense`)

[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)
[![Target: Savage Wind Recomp](https://img.shields.io/badge/Savage%20Wind%20Recomp-BotW%201.9.0-2ea44f)](https://github.com/Revivedx/SavageWindRecomp)
[![Controller: Sony DualSense](https://img.shields.io/badge/Controller-PS5%20DualSense%20USB%204--Ch%20%2B%20BT-0070d1)](#dualsense-channel-matrix)
[![Platform: Windows 11](https://img.shields.io/badge/Platform-Windows%2011%20%7C%20SDL3-0078d4)](#quick-start-integrating-into-savage-wind-recomp)
[![Tests: 35/35 + Hardware Verified](https://img.shields.io/badge/Tests-35%2F35%20Suites%20%7C%20Hardware%20Verified-brightgreen)](#verification--hardware-playtest-summary)

> **[English](#overview)** · **[中文介绍 · 塞尔达传说：旷野之息 PS5 手柄全特性适配](#中文介绍--功能亮点)** · **[Full SPEC v1.4 (中文)](docs/dualsense-spec.zh-Hans.md)** · **[Playtest Report](docs/dualsense-acceptance.zh-Hans.md)**

A complete, hardware-playtest-verified **Sony PlayStation 5 DualSense** immersion module for **[Savage Wind Recomp](https://github.com/Revivedx/SavageWindRecomp)** (*The Legend of Zelda: Breath of the Wild* 1.9.0 PC static recompilation on Windows).

It unlocks all five wired USB DualSense channels in one self-contained C99/SDL3 module: **Adaptive Triggers (L2/R2)**, **Voice-Coil Motor (VCM) HD Haptics (Ch 3–4)**, **Built-in Controller Speaker (Ch 1–2)**, **Dynamic RGB Touchpad Lightbar**, and **5 White Player LEDs** — with clean Bluetooth HID fallback and zero external drivers or background tools required.

> **Zero game assets included.** Every controller speaker clip and material sound fingerprint is decoded on the fly from the user's own local game files. Designed as a drop-in Git submodule at `third_party/savagewind-dualsense` that preserves `GAMELIB_ID` (`swgame.dll` needs no recompilation).

---

## Overview

Built and verified across multiple real gameplay sessions on **Windows 11 + wired Sony DualSense (`VID_054C&PID_0CE6`, firmware `0x630`, SDL3 3.4.22)** at 30 / 60 / 120 FPS, `savagewind-dualsense` solves the subtle hardware and *Breath of the Wild* 1.9.0 edge cases that break naive DualSense integrations:

- **Unified 4-channel 48 kHz USB audio** sharing Ch 1–2 (built-in controller speaker) and Ch 3–4 (left/right VCM HD haptics) alongside native `nn::hid` HD Rumble, preserving the critical HID invariant `(r[0] & 0x02) == 0` so firmware never mutes USB VCM.
- **Native RomFS micro-speaker decoding across all 11 ground surfaces** — pre-decodes BotW's own studio Foley recordings for snow (shallow/normal/heavy), ice, sand (normal/heavy), grass, stone, wood, metal, bone, soil/mud, cloth, wading/swimming, `Shield_JustGird.bfstm` parry clang, and `SE_Scene_SlowLoop` Bullet Time entry (lead-silence trimmed, L/R alternating, secondary `Toe` speaker double-taps filtered out, and zero 20 mm white-noise snow wind or maraca synthesis).
- **VFR slot 0 Bullet Time gating (`vfr + 0x78/+0x80`)** so 120 FPS melee kill/hit freezes (`hitstop`) never false-trigger Bullet Time audio, haptics, or trigger curves.
- **Storm acoustics & lighting tuned on real hardware**: thunder stays on main speakers + deep VCM rolling bass + pure cold-white-blue `#DCF0FF` 550 ms double-flash (zero yellow shock leak; zero 20 mm micro-speaker wind distortion).
- **Hardware-faded 5 white player LEDs** (`out[43]` bit 5 `0x20` cleared for native firmware smooth fade): starts with center dot solid (`○○●○○`), smoothly breathes when crouching/sneaking (`player + 0xcec & 4`, never lighting a second LED), adds 1 outer LED per unlocked Champion strictly from live `Clear_Remains*` flags (ignoring BotW's fresh-save default charge count of `3`), and smoothly breathes during Champion cooldown.
- **Cutscene, Pre-rendered Movie Cinema LFE, Shrine Ceremony, Dance, Fast Travel & Dialogue Awareness**: 4-state lifecycle (`PLAY` / `CUTSCENE` / `DIALOGUE` / `PAUSED`) tracking `EventMgr`, `g_movie_playing` (WebM/MP4 memories, immune to >500 ms VFR stalls), and real pause state without false pauses from `pc_cursor` dialogs or `AllPauseAndHide`. Native `nn::hid` HD Rumble passes straight through while triggers release to `0x05` and speaker/ducking stay silent. Interactive mini-events inside `EventMgr` (chests, cooking pot, Koroks, Fairy/Mipha resurrection, heart refill) retain pure VCM haptics while footsteps/rain/thunder stay strictly blocked; ordinary cutscenes & movies enter cinema blackout `#000000` (subtle crimson breath for Blood Moon cutscenes); **74 pre-analyzed local RomFS ceremony, dance & warp streams** (Shrine Guidance Stone, Monk Spirit Orb, Fast Travel, Hestu maraca dance + pouch expansion, Horse God Malanya revival dance, Great Fairy emergence & upgrades, Goddess/Horned Statue vessels, critical/fail cooking, Sheikah Towers, Shrine elevators, Master Sword pull, Naydra cleanse & Memories) drive exact 100 Hz audio-envelope-synced VCM haptics (with 25 ms fade-out on `+` skip) and synced Ancient Sheikah Blue / Sacred Gold / Warp Cyan lightbar pulses; and for **all 30 pre-rendered WebM movies** (King Rhoam's Calamity flashback `Demo101_0`, all 18 Memories, Champions & Ending — none of which ship native `EventControllerRumble`) plus rumble-less story cutscenes, a cutscene-only lock-free **5.1 Cinema LFE & stereo `24–85 Hz` sub-bass VCM tap** ignores center-channel dialogue (`FC`), rejects speech via bass-to-mid ratio, yields automatically to native `nn::hid` rumble and ceremony envelopes, and delivers true L/R directional cinema shockwaves over both USB 48 kHz and Bluetooth `0x32` (strictly `0.0` during gameplay and dialogue).
- **Works alongside Steam without closing it**: USB-only 500 ms gentle LED keepalive reasserts both RGB and 5 white player LEDs (Bluetooth remains strictly dirty-checked ≤ 20 Hz), while microphone mute LED & power-save bits (`r[1] & 0x03`) are never touched.

---

## DualSense Channel Matrix

| DualSense Channel | Hardware-Verified Behavior |
|---|---|
| **Adaptive Triggers (L2 / R2)** | Continuous 10-zone `0x21` progressive bowstring tension (`0 0 1 2 2 3 4 5 5 6` on ground vs heavier `0 1 3 5 6 7 8 8 8 8` in Bullet Time), smooth `0x21` shield hold & block bracing, Magnesis hold pull, action-aware primary/alternate/left-handed binding resolution, `32% / 18%` press/release hysteresis, cancel-without-shot safety, and `#1676` broken-bow instant `0x05` release. Zero mechanical stepper clacking during climbing, swimming, galloping, or weather. |
| **Voice-Coil HD Haptics (Ch 3–4)** | Unified 48 kHz 4-channel USB stream mixed cleanly with native `nn::hid` HD Rumble (`-10 dB` dynamic priority ducking). Distinguishes **11 ground materials** (grass, soil/mud, sand, snow, stone, metal, wood, ice, cloth, bone, water) with left/right foot steering, contact-aligned onset, wet-road shallow-splash deduplication, crouch attenuation, raindrop droplets, snow gusts, deep rolling thunder, low-HP lub-dub heartbeat, and exhausted stamina panting + refill snap. |
| **Built-in Controller Speaker (Ch 1–2)** | 350 Hz 2nd-order Butterworth HPF, `0 dB` clean hardware preamp (`0x24..0x54` volume), `0.55 * tanhf()` soft limiter, 8-slot lock-free polyphonic mixer, `Layered (-6 dB)` / `Focused (-12/-18 dB)` main-speaker ducking, and live Windows default-endpoint safety guard. Plays pre-decoded local RomFS clips for shallow/mid/deep wading, swimming strokes (220 ms paced), water entry/exit, soil/mud/cloth steps, parry clang, Bullet Time entry, Sheikah Sensor, Korok, Slate & runes. |
| **RGB Touchpad Lightbar** | Dynamic priority stack (`Hurt > Parry > Lightning Double-Flash > Champions > Bullet Time > Low HP > Exhausted 3 Hz Amber-Gold > Runes/Sensor > Blood Moon > Combat/Elements > Weather > Link Green`), Health mode, and clean Off release. Pure cold-white-blue `#DCF0FF` double-flash during storms (`FX_LIGHTNING_NEAR` & `FX_LIGHTNING_FAR` unified with 550 ms guard). |
| **5 White Player LEDs** | **Champions mode (default):** center dot lit at start (`○○●○○`), smoothly breathing via firmware fade while crouching/sneaking; +1 outer LED per unlocked Champion (`Wind / Fire / Center / Lightning / Water` from live `Clear_Remains*` flags), solid when ready and slowly breathing (1.6 s cycle) on cooldown. **Stamina mode:** 1–5 dot gauge. **Bullet Time:** symmetric 125 ms center-out wave. **System Default:** releases control cleanly. |

---

## Quick Start: Integrating into Savage Wind Recomp

### Option A: One-step script (base commit `8ddd0b76`)

```bash
git clone https://github.com/ddd-ms/savagewind-dualsense.git
./savagewind-dualsense/scripts/apply-to-savagewind.sh /path/to/SavageWindRecomp
```

### Option B: Manual Git submodule + integration patch

```bash
cd /path/to/SavageWindRecomp
git submodule add https://github.com/ddd-ms/savagewind-dualsense.git third_party/savagewind-dualsense
git apply third_party/savagewind-dualsense/patches/savagewind-8ddd0b76-integration.patch
```

### Build & Run Tests

Because `savagewind-dualsense` links only into the runtime (`build/ds/*.o`) and leaves `GAMELIB_SRCS` untouched, `GAMELIB_ID` stays identical (`87d2d367e950cca8`) — your existing `swgame.dll` continues working with zero recompilation:

```bash
# Build Windows runtime & verify GAMELIB_ID
make -j16 RELEASE=1 build/savagewind.exe build/gamelib-id.txt

# Run all targeted DualSense & control regression suites
make test-dualsense-immersion test-dualsense-fx test-vibration test-assists test-input-focus test-pc-controls test-gyro test-actions

# Optional: verify all 31 local RomFS terrain sound banks against your own extracted RomFS
./build/test_dualsense_fx /path/to/extracted/romfs

# Optional: verify all 73 ceremony/dance/warp .bfstm streams + Shield_JustGird.bfstm against your own extracted RomFS
./build/test_dualsense_immersion --romfs /path/to/extracted/romfs

# Optional: export the 414-cell / 8,280-action terrain & weather verification matrix
./build/test_dualsense_immersion --matrix
```

### In-Game Settings (F1 / Pause → Controls)

All channels remain independently toggleable in the native Savage Wind UI (localized across all 14 supported languages):

- **Adaptive Triggers** (`On / Off`)
- **DualSense Haptics** & **Ambient Haptics** (independent toggles over master Rumble)
- **Controller Speaker**: `Off / Layered / Focused` + `0–100%` volume slider
- **Touchpad Lightbar**: `Dynamic / Health / Off`
- **Player LEDs (5 White LEDs)**: `Champions (default) / Stamina / System Default`

---

## Repository Layout

```text
savagewind-dualsense/
├── include/dualsense.h                            # Public engine & test API
├── src/dualsense.c                                # Unified 4-ch USB audio, coalesced HID worker, triggers, speaker & LEDs
├── src/dualsense_fx.c                             # Sound classifier, 11-ground timbres, weather & wet-step deduplication
├── tests/test_dualsense_immersion.c               # 35 end-to-end test suites + --romfs & --matrix runners
├── tests/test_dualsense_fx.c                      # Spectral, directional, wet-step, and 31-bank RomFS verification
├── patches/savagewind-8ddd0b76-integration.patch  # Clean wiring into SavageWindRecomp (base 8ddd0b76)
├── scripts/apply-to-savagewind.sh                 # One-step submodule + patch installer
├── docs/
│   ├── dualsense-spec.zh-Hans.md                  # Full DualSense SPEC v1.4 (中文，含实机调优与仪式/传送记录)
│   ├── dualsense-terrain-weather-spec.zh-Hans.md  # Terrain & weather appendix A v0.3 (414 combinations)
│   ├── dualsense-acceptance.zh-Hans.md            # Hardware playtest & verification report
│   └── dualsense-matrix.csv                       # 414-row / 8,280-action software verification matrix
├── THIRD_PARTY.md                                 # MIT & protocol attributions
└── LICENSE                                        # MIT License
```

---

## Verification & Hardware Playtest Summary

- **Hardware Playtest Verified** across multiple real gameplay sessions on physical wired Sony DualSense (`VID_054C&PID_0CE6`, firmware `0x630`, Windows 11, SDL3 3.4.22, 120 FPS) — covering native Bullet Time audio & VFR slot 0 melee hitstop separation, native 8-clip wading/swimming audio, pure cold-white `#DCF0FF` lightning double-flash without yellow leak, `Clear_Remains*` Champion unlock detection, and hardware-faded center-LED crouch/cooldown breathing (see [SPEC v1.2](docs/dualsense-spec.zh-Hans.md) and [Playtest Report](docs/dualsense-acceptance.zh-Hans.md)).
- **35 / 35** DualSense Immersion Engine test suites passing (HID invariants `(r[0] & 0x02) == 0` and `(r[1] & 0x03) == 0`, 350 Hz HPF response, bow cancel/release/`#1676` safety, rain/snow/thunder timing at 30/60/120 FPS, pause/focus recovery with zero audio callbacks, guard/parry separation, Champion & crouch hardware-fade breathing, cutscene/movie (>500 ms VFR stall)/dialogue lifecycle isolation, `in_event` mini-event VCM allowlist, 57-stream ceremony/milestone/warp envelope VCM + RGB, production `SW_RUNTIME` player-memory & VFR slot 0 bridges, Bluetooth `0x32` CRC32 & USB↔BT handoff, lightbar-only ceremony slot auto-reclaim/eviction, malformed BFSTM safety, full voice-ducking & Blood Moon lifecycle, and cutscene/movie 5.1 Cinema LFE sub-bass VCM with speech rejection & gameplay isolation).
- **73 / 73** real local RomFS ceremony/dance/warp `.bfstm` streams + `Shield_JustGird.bfstm` verified end-to-end via `test_dualsense_immersion --romfs` (`0` hash collisions).
- **414** terrain/weather combinations × 20 actions (**8,280** synthetic actions) passing via `test_dualsense_immersion --matrix`.
- **31 / 31** local RomFS terrain move & landing `.bars` banks classified cleanly via `test_dualsense_fx`.
- **14 / 14** UI localization tables verified with `0 missing` via `tools/i18n_check.py`.

---

## 中文介绍 · 功能亮点

本仓库为 **《塞尔达传说：旷野之息》（Zelda: Breath of the Wild 1.9.0）PC 原生重编译版 [Savage Wind Recomp](https://github.com/Revivedx/SavageWindRecomp)** 提供完整的 **Sony PS5 DualSense 手柄有线 USB 全特性适配引擎**，已完成多轮 Windows 11 实机游玩测试验收。代码以独立 MIT 开源模块组织，可直接作为 `third_party/savagewind-dualsense` Git 子模块接入，无需重新编译 `swgame.dll`（保持 `GAMELIB_ID` 不变），且不包含任何游戏版权资源。

- **自适应扳机（L2 / R2）**：平地与林克时间差异化 `0x21` 10 段连续弓弦张力、举盾支撑与格挡瞬间加固、磁力持物牵引、主副键及左手改键同步、取消拉弓绝不误射、断弓瞬间 `0x05` 卸力防卡死；攀爬、游泳、骑马与天气期间零机械齿轮咔哒声。
- **左右音圈高清震动（VCM HD Haptics，Ch 3–4）**：48 kHz 四声道统一流与原生 `nn::hid` HD 震动共存（严格保持 `r[0] & 0x02 == 0` 防止固件静音音圈），支持 **11 类地面材质**区分与左右脚定位、触地起振、雨天湿路叠水花去重、飘雪阵风、滚雷低频震动、低血量心跳与空精力喘息。
- **手柄内置扬声器（Ch 1–2）**：350 Hz 二阶高通滤波 + 0 dB 硬件前级 + 软限幅，支持「分层混音 / 手柄聚焦」主音箱智能闪避及默认播放设备防循环保护；运行时直接从本机游戏资源预解码 8 段原生水声（浅/中/深水涉水、游泳划水、入水/出水，彻底消除白噪“沙锤声”）、泥地/布面脚步、盾反原声及林克时间原生 `SE_Scene_SlowLoop`（彻底消除高频电子“滴/嘟”声与近战卡肉误触发）；雷声保留给主音箱与握把音圈。
- **触控板 RGB 灯带**：动态事件优先级灯带（受击 > 盾反 > 闪电双闪 > 英杰 > 林克时间 > 残血 > 空精力 > 符文/感应器 > 血月 > 战斗/元素 > 天气底色 > 林克绿），雷雨统一使用纯冷白蓝 `#DCF0FF` 550 ms 双闪（彻底消除黄色串色），并提供「生命值 / 关闭」模式及有线 USB 500 ms 保活（无需关闭 Steam）。
- **5 颗白灯指示灯**：默认「四英杰能力」模式——开局仅常亮中心 1 颗 `○○●○○`，蹲下潜行时中心灯通过清除 `out[43]` bit `0x20` 启用 DualSense 硬件平滑淡入淡出变为呼吸灯（不多亮第二颗）；英杰解锁严格依据实时 `Clear_Remains*` 标记，每解锁 1 个英杰多亮 1 颗（风/火/中心/雷/水），冷却中慢速平滑呼吸闪烁；另支持手动切换「精力条」与「系统默认」模式，绝不触碰麦克风橙灯与静音位。

- **过场动画、30 段预渲染播片影院级 LFE 震动、74 段仪式/舞蹈与传送适配**：四态隔离（正常游玩 / 即时过场与 WebM 播片 / NPC 对话 / 真实暂停），修复 `pc_cursor`、过场 `AllPauseAndHide` 与 WebM 播片 >500 ms VFR 停更导致的原生震动误杀；开箱、烹饪、克洛格、妖精/米法复活等 `in_event` 迷你交互保留纯握把 VCM 震动；普通过场与播片 RGB 影院全暗 `#000000`（血月过场保留暗红呼吸）；**74 段本机 RomFS 仪式、舞蹈与传送流音频**（含伯库林沙锤舞 `Event_BGM_KorogMinister` 与扩包 `Sys_Pouch_Extend`、马神复活舞、大妖精现身与强化、心/精力上限升级、大成功/失败料理、希卡塔开启、聂尔龙净化等）按 100 Hz 真实音频包络驱动握把 VCM 与古代希卡蓝/圣金/传送青蓝灯带；同时针对**全部 30 段任天堂原版零震动的预渲染 WebM 播片**（国王百年前灾厄回忆 `Demo101_0`、全部 18 段回忆录与结局等）及无原生震动剧情过场，新增仅在 `DS_MODE_CUTSCENE` 下激活的 **5.1 声道影院级 LFE + 立体声 `24–85 Hz` 超低频直驱通道**（剔除中置 `FC` 人声 + 低频占比语音抑制 + 自动避让原生 HD 震动与仪式包络，USB 48 kHz 与蓝牙 `0x32` 双通道支持，正常游玩与对话阶段严格关闭）。

详见完整文档：[全功能 SPEC v1.4](docs/dualsense-spec.zh-Hans.md) · [地面与天气附录 v0.3](docs/dualsense-terrain-weather-spec.zh-Hans.md) · [实机实现与验收报告](docs/dualsense-acceptance.zh-Hans.md) · [414 组测试明细 CSV](docs/dualsense-matrix.csv)。

---

## Credits & License

Licensed under the **MIT License** — see [LICENSE](LICENSE) and [THIRD_PARTY.md](THIRD_PARTY.md).
Built on top of [Revivedx/SavageWindRecomp](https://github.com/Revivedx/SavageWindRecomp) and [Pedro-Cesar-Rocha/rx580-SavageWindRecomp](https://github.com/Pedro-Cesar-Rocha/rx580-SavageWindRecomp), with HID protocol details verified against the Linux `hid-playstation` driver.
