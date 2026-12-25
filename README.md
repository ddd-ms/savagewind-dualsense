# Savage Wind DualSense Immersion Engine (`savagewind-dualsense`)

A complete, hardware-tested **Sony DualSense (PS5)** immersion module for **[Savage Wind Recomp](https://github.com/Revivedx/SavageWindRecomp)** (BotW 1.9.0, Windows USB 4-channel 48 kHz + Bluetooth HID fallback).

> **Zero game assets included.** Every controller speaker clip and material sound fingerprint is decoded at runtime from the user's own local game files. Built to be consumed directly as a Git submodule at `third_party/savagewind-dualsense` without touching `GAMELIB_ID` or requiring game library recompilation.

---

## Highlights / 核心特性

| DualSense Channel | Implemented Behavior |
|---|---|
| **Adaptive Triggers (L2 / R2)** | Continuous 10-zone `0x21` progressive bowstring tension (`0 0 1 2 2 3 4 5 5 6` on ground vs heavier `0 1 3 5 6 7 8 8 8 8` in Bullet Time), smooth `0x21` shield hold & block bracing, Magnesis hold pull, action-aware primary/alternate/left-handed binding resolution, `32%/18%` press/release hysteresis, cancel-without-shot safety, and `#1676` broken-bow instant `0x05` release. Zero mechanical stepper clacking during climb/swim/gallop/weather. |
| **Voice-Coil HD Haptics (Ch 3–4)** | Single unified 48 kHz 4-channel USB stream alongside native `nn::hid` HD Rumble (with `-10 dB` dynamic priority ducking). 11 distinct ground materials (grass, soil/mud, sand, snow, stone, metal, wood, ice, cloth, bone, water) with left/right foot steering, contact-aligned onset, wet-road shallow-splash deduplication, crouch attenuation, raindrop droplets, snow gusts, deep rolling thunder, low-HP lub-dub heartbeat, and exhausted stamina panting + refill snap. |
| **Built-in Controller Speaker (Ch 1–2)** | 350 Hz 2nd-order Butterworth HPF, `0 dB` clean hardware preamp (`0x24..0x54` volume), `0.55 * tanhf()` soft limiter, 8-slot lock-free polyphonic mixer, `Layered (-6 dB)` / `Focused (-12/-18 dB)` main-speaker ducking, live Windows default-endpoint safety guard. Plays real local RomFS clips for shallow/mid/deep wading, swimming strokes, water entry/exit, soil/mud/cloth steps, authentic `Shield_JustGird.bfstm` parry clang, `SE_Scene_SlowLoop` Bullet Time entry, Sheikah Sensor, Korok, Slate & runes. Thunder stays strictly on main speakers + VCM + RGB (no 20 mm micro-speaker wind distortion). |
| **RGB Touchpad Lightbar** | Dynamic priority stack (`Hurt > Parry > Lightning Double-Flash > Champions > Bullet Time > Low HP > Exhausted 3 Hz Amber-Gold > Runes/Sensor > Blood Moon > Combat/Elements > Weather > Link Green`), Health mode, and clean Off release. Pure cold-white-blue `#DCF0FF` lightning double-flash with zero yellow leak. USB LED setup reset (`RELEASE_LEDS + LIGHT_OUT`) + 500 ms USB-only keepalive (works without closing Steam; Bluetooth stays strictly dirty-checked ≤ 20 Hz). |
| **5 White Player LEDs** | **Champions mode (default):** center dot lit at start (`○○●○○`), smoothly breathing via DualSense hardware fade when crouching/sneaking; +1 outer LED per unlocked Champion (`Wind / Fire / Center / Lightning / Water` from live `Clear_Remains*` flags), solid when ready and slowly breathing (1.6 s hardware fade) on cooldown. **Stamina mode:** 1–5 dot gauge. **Bullet Time:** symmetric 125 ms center-out wave. Microphone mute LED & mute bit are never touched. |

---

## Repository Layout

```text
savagewind-dualsense/
├── include/dualsense.h                         # Public engine & test API
├── src/dualsense.c                             # Unified 4-ch USB audio, coalesced HID worker, triggers, speaker & LEDs
├── src/dualsense_fx.c                          # Sound classifier, 11-ground timbres, weather & wet-step deduplication
├── tests/test_dualsense_immersion.c            # 27 end-to-end test suites + 414-cell matrix runner (--matrix)
├── tests/test_dualsense_fx.c                   # Spectral, directional, wet-step, and 31-bank RomFS verification
├── patches/savagewind-8ddd0b76-integration.patch  # Clean wiring into SavageWindRecomp (base 8ddd0b76)
├── scripts/apply-to-savagewind.sh              # One-step submodule + patch installer
├── docs/
│   ├── dualsense-spec.zh-Hans.md               # Full DualSense SPEC v1.2 (中文，含实机调优变更记录)
│   ├── dualsense-terrain-weather-spec.zh-Hans.md  # Terrain & weather appendix A v0.3 (414 combinations)
│   ├── dualsense-acceptance.zh-Hans.md         # Hardware playtest & verification report
│   └── dualsense-matrix.csv                    # 414-row / 8,280-action software verification matrix
├── THIRD_PARTY.md                              # MIT & protocol attributions
└── LICENSE                                     # MIT License
```

---

## Integrating into Savage Wind Recomp

Add this repository as a Git submodule inside your `SavageWindRecomp` checkout and apply the integration patch (base commit `8ddd0b76`, preserves `GAMELIB_ID` so your existing `swgame.dll` needs no rebuild):

```bash
git submodule add https://github.com/ddd-ms/savagewind-dualsense.git third_party/savagewind-dualsense
git apply third_party/savagewind-dualsense/patches/savagewind-8ddd0b76-integration.patch

# Build runtime & verify all DualSense suites
make -j16 RELEASE=1 build/savagewind.exe build/gamelib-id.txt
make test-dualsense-immersion test-dualsense-fx test-vibration test-assists

# Optional: verify all 31 local RomFS terrain sound banks against your own extracted RomFS
./build/test_dualsense_fx /path/to/extracted/romfs

# Optional: export all 414 logical terrain/weather cells (8,280 synthetic actions)
./build/test_dualsense_immersion --matrix
```

---

## Verification Summary

- **27 / 27** DualSense Immersion Engine test suites passing (HID invariants including `(r[0] & 0x02) == 0` and `(r[1] & 0x03) == 0`, 350 Hz HPF response, bow cancel/release/`#1676` safety, rain/snow/thunder timing at 30/60/120 FPS, pause/focus recovery with zero callbacks, guard/parry separation, Champion breathing fade & crouch breathing).
- **414** terrain/weather combinations × 20 actions (**8,280** synthetic actions) passing in `test_dualsense_immersion --matrix`.
- **31 / 31** local RomFS terrain move & landing `.bars` banks classified cleanly in `test_dualsense_fx`.
- **14 / 14** UI localization tables verified with `0 missing` via `tools/i18n_check.py`.
- **Hardware Playtest Verified** across multiple real gameplay sessions on physical wired Sony DualSense (`VID_054C&PID_0CE6`, firmware `0x630`, Windows 11, SDL3 3.4.22) — including native Bullet Time entry, melee hitstop gating, native water/swim clips, pure cold-white lightning double-flash with zero yellow leak, Champions unlock flags, and center-LED crouch/cooldown smooth hardware-fade breathing (see `docs/dualsense-spec.zh-Hans.md` v1.2 and `docs/dualsense-acceptance.zh-Hans.md`).

---

## 中文简介

本仓库为 [Savage Wind Recomp](https://github.com/Revivedx/SavageWindRecomp) 提供完整的 **Sony DualSense（PS5 手柄）有线 USB 全特性适配引擎**，已完成多轮 Windows 11 实机游玩测试验收，以独立 MIT 开源模块组织，可直接作为 `third_party/savagewind-dualsense` 子模块接入：

- **自适应扳机**：平地/林克时间差异化 `0x21` 连续弓弦张力、举盾支撑与格挡加固、磁力持物牵引、主副键与左手改键同步、取消拉弓不误射、断弓防卡死，攀爬/游泳无齿轮咔哒声。
- **左右音圈高清震动**：48 kHz 4 声道统一流，11 类地面材质区分与左右脚定位、触地起振、雨天湿路叠水花去重、飘雪阵风、滚雷低频震动、低血心跳与空精力喘息。
- **手柄内置扬声器**：350 Hz 高通 + 0 dB 前级 + 软限幅，分层/聚焦主音箱闪避，实时从本机游戏资源预解码原生水花、游泳、泥地/布面、盾反与林克时间进入音效（雷声保留给主音箱与握把音圈）。
- **RGB 灯带 + 5 颗白灯**：动态天气与事件优先级灯带（纯冷白蓝闪电双闪无黄色串色）；「四英杰能力」模式开局默认中心常亮 1 颗，蹲下潜行时中心灯平滑呼吸，每解锁 1 个英杰多亮 1 颗且冷却中慢速呼吸闪烁。

详见 [全功能 SPEC v1.2](docs/dualsense-spec.zh-Hans.md)、[地面与天气附录 v0.3](docs/dualsense-terrain-weather-spec.zh-Hans.md) 与 [实现与验收报告](docs/dualsense-acceptance.zh-Hans.md)。

---

## Credits & License

Licensed under the **MIT License** — see [LICENSE](LICENSE) and [THIRD_PARTY.md](THIRD_PARTY.md).
Built on top of [Revivedx/SavageWindRecomp](https://github.com/Revivedx/SavageWindRecomp) and [Pedro-Cesar-Rocha/rx580-SavageWindRecomp](https://github.com/Pedro-Cesar-Rocha/rx580-SavageWindRecomp).
