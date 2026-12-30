# Third-Party Licenses & References

This repository contains **no game files, audio assets, ROMs, keys, or binaries**. All runtime clips are decoded at load time from the user's own legally acquired local game files.

## Direct Code Foundations (MIT)

- **[Revivedx/SavageWindRecomp](https://github.com/Revivedx/SavageWindRecomp)** (MIT License) — Host runtime architecture, SDL3 input/gamepad plumbing, motion sensors, weather & player state hooks.
- **[Pedro-Cesar-Rocha/rx580-SavageWindRecomp](https://github.com/Pedro-Cesar-Rocha/rx580-SavageWindRecomp/commit/2f7f29d6ee949e33fff2e53d6dc01cd79840a778)** (MIT License) — Initial DualSense sound-driven haptic classifier, ground material timbres, adaptive trigger foundation, and Bluetooth `0x32` packet framing (`crc_step`, `s8`, `bt_report`).

## Protocol & Design References

- **[SAxense](https://apps.sdore.me/SAxense)** ([egormanga/SAxense](https://github.com/egormanga/SAxense)), **[ds5-bt-haptics](https://github.com/yyusvf/ds5-bt-haptics)** / **[DS5Dongle](https://github.com/awalol/DS5Dongle)** — Protocol documentation of the Sony DualSense Bluetooth HID output report `0x32` 3 kHz hardware byte layout (`src/dualsense.c` adapts its framing from MIT-licensed `rx580-SavageWindRecomp`; no MPL-2.0 source code copied).
- **[torvalds/linux `drivers/hid/hid-playstation.c`](https://github.com/torvalds/linux/blob/a79543c10b2022bbe6bc557a4c2f945f3b959e9e/drivers/hid/hid-playstation.c)** — Sony DualSense USB LED setup packet (`RELEASE_LEDS` + `LIGHT_OUT`), `valid_flag1` bit layout (including leaving `POWER_SAVE_CONTROL_ENABLE` unset so microphone mute state is untouched), and player LED bit positions.
- **[libsdl-org/SDL `SDL_hidapi_ps5.c`](https://github.com/libsdl-org/SDL)** (zlib License) — SDL3 `DS5EffectsState_t` 47-byte HID output report layout and player LED instant/fade bit 5 (`0x20`).
- **[jeffsancti/python-dualsense-test](https://github.com/jeffsancti/python-dualsense-test)** (MIT License) — Material haptic texture comparison reference.
- **[TochaRude/rdr2-dualsense](https://github.com/TochaRude/rdr2-dualsense)** (MIT License) — Weather gating and snow-gust envelope comparison reference.
- **[trzz1214/RenHDrum](https://github.com/trzz1214/RenHDrum)** (MIT / Apache-2.0 core) — SDL3 4-channel USB VCM routing reference (no GPL integration examples copied).
