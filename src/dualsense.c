// DualSense Immersion Engine: HD haptics (USB 4-ch 48 kHz + Bluetooth 0x32 3 kHz), adaptive triggers (R2/L2),
// built-in speaker (USB Ch 1-2 with 350 Hz Butterworth HPF + HID 0x02 clean 0 dB preamp + Layered/Focused main-speaker
// ducking), RGB lightbar and 5 white player LEDs (Champions / Stamina).
//
// Core DualSense USB/Bluetooth HD haptics, adaptive triggers, and lightbar engine ported from
// Pedro-Cesar-Rocha/rx580-SavageWindRecomp (commit 2f7f29d6ee949e33fff2e53d6dc01cd79840a778, MIT License)
// and upgraded with:
//   - Single unified 4-ch 48 kHz USB audio stream (Ch 0-1 Speaker + Ch 2-3 VCM) and single coalesced HID worker
//   - DualSense built-in speaker engine (350 Hz 2nd-order Butterworth HPF + 0.55*tanhf limiter, HID 0x02 X_X_R 0 dB
//     preamp, 0x24..0x54 clean hardware volume, 8 lock-free polyphonic slots, RomFS Category A/B clips, headset guard)
//   - Continuous 0x21 progressive bowstring hold-to-draw / release-to-shoot R2 & smooth L2 shield curves
//   - Dynamic VCM priority ducking (-10 dB attack 15 ms / release 250 ms during strong native HD Rumble)
//   - #1676 broken-bow adaptive trigger release safety & bowstring recoil/twang synchronization
//   - 5 white Player LEDs (Champions / Stamina) + 20 Hz LED rate-limiting & dirty delta
//
// SAVAGEWIND_DS_LOG=1 logs devices and trigger/speaker transitions (2: each FX sound too).
#include <SDL3/SDL.h>
#include <SDL3/SDL_hidapi.h>
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <wchar.h>

#include "hle.h"
#include "dualsense.h"
#include "framepace.h"
#include "input_bind.h"
#include "platform.h"
#include "settings.h"
#include "vibration.h"
#ifdef SW_RUNTIME
#include "achievements.h"
#include "blood_moon.h"
#include "game_place.h"
#include "game_sites.h"
#include "gamefs.h"
#include "kernel.h"
#include "shrine_sensor.h"
#endif

#if defined(_WIN32) && defined(SW_RUNTIME)
#define COBJMACROS
#include <windows.h>
#include <mmdeviceapi.h>
#include <propsys.h>
#endif

extern bool rt_in_combat(void);
extern bool link_health_read(int *cur_q, int *max_q);
#ifdef SW_RUNTIME
extern bool menu_input_captured(void);
extern bool input_aiming(void);
extern bool audio_default_is_dualsense(void);
extern const char *g_game_version;
#endif

#define TAU 6.283185307179586
#define PI  3.14159265358979323846
#define MS(x) ((uint64_t)(x) * 1000000ull)
#define USB_RATE 48000
#define USB_CHANNELS 4
#define HAPTIC_L 2
#define HAPTIC_R 3

static bool ds_log(void) {
    const char *v = ENV("SAVAGEWIND_DS_LOG");
    return v && atoi(v);
}

static bool is_dualsense(SDL_Gamepad *pad) { return pad && SDL_GetGamepadType(pad) == SDL_GAMEPAD_TYPE_PS5; }

// ------------------------------------------------------------------ pure DSP, HID, bow, LED & ducking helpers

uint8_t ds_speaker_hw_volume(int vol_pct) {
    if (vol_pct < DS_SPEAKER_VOL_MIN) vol_pct = DS_SPEAKER_VOL_MIN;
    if (vol_pct > DS_SPEAKER_VOL_MAX) vol_pct = DS_SPEAKER_VOL_MAX;
    // Stay strictly below DualSense's hardware analog clipping knee (~0x58-0x60) even at 100%.
    enum { HW_MIN = 0x24, HW_MAX = 0x54 };
    int span = DS_SPEAKER_VOL_MAX - DS_SPEAKER_VOL_MIN;
    int raw = HW_MIN + ((vol_pct - DS_SPEAKER_VOL_MIN) * (HW_MAX - HW_MIN) + span / 2) / span;
    if (raw < HW_MIN) raw = HW_MIN;
    if (raw > HW_MAX) raw = HW_MAX;
    return (uint8_t)raw;
}

float ds_speaker_sw_trim(int vol_pct) {
    if (vol_pct < DS_SPEAKER_VOL_MIN) vol_pct = DS_SPEAKER_VOL_MIN;
    if (vol_pct > DS_SPEAKER_VOL_MAX) vol_pct = DS_SPEAKER_VOL_MAX;
    return powf((float)vol_pct / 100.0f, 1.5f) * 0.42f;
}

void ds_build_led_setup_packet(uint8_t out[47]) {
    memset(out, 0, 47);
    // Sony DualSense USB LED setup reset (torvalds/linux:drivers/hid/hid-playstation.c:1710):
    // disable default blue lightbar fade-in & release firmware LED control before writing custom RGB.
    out[1]  = 0x08u;  // DS_OUTPUT_VALID_FLAG1_RELEASE_LEDS
    out[38] = 0x02u;  // DS_OUTPUT_VALID_FLAG2_LIGHTBAR_SETUP_CONTROL_ENABLE
    out[41] = 0x02u;  // DS_OUTPUT_LIGHTBAR_SETUP_LIGHT_OUT
    out[0] &= (uint8_t)~0x02u;
}

void ds_build_hid_packet(uint8_t out[47], const DsHidPacketSpec *spec) {
    memset(out, 0, 47);
    if (!spec) return;
    if (spec->set_triggers) {
        out[0] |= 0x04u | 0x08u;
        memcpy(out + 10, spec->right_trig, 11);
        memcpy(out + 21, spec->left_trig, 11);
    }
    if (spec->set_audio) {
        out[0] |= 0x20u | 0x80u;
        // Bit 1 would apply power_save_control (byte 9), including the user's microphone mute state.
        out[1] |= 0x80u;
        if (spec->speaker_enable) {
            out[5] = ds_speaker_hw_volume(spec->speaker_volume);
            out[7] = 0x30u;   // X_X_R: internal speaker reads USB Ch 2 (FR)
            out[37] = 0x00u;  // 0 dB preamp (clean headroom; +6 dB 0x02 overdrives the 20 mm micro-speaker)
        } else {
            out[5] = 0x00u;
            out[7] = 0x00u;
            out[37] = 0x00u;
        }
    }
    if (spec->set_lightbar) {
        out[1] |= 0x04u;
        out[44] = spec->rgb[0];
        out[45] = spec->rgb[1];
        out[46] = spec->rgb[2];
    }
    if (spec->set_player_leds) {
        out[1] |= 0x10u;
        // Bit 5 (0x20): instant transition; clearing it lets DualSense firmware smoothly fade (used for cooldown breathing).
        out[43] = (uint8_t)((spec->player_leds & 0x1Fu) | (spec->player_leds_fade ? 0x00u : 0x20u));
    }
    if (spec->set_mute_led) {
        out[1] |= 0x01u;
        out[8] = spec->mute_led <= 2 ? spec->mute_led : 0;
    }
    // CRITICAL HID INVARIANT: NEVER set UseRumbleNotHaptics (bit 1) while USB 4-ch VCM audio is active,
    // or DualSense firmware mutes Ch 3-4!
    out[0] &= (uint8_t)~0x02u;
}

void ds_hid_spec_merge(DsHidPacketSpec *dst, const DsHidPacketSpec *src) {
    if (!dst || !src) return;
    if (src->set_led_setup) {
        dst->set_led_setup = true;
        dst->set_player_leds = false;
        dst->player_leds_fade = false;
    }
    if (src->set_triggers) {
        dst->set_triggers = true;
        memcpy(dst->right_trig, src->right_trig, 11);
        memcpy(dst->left_trig, src->left_trig, 11);
    }
    if (src->set_audio) {
        dst->set_audio = true;
        dst->speaker_enable = src->speaker_enable;
        dst->speaker_volume = src->speaker_volume;
    }
    if (src->set_lightbar) {
        dst->set_lightbar = true;
        memcpy(dst->rgb, src->rgb, 3);
    }
    if (src->set_player_leds) {
        dst->set_player_leds = true;
        dst->player_leds = src->player_leds;
        dst->player_leds_fade = src->player_leds_fade;
    }
    if (src->set_mute_led) {
        dst->set_mute_led = true;
        dst->mute_led = src->mute_led;
    }
}

void ds_hpf350_init(DsHpf350 *h, double sample_rate) {
    if (!h) return;
    if (!(sample_rate > 1000.0)) sample_rate = USB_RATE;
    double w0 = TAU * 350.0 / sample_rate;
    double cw = cos(w0), sw = sin(w0);
    double alpha = sw / sqrt(2.0);  // Q = 1 / sqrt(2): 2nd-order Butterworth
    double a0 = 1.0 + alpha;
    h->b0 = ((1.0 + cw) * 0.5) / a0;
    h->b1 = (-(1.0 + cw)) / a0;
    h->b2 = h->b0;
    h->a1 = (-2.0 * cw) / a0;
    h->a2 = (1.0 - alpha) / a0;
    h->z1 = 0.0;
    h->z2 = 0.0;
}

float ds_hpf350_process(DsHpf350 *h, float x) {
    if (!h) return 0.0f;
    if (!isfinite(x)) x = 0.0f;
    double y = h->b0 * (double)x + h->z1;
    h->z1 = h->b1 * (double)x - h->a1 * y + h->z2;
    h->z2 = h->b2 * (double)x - h->a2 * y;
    if (!isfinite(h->z1)) h->z1 = 0.0;
    if (!isfinite(h->z2)) h->z2 = 0.0;
    return isfinite(y) ? (float)y : 0.0f;
}

// Bow state machine matching input.c (#1676): 0=IDLE, 1=NOCK, 2=DRAW, 3=SHOT, 4=NOCK_AGAIN
enum { DS_BOW_IDLE = 0, DS_BOW_NOCK = 1, DS_BOW_DRAW = 2, DS_BOW_SHOT = 3, DS_BOW_NOCK_AGAIN = 4 };

void ds_bow_transition(DsBowTracker *bt, uint32_t raw_state, uint64_t now_ns, bool *out_released, bool *out_allow_draw) {
    bool released = false;
    uint32_t state = raw_state;
    if (state == DS_BOW_SHOT) {
        if (!bt->shot_ns) bt->shot_ns = now_ns;
        if (now_ns > bt->shot_ns && now_ns - bt->shot_ns > 1500000000ull) {
            state = DS_BOW_IDLE;  // #1676: broken bow settled back to idle
        }
    } else {
        bt->shot_ns = 0;
        bt->shot_fired = false;
        if (state > DS_BOW_NOCK_AGAIN) state = DS_BOW_IDLE;
    }
    bool was_drawing = (bt->prev_state == DS_BOW_DRAW || bt->prev_state == DS_BOW_NOCK || bt->prev_state == DS_BOW_NOCK_AGAIN);
    if (was_drawing && state == DS_BOW_SHOT && !bt->shot_fired) {
        released = true;
        if (state == DS_BOW_SHOT) bt->shot_fired = true;
    }
    bt->prev_state = state;
    bool allow_draw = (state != DS_BOW_IDLE && state != DS_BOW_SHOT);
    if (out_released) *out_released = released;
    if (out_allow_draw) *out_allow_draw = allow_draw;
}

static inline float soft_clip_vcm(float x) {
    if (!isfinite(x)) return 0.0f;
    float a = fabsf(x);
    if (a <= 0.80f) return x;
    float y = 0.80f + 0.20f * tanhf((a - 0.80f) / 0.20f);
    return x < 0.0f ? -y : y;
}

void ds_vcm_duck_mix(float *l, float *r, const float *native_l, const float *native_r,
                     const float *fx_l, const float *fx_r, int n, double rate, float native_amp, float *duck_gain) {
    float g = duck_gain ? *duck_gain : 1.0f;
    // -10 dB = 10^(-10/20) = 0.31622777f during strong native HD Rumble (amp > 0.25f)
    float target = native_amp > 0.25f ? 0.31622777f : 1.0f;
    float k_atk = 1.0f - expf(-1.0f / (float)(rate * 0.015));  // ~15 ms attack
    float k_rel = 1.0f - expf(-1.0f / (float)(rate * 0.250));  // ~250 ms release
    for (int i = 0; i < n; i++) {
        float k = target < g ? k_atk : k_rel;
        g += (target - g) * k;
        l[i] = soft_clip_vcm(native_l[i] + fx_l[i] * g);
        r[i] = soft_clip_vcm(native_r[i] + fx_r[i] * g);
    }
    if (duck_gain) *duck_gain = g;
}

float dualsense_speaker_duck_for(int speaker_mode, bool speaker_hw_active, bool headset_fallback, int duck_class) {
    if (!speaker_hw_active || headset_fallback || speaker_mode == DS_SPEAKER_OFF || duck_class == DS_DUCK_NONE)
        return 1.0f;
    if (speaker_mode == DS_SPEAKER_LAYERED)
        return 0.50f;  // -6 dB
    if (speaker_mode == DS_SPEAKER_FOCUSED)
        return (duck_class == DS_DUCK_SENSOR) ? 0.12f : 0.25f;  // -18 dB sensor, -12 dB other Category B
    return 1.0f;
}

void ds_stamina_leds(float stamina, float max_stamina, bool exhausted, uint8_t *out_pled, uint8_t *out_mute) {
    (void)exhausted;
    // Keep mic-mute LED strictly OFF (0) even when exhausted; exhausted stamina uses Amber-Gold lightbar + 5-LED refill.
    if (out_mute) *out_mute = 0x00u;
    if (!isfinite(stamina) || stamina <= 1.0f) {
        if (out_pled) *out_pled = 0x00u;
        return;
    }
    if (!(max_stamina >= 1000.0f) || !isfinite(max_stamina)) max_stamina = 1000.0f;
    float frac = stamina / max_stamina;
    if (frac < 0.0f) frac = 0.0f;
    if (frac > 1.0f) frac = 1.0f;
    int bars = (int)ceilf(frac * 5.0f);
    if (bars < 1) bars = 1;
    if (bars > 5) bars = 5;
    if (out_pled) *out_pled = (uint8_t)((1u << bars) - 1u);  // 1..5 LEDs left-to-right
}

uint8_t ds_champions_leds_live(bool revali_ready, bool daruk_ready, bool urbosa_ready, bool mipha_ready,
                               int unlocked_mask, bool sneaking, uint64_t now_ns, bool *out_breathing) {
    // Center LED (BIT 2) stays solid on while standing and slowly breathes when crouching/sneaking.
    // Each unlocked Champion adds one outer LED: BIT(0) Wind, BIT(1) Fire, BIT(3) Lightning, BIT(4) Water.
    // Ready Champions stay solid on; unlocked Champions on cooldown slowly breathe (1.6 s cycle, hardware fade).
    bool u_wind  = (unlocked_mask & 1) != 0;
    bool u_fire  = (unlocked_mask & 2) != 0;
    bool u_elec  = (unlocked_mask & 4) != 0;
    bool u_water = (unlocked_mask & 8) != 0;
    bool cd_wind  = u_wind  && !revali_ready;
    bool cd_fire  = u_fire  && !daruk_ready;
    bool cd_elec  = u_elec  && !urbosa_ready;
    bool cd_water = u_water && !mipha_ready;
    bool breathing = sneaking || cd_wind || cd_fire || cd_elec || cd_water;
    bool breath_on = ((now_ns / MS(800)) & 1u) == 0;
    uint8_t leds = (!sneaking || breath_on) ? 0x04u : 0x00u;
    if ((u_wind  && revali_ready) || (cd_wind  && breath_on)) leds |= 0x01u;
    if ((u_fire  && daruk_ready)  || (cd_fire  && breath_on)) leds |= 0x02u;
    if ((u_elec  && urbosa_ready) || (cd_elec  && breath_on)) leds |= 0x08u;
    if ((u_water && mipha_ready)  || (cd_water && breath_on)) leds |= 0x10u;
    if (out_breathing) *out_breathing = breathing;
    return leds;
}

uint8_t ds_champions_leds(bool revali_ready, bool daruk_ready, bool urbosa_ready, bool mipha_ready,
                          int unlocked_mask, bool sneaking) {
    // Static snapshot (center LED solid unless sneaking at trough; cooldown LEDs off at trough).
    return ds_champions_leds_live(revali_ready, daruk_ready, urbosa_ready, mipha_ready, unlocked_mask, sneaking, MS(800), NULL);
}

uint8_t ds_slowmo_player_leds(uint64_t now_ns) {
    // Symmetric Bullet Time pulse wave (~4 Hz / every 125 ms, well within 20 Hz LED throttle)
    static const uint8_t k_wave[4] = {0x04u, 0x0Eu, 0x1Fu, 0x0Eu};
    return k_wave[(now_ns / MS(125)) & 3u];
}

uint8_t ds_champions_or_stamina_leds(bool revali_ready, bool daruk_ready, bool urbosa_ready, bool mipha_ready,
                                     int unlocked_mask, bool sneaking, bool slowmo_active,
                                     float stamina, float max_stamina, bool exhausted, uint64_t now_ns) {
    if (slowmo_active) return ds_slowmo_player_leds(now_ns);
    if (unlocked_mask == 0) {
        // Explicit stamina display helper (used by DS_PLED_STAMINA mode).
        if (!isfinite(stamina) || stamina <= 1.0f)
            return exhausted ? (((now_ns / MS(250)) & 1u) ? 0x04u : 0x00u) : 0x00u;
        uint8_t pled = 0, mute = 0;
        ds_stamina_leds(stamina, max_stamina, exhausted, &pled, &mute);
        return pled;
    }
    return ds_champions_leds_live(revali_ready, daruk_ready, urbosa_ready, mipha_ready, unlocked_mask, sneaking, now_ns, NULL);
}

uint8_t ds_player_led_filter(DsPlayerLedFilter *f, uint8_t raw_pled, bool loading, bool in_menu,
                             bool slowmo_active, uint64_t now_ns) {
    if (!f) return (loading || in_menu) ? 0x04u : raw_pled;
    if (loading) {
        f->load_end_ns = now_ns;
        f->stable_pled = 0x04u;
        f->cand_pled = 0x04u;
        f->cand_since_ns = now_ns;
        f->initialized = true;
        return 0x04u;
    }
    // Hold steady single center dot for 1,200 ms ONLY after save loading ends to suppress transient load flicker.
    if (within_ns(now_ns, f->load_end_ns, MS(1200))) {
        f->stable_pled = 0x04u;
        f->cand_pled = 0x04u;
        f->cand_since_ns = now_ns;
        f->initialized = true;
        return 0x04u;
    }
    // Menu / pause / inventory (not loading): hold steady 0x04 without arming the 1.2 s post-load hold,
    // and clear initialized so closing the menu resumes live LEDs immediately with zero delay.
    if (in_menu) {
        f->stable_pled = 0x04u;
        f->cand_pled = 0x04u;
        f->cand_since_ns = now_ns;
        f->initialized = false;
        return 0x04u;
    }
    // Don't debounce the live status against the final frame of the temporary wave.
    if (slowmo_active) {
        f->initialized = false;
        return raw_pled;
    }
    if (!f->initialized) {
        f->stable_pled = raw_pled;
        f->cand_pled = raw_pled;
        f->cand_since_ns = now_ns;
        f->initialized = true;
        return raw_pled;
    }
    if (raw_pled == f->stable_pled) {
        f->cand_pled = raw_pled;
        f->cand_since_ns = now_ns;
        return f->stable_pled;
    }
    if (raw_pled != f->cand_pled) {
        f->cand_pled = raw_pled;
        f->cand_since_ns = now_ns;
        return f->stable_pled;
    }
    if (!within_ns(now_ns, f->cand_since_ns, MS(120)))
        f->stable_pled = raw_pled;
    return f->stable_pled;
}

DsSessionMode ds_resolve_session_mode(bool menu, bool loading, bool paused, bool title, bool ui_cap,
                                      bool focused, bool movie, bool in_event, bool dialogue) {
    if (!focused || menu || loading || paused || title || ui_cap) return DS_MODE_PAUSED;
    if (movie) return DS_MODE_CUTSCENE;
    if (dialogue) return DS_MODE_DIALOGUE;
    if (in_event) return DS_MODE_CUTSCENE;
    return DS_MODE_PLAY;
}

bool ds_frame_real_pause(bool menu_ui, bool title_ui, bool quick_ui, bool in_event, bool movie) {
    return menu_ui || title_ui || (!in_event && !movie && quick_ui);
}

bool ds_slowmo_context_ok(uint32_t bow_state, bool aiming, bool dodge_recent, bool ongoing) {
    return (bow_state != DS_BOW_IDLE) || aiming || dodge_recent || ongoing;
}

bool ds_vfr_slot0_is_slow(const uint8_t *vfr_mem, size_t vfr_len, const uint8_t *slots_mem, uint32_t nslots) {
    if (!vfr_mem || vfr_len < 0x88 || !slots_mem || nslots == 0 || nslots > 64) return false;
    uint32_t stored_n = 0;
    memcpy(&stored_n, vfr_mem + 0x78, 4);
    if (stored_n == 0 || stored_n > nslots) return false;
    // BotW ksys::VFR::mTimeSpeedMultipliers slot 0 (+0x04 current, +0x08 target) is Player::isInSlowTime().
    // Non-zero slots handle melee hitstop / enemy kill freezes and are intentionally ignored.
    float cur0 = 1.0f, tgt0 = 1.0f;
    memcpy(&cur0, slots_mem + 0x04, 4);
    memcpy(&tgt0, slots_mem + 0x08, 4);
    return (isfinite(cur0) && cur0 > 1e-4f && cur0 < 0.90f) ||
           (isfinite(tgt0) && tgt0 > 1e-4f && tgt0 < 0.90f);
}

void ds_eval_player_memory(const uint8_t *player_mem, size_t player_len, bool play, DsPlayerMemSnapshot *io) {
    if (!io) return;
    io->valid = false;
    io->guard_raised = io->crouched = io->game_tired = false;
    io->max_stamina = 0.0f;
    io->unlocked = 0;
    io->r_wind = io->r_fire = io->r_elec = io->r_water = false;
    io->c_wind = io->c_fire = io->c_elec = 0;
    io->t_wind = io->t_fire = io->t_elec = io->t_water = 0.0f;
    if (!player_mem || player_len < 0x2004) return;

    uint32_t flags_c40 = 0, flags_cec = 0, flags_c44 = 0;
    float max_stam = 0.0f;
    memcpy(&flags_c40, player_mem + 0xc40, 4);
    memcpy(&flags_cec, player_mem + 0xcec, 4);
    memcpy(&flags_c44, player_mem + 0xc44, 4);
    memcpy(&max_stam,  player_mem + 0x186c, 4);

    io->valid = true;
    io->guard_raised = play && ((flags_c40 & 0x10u) != 0);
    io->crouched     = play && ((flags_cec & 4u) != 0);
    io->game_tired   = play && ((flags_c44 & 0x00100000u) != 0);
    if (isfinite(max_stam) && max_stam >= 1000.0f && max_stam <= 3500.0f)
        io->max_stamina = max_stam;

    memcpy(&io->c_wind,  player_mem + 0x1ccc, 4);
    memcpy(&io->c_elec,  player_mem + 0x1cd0, 4);
    memcpy(&io->c_fire,  player_mem + 0x1cd4, 4);
    memcpy(&io->t_wind,  player_mem + 0x1df8, 4);
    memcpy(&io->t_fire,  player_mem + 0x1e04, 4);
    memcpy(&io->t_elec,  player_mem + 0x1e10, 4);
    memcpy(&io->t_water, player_mem + 0x1e1c, 4);

    // Strictly gate Champion unlock on live Clear_Remains* / hero_soul_* flags (never on c_wind/c_fire/c_elec > 0,
    // which BotW initializes to 3 on a fresh save before any Divine Beast is cleared!).
    bool u_wind  = io->hero_wind  || io->clear_wind;
    bool u_fire  = io->hero_fire  || io->clear_fire;
    bool u_elec  = io->hero_elec  || io->clear_elec;
    bool u_water = io->hero_water || io->clear_water;
    io->unlocked = (u_wind ? 1 : 0) | (u_fire ? 2 : 0) | (u_elec ? 4 : 0) | (u_water ? 8 : 0);
    io->r_wind   = u_wind  && (io->hero_wind  || (io->c_wind > 0 && isfinite(io->t_wind)  && io->t_wind  <= 1e-4f));
    io->r_fire   = u_fire  && (io->hero_fire  || (io->c_fire > 0 && isfinite(io->t_fire)  && io->t_fire  <= 1e-4f));
    io->r_elec   = u_elec  && (io->hero_elec  || (io->c_elec > 0 && isfinite(io->t_elec)  && io->t_elec  <= 1e-4f));
    io->r_water  = u_water && (io->hero_water || (isfinite(io->t_water) && io->t_water <= 1e-4f));
}

bool ds_should_send_led(const uint8_t cur_rgb[3], uint8_t cur_pled, uint8_t cur_mute,
                        const uint8_t last_rgb[3], uint8_t last_pled, uint8_t last_mute,
                        uint64_t now_ns, uint64_t last_sent_ns, bool valid) {
    if (!valid) return true;
    if (now_ns >= last_sent_ns && now_ns - last_sent_ns < MS(50)) return false;  // max 20 Hz
    if (cur_pled != last_pled || cur_mute != last_mute) return true;
    bool exact_black = (cur_rgb[0] == 0 && cur_rgb[1] == 0 && cur_rgb[2] == 0) &&
                       (last_rgb[0] != 0 || last_rgb[1] != 0 || last_rgb[2] != 0);
    if (exact_black) return true;
    int dr = abs((int)cur_rgb[0] - (int)last_rgb[0]);
    int dg = abs((int)cur_rgb[1] - (int)last_rgb[1]);
    int db = abs((int)cur_rgb[2] - (int)last_rgb[2]);
    return (dr + dg + db) >= 6;
}

// ------------------------------------------------------------------ Built-in Speaker Engine (USB Ch 1-2, 48 kHz)
#define SPK_SLOTS 8

typedef struct {
    float *pcm;     // mono 48 kHz float [-1..1]
    int len;
    _Atomic bool ready;
} SpkClip;

static SpkClip g_clips[DS_CLIP_COUNT];
static _Atomic uint64_t g_clip_last_ns[DS_CLIP_COUNT];
static _Atomic uint64_t g_parry_spk_last_ns;
static _Atomic uint64_t g_parry_hit_ns;
static _Atomic uint64_t g_slowmo_spk_last_ns;
static _Atomic uint64_t g_slowmo_enter_last_ns;

static bool claim_cue(_Atomic uint64_t *stamp, uint64_t now, uint64_t gap) {
    uint64_t prev = atomic_load_explicit(stamp, memory_order_relaxed);
    return !within_ns(now, prev, gap) && atomic_compare_exchange_strong(stamp, &prev, now);
}

enum {
    SPK_VOICE_CLIP = 1,
    SPK_VOICE_DROP,
    SPK_VOICE_BOW_CREAK,
    SPK_VOICE_BOW_TWANG,
    SPK_VOICE_STEP_GRASS,
    SPK_VOICE_STEP_STONE,
    SPK_VOICE_STEP_WOOD,
    SPK_VOICE_STEP_METAL,
    SPK_VOICE_STEP_WATER,
    SPK_VOICE_STEP_SAND,
    SPK_VOICE_STEP_SNOW,
    SPK_VOICE_STEP_ICE,
    SPK_VOICE_STEP_BONE,
    SPK_VOICE_STEP_SOIL,
    SPK_VOICE_STEP_CLOTH,
    SPK_VOICE_THUNDER,
    SPK_VOICE_BLOCK,
    SPK_VOICE_PARRY,
    SPK_VOICE_SLOWMO_ENTER,
    SPK_VOICE_BREAK,
    SPK_VOICE_GLIDER,
};

typedef struct {
    _Atomic int state;  // 0=free, 1=writing, 2=ready, 3=playing
    uint32_t epoch;
    int type;
    int clip_id;
    int pos;
    int len;
    float gain;
    float freq;
    float phase;
    float phase2;
    float env;
    float decay;
    float lp1, lp2;
    uint32_t rng;
} SpkSlot;

static SpkSlot g_spk_slots[SPK_SLOTS];
static DsHpf350 g_spk_hpf;
static bool g_spk_hpf_inited;
static _Atomic float g_spk_rain_light;
static _Atomic float g_spk_rain_heavy;
static _Atomic bool g_spk_rain_active;
static float g_spk_rain_env;
static float g_spk_rain_lp;
static _Atomic float g_spk_snow;
static float g_spk_snow_env, g_spk_snow_lp1, g_spk_snow_lp2;
static uint32_t g_spk_rng = 0x51a7c9e3u;

// Track active hardware/headset state for main-speaker ducking
static _Atomic bool g_spk_hw_active;
static _Atomic bool g_headset_fallback;
static _Atomic bool world_output;
static _Atomic bool native_vcm_output;
static _Atomic bool hd_live;
static _Atomic bool hd_focus;
static _Atomic uint64_t alive_ns;
static _Atomic uint32_t g_duck_epoch = 1;

// Category B ADPCM coefficient hash -> clip & duck class table (populated once at RomFS load)
#define SPK_COEF_MAX 64
typedef struct {
    uint64_t hash;
    int clip_id;
    int duck_class;
} SpkCoefEntry;

static SpkCoefEntry g_spk_coefs[SPK_COEF_MAX];
static _Atomic int g_spk_ncoefs;

// Active game voices classified as Category B / Sensor for music_volume.c ducking
#define SPK_VOICE_TRACK_MAX 128
typedef struct {
    uint64_t voice;
    int duck_class;
} SpkVoiceTrack;
static SpkVoiceTrack g_spk_voices[SPK_VOICE_TRACK_MAX];
static int g_spk_nvoices;
static pthread_mutex_t g_spk_voice_lock = PTHREAD_MUTEX_INITIALIZER;

// ---- Real-envelope Ceremony & Fast-Travel VCM Haptics + Lightbar (Shrine Guidance Stone, Spirit Orb, Warp,
// Goddess Statue, Sheikah Tower, Master Sword, Great Fairy, Cooking, Hestu & Memories)
// Zero speaker audio (respects cinema cutscene silence); tracks each stream's exact 100 Hz decoded audio envelope.
#define CERE_COEF_MAX 256
#define CERE_SLOTS 4
#define CERE_ENV_HZ 100
#define CERE_MAX_BINS 2048  // up to 20.48 s per stream

typedef struct {
    const char *rel;
    const char *bars_name;  // non-NULL for .bars FWAV entries; NULL for standalone .bfstm streams
    float base_hz;
    float hi_hz;
    float gain;
    float swirl_hz;         // stereo pan modulation rate (Hz), 0 = centered dual-palm
    int pitch_dir;          // +1 = rising warp departure, -1 = converging arrival, 0 = steady
    int glow_kind;          // DS_CERE_GLOW_*
} CereDef;

static const CereDef k_cere_defs[DS_CERE_COUNT] = {
    [DS_CERE_TERM_SLATE_SET]     = {"Sound/Resource/M_SceneStatic.bars", "Event_Pl_TmpDownloadSheikerStoneSet", 130.0f, 240.0f, 0.45f, 0.0f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_TERM_TOUCH]         = {"Sound/Resource/Stream/Event_DownloadTerminal_Touch01.bfstm",         NULL, 115.0f, 230.0f, 0.48f, 0.0f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_TERM_LIGHT]         = {"Sound/Resource/Stream/Event_DownloadTerminal_ActivateLight01.bfstm", NULL, 135.0f, 260.0f, 0.38f, 1.2f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_TERM_OPEN]          = {"Sound/Resource/Stream/Event_DownloadTerminal_Open01.bfstm",          NULL,  78.0f, 165.0f, 0.54f, 0.0f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_TERM_OPEN_FIRST]    = {"Sound/Resource/Stream/Event_DownloadTerminal_OpenFirst01.bfstm",     NULL,  74.0f, 160.0f, 0.56f, 0.0f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_TERM_OPEN_LONG]     = {"Sound/Resource/Stream/Event_DownloadTerminalOpen07.bfstm",           NULL,  82.0f, 185.0f, 0.50f, 0.9f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_TERM_ACTIVATE]      = {"Sound/Resource/Stream/Event_DownloadTerminal_ActivateSet01.bfstm",   NULL, 125.0f, 240.0f, 0.44f, 0.0f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_TERM_DRIP]          = {"Sound/Resource/Stream/Event_DownloadDripCatch03.bfstm",              NULL, 105.0f, 245.0f, 0.68f, 1.8f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_TERM_CLOSE]         = {"Sound/Resource/Stream/Event_DownloadTerminal_Close01.bfstm",         NULL,  72.0f, 155.0f, 0.48f, 0.0f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_TERM_CLOSE_FIRST]   = {"Sound/Resource/Stream/Event_DownloadTerminal_CloseFirst01.bfstm",    NULL,  72.0f, 155.0f, 0.48f, 0.0f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_TERM_CLOSE_END]     = {"Sound/Resource/Stream/Event_DownloadTerminal_CloseEnd01.bfstm",      NULL,  85.0f, 170.0f, 0.40f, 0.0f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_MAP_PREDOWNLOAD]    = {"Sound/Resource/Stream/Sys_Map_PreDownload.bfstm",                    NULL, 140.0f, 275.0f, 0.38f, 1.5f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_PRIEST_MARK]        = {"Sound/Resource/Stream/Event_DungeonPriest_MarkActive02.bfstm",       NULL, 120.0f, 245.0f, 0.44f, 0.0f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_PRIEST_BREAK]       = {"Sound/Resource/Stream/Event_DungeonPriest_Break03.bfstm",            NULL,  92.0f, 260.0f, 0.68f, 0.0f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_PRIEST_BREAK_LARGE] = {"Sound/Resource/Stream/Event_DungeonPriestLarge_Break01.bfstm",       NULL,  84.0f, 250.0f, 0.70f, 0.0f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_PRIEST_PROOF]       = {"Sound/Resource/Stream/Event_DungeonPriest_ProofOut03.bfstm",         NULL,  96.0f, 215.0f, 0.72f, 1.6f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_PRIEST_VANISH]      = {"Sound/Resource/Stream/Event_DungeonPriest_Vanish04.bfstm",           NULL, 118.0f, 235.0f, 0.36f, 1.4f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_PRIEST_VANISH_LARGE]= {"Sound/Resource/Stream/Event_DungeonPriestLarge_Vanish02.bfstm",      NULL, 115.0f, 230.0f, 0.36f, 1.4f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_WARP_DECIDE]        = {"Sound/Resource/Stream/WarpPoint_DecideToHere.bfstm",                 NULL, 130.0f, 260.0f, 0.42f, 2.0f,  1, DS_CERE_GLOW_WARP},
    [DS_CERE_WARP_IN]            = {"Sound/Resource/Stream/Event_Demo_MapWarpIn.bfstm",                   NULL,  88.0f, 210.0f, 0.64f, 2.8f,  1, DS_CERE_GLOW_WARP},
    [DS_CERE_WARP_OUT]           = {"Sound/Resource/Stream/Event_Demo_MapWarpOut.bfstm",                  NULL,  92.0f, 215.0f, 0.64f, 2.6f, -1, DS_CERE_GLOW_WARP},
    [DS_CERE_WARP_GODDESS]       = {"Sound/Resource/Stream/Event_Demo_GoddessWarpOut.bfstm",              NULL,  94.0f, 220.0f, 0.60f, 2.4f, -1, DS_CERE_GLOW_WARP},
    [DS_CERE_WARP_IN_TRIAL]      = {"Sound/Resource/Stream/Event_Demo_MapWarpIn_Endurance.bfstm",         NULL,  88.0f, 210.0f, 0.64f, 2.8f,  1, DS_CERE_GLOW_WARP},
    [DS_CERE_WARP_OUT_TRIAL]     = {"Sound/Resource/Stream/Event_Demo_MapWarpOut_Endurance.bfstm",        NULL,  92.0f, 215.0f, 0.64f, 2.6f, -1, DS_CERE_GLOW_WARP},
    [DS_CERE_WARP_BORDER]        = {"Sound/Resource/Stream/Event_Warpin_LightBorder.bfstm",               NULL, 108.0f, 235.0f, 0.50f, 2.2f,  0, DS_CERE_GLOW_WARP},
    // Goddess Statue / Horned Statue Heart & Stamina Vessel
    [DS_CERE_GODDESS_SHINE]      = {"Sound/Resource/Stream/Event_GoddesShine01.bfstm",                    NULL, 110.0f, 230.0f, 0.52f, 1.5f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_VESSEL_FALL]        = {"Sound/Resource/Stream/Event_Utsuwa_Falling.bfstm",                   NULL,  98.0f, 215.0f, 0.62f, 1.4f, -1, DS_CERE_GLOW_ORB},
    [DS_CERE_DEMON_AUREOLE]      = {"Sound/Resource/Stream/Event_DemonStatue_Aureole.bfstm",              NULL,  78.0f, 175.0f, 0.54f, 1.2f,  0, DS_CERE_GLOW_ORB},
    // Sheikah Tower Rise & Shrine Emergence
    [DS_CERE_TOWER_QUAKE]        = {"Sound/Resource/Stream/Event_Demo004_0_MapTowerQuake01.bfstm",        NULL,  58.0f, 130.0f, 0.68f, 0.0f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_TOWER_ACTIVATE]     = {"Sound/Resource/Stream/Event_MapTower_Activate.bfstm",                NULL,  84.0f, 195.0f, 0.58f, 1.3f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_TOWER_EMBLEM]       = {"Sound/Resource/Stream/Event_MapTowerFirst_EmblemShining.bfstm",      NULL, 116.0f, 240.0f, 0.46f, 1.6f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_TOWER_WING]         = {"Sound/Resource/Stream/Event_MapTowerWingBefore_Open.bfstm",          NULL,  72.0f, 160.0f, 0.54f, 0.0f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_SHRINE_APPEAR]      = {"Sound/Resource/Stream/Event_DungeonAppearance01.bfstm",              NULL,  64.0f, 145.0f, 0.66f, 0.0f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_SHRINE_APPEAR_CHAMP]= {"Sound/Resource/Stream/Event_DungeonAppearance_Champion.bfstm",       NULL,  64.0f, 145.0f, 0.66f, 0.0f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_SHRINE_APPEAR_WATER]= {"Sound/Resource/Stream/Event_DungeonAppearance_ChampionWater.bfstm",  NULL,  68.0f, 155.0f, 0.64f, 1.2f,  0, DS_CERE_GLOW_SHEIKAH},
    // Shrine Elevators
    [DS_CERE_ELEV_LIGHT]         = {"Sound/Resource/Stream/Event_EntranceElevator_Light01.bfstm",         NULL, 118.0f, 235.0f, 0.42f, 1.4f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_ELEV_MOVE1]         = {"Sound/Resource/Stream/Event_EntranceElevator_Move01.bfstm",          NULL,  66.0f, 140.0f, 0.50f, 0.0f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_ELEV_MOVE2]         = {"Sound/Resource/Stream/Event_EntranceElevator_Move02.bfstm",          NULL,  66.0f, 140.0f, 0.50f, 0.0f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_START_ELEV_ARRIVE]  = {"Sound/Resource/Stream/Event_StartPointElevator_Arrival01.bfstm",     NULL,  74.0f, 165.0f, 0.52f, 0.0f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_START_ELEV_DOWN]    = {"Sound/Resource/Stream/Event_StartPointElevator_Down01.bfstm",        NULL,  66.0f, 140.0f, 0.48f, 0.0f,  0, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_START_ELEV_UP]      = {"Sound/Resource/Stream/Event_StartPointElevator_Up01.bfstm",          NULL,  68.0f, 145.0f, 0.48f, 0.0f,  0, DS_CERE_GLOW_SHEIKAH},
    // Master Sword Pull & Resonance
    [DS_CERE_MS_ENERGY]          = {"Sound/Resource/Stream/Event_MasterSwordPullout_Energy01.bfstm",      NULL,  94.0f, 225.0f, 0.68f, 2.0f,  1, DS_CERE_GLOW_ORB},
    [DS_CERE_MS_EFFECT1]         = {"Sound/Resource/Stream/Event_MasterSwordPullout_Effect01.bfstm",      NULL, 108.0f, 245.0f, 0.62f, 1.8f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_MS_EFFECT3]         = {"Sound/Resource/Stream/Event_MasterSwordPullout_Effect03.bfstm",      NULL, 102.0f, 240.0f, 0.66f, 1.8f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_MS_CANCEL]          = {"Sound/Resource/Stream/Event_MasterSwordPullout_Cancel01.bfstm",      NULL,  82.0f, 175.0f, 0.46f, 0.0f, -1, DS_CERE_GLOW_ORB},
    [DS_CERE_MS_AURA]            = {"Sound/Resource/Stream/Event_Pl_CompleteMasterSword_SwordAura.bfstm", NULL, 124.0f, 260.0f, 0.56f, 1.8f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_MS_GLOW]            = {"Sound/Resource/Stream/Event_Pl_MasterSwordGlow_S.bfstm",             NULL, 132.0f, 265.0f, 0.44f, 1.4f,  0, DS_CERE_GLOW_ORB},
    // Great Fairy, Cooking, Hestu Dance & Pouch, Horse God, Vessels, Tower & Dragon
    [DS_CERE_FAIRY_OMEN]         = {"Sound/Resource/Stream/Event_DressFairy_AppearOmen.bfstm",            NULL,  86.0f, 195.0f, 0.48f, 1.5f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_FAIRY_BUD]          = {"Sound/Resource/Stream/Event_DressFairy_Bud_Open00.bfstm",            NULL,  74.0f, 170.0f, 0.58f, 1.2f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_FAIRY_APPEAR_BGM]   = {"Sound/Resource/Stream/Event_BGM_FairyAppear.bfstm",                  NULL, 106.0f, 235.0f, 0.52f, 1.8f,  1, DS_CERE_GLOW_ORB},
    [DS_CERE_FAIRY_UP2]          = {"Sound/Resource/Stream/Event_DressFairy_Upgrade_02.bfstm",            NULL, 104.0f, 225.0f, 0.54f, 1.6f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_FAIRY_UP3]          = {"Sound/Resource/Stream/Event_DressFairy_Upgrade_03.bfstm",            NULL, 104.0f, 225.0f, 0.58f, 1.8f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_FAIRY_UP4]          = {"Sound/Resource/Stream/Event_DressFairy_Upgrade_04.bfstm",            NULL, 100.0f, 230.0f, 0.64f, 2.0f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_COOK_SUCCESS]       = {"Sound/Resource/Stream/Event_Cook_Success.bfstm",                     NULL, 128.0f, 250.0f, 0.46f, 1.6f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_COOK_GREAT]         = {"Sound/Resource/Stream/Cookset_SuccessGreat.bfstm",                   NULL, 132.0f, 265.0f, 0.52f, 2.2f,  1, DS_CERE_GLOW_ORB},
    [DS_CERE_COOK_FAIL]          = {"Sound/Resource/Stream/Cookset_Fail.bfstm",                           NULL,  72.0f, 145.0f, 0.40f, 0.8f, -1, DS_CERE_GLOW_NONE},
    [DS_CERE_HESTU_BGM]          = {"Sound/Resource/Stream/Event_BGM_KorogMinister.bfstm",                NULL, 115.0f, 255.0f, 0.58f, 3.2f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_HESTU_DANCE]        = {"Sound/Resource/Stream/Event_KorogMinister_effect.bfstm",             NULL, 112.0f, 230.0f, 0.50f, 2.2f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_POUCH_EXTEND]       = {"Sound/Resource/Stream/Sys_Pouch_Extend.bfstm",                       NULL, 120.0f, 260.0f, 0.50f, 1.8f,  1, DS_CERE_GLOW_ORB},
    [DS_CERE_HORSE_GOD_DANCE]    = {"Sound/Resource/Stream/HorseGod_ReviveDance.bfstm",                   NULL,  96.0f, 220.0f, 0.56f, 2.6f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_HORSE_GOD_OMEN]     = {"Sound/Resource/Stream/Event_HorseGod_AppearOmen.bfstm",              NULL,  78.0f, 175.0f, 0.52f, 1.2f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_HORSE_REVIVE_OMEN]  = {"Sound/Resource/Stream/Event_HorseRevival_Omen.bfstm",                NULL,  84.0f, 190.0f, 0.50f, 1.5f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_HORSE_REVIVE_START] = {"Sound/Resource/Stream/Event_HorseRevival_Start.bfstm",               NULL,  92.0f, 210.0f, 0.54f, 1.8f,  1, DS_CERE_GLOW_ORB},
    [DS_CERE_HORSE_REVIVE_END]   = {"Sound/Resource/Stream/Event_HorseRevival_End.bfstm",                 NULL, 118.0f, 245.0f, 0.52f, 1.6f,  0, DS_CERE_GLOW_ORB},
    [DS_CERE_HEART_MAX_UP]       = {"Sound/Resource/Stream/Sys_HeartMax_Up.bfstm",                        NULL, 110.0f, 240.0f, 0.54f, 1.6f,  1, DS_CERE_GLOW_ORB},
    [DS_CERE_STAMINA_MAX_UP]     = {"Sound/Resource/Stream/Sys_GambariMax_Up.bfstm",                      NULL, 118.0f, 250.0f, 0.54f, 1.8f,  1, DS_CERE_GLOW_ORB},
    [DS_CERE_HEART_MAX_DOWN]     = {"Sound/Resource/Stream/Sys_HeartMax_Down_02.bfstm",                   NULL,  70.0f, 150.0f, 0.46f, 1.2f, -1, DS_CERE_GLOW_NONE},
    [DS_CERE_EXTRA_HEART_UP]     = {"Sound/Resource/Stream/Sys_ExtraHeartUp_01.bfstm",                    NULL, 124.0f, 255.0f, 0.44f, 1.5f,  1, DS_CERE_GLOW_ORB},
    [DS_CERE_EXTRA_STAMINA_UP]   = {"Sound/Resource/Stream/Sys_ExtraGambariUp.bfstm",                     NULL, 128.0f, 260.0f, 0.44f, 1.6f,  1, DS_CERE_GLOW_ORB},
    [DS_CERE_TOWER_OPEN_BGM]     = {"Sound/Resource/Stream/Event_BGM_SheikersTowerOpen.bfstm",            NULL,  96.0f, 220.0f, 0.50f, 1.6f,  1, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_DRAGON_CLEANSE]     = {"Sound/Resource/Stream/Event_Dragon_ReleaseGrudge.bfstm",             NULL,  98.0f, 225.0f, 0.56f, 2.0f,  1, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_MEMORY_START]       = {"Sound/Resource/Stream/Event_Remember_00.bfstm",                      NULL, 116.0f, 240.0f, 0.46f, 1.8f,  1, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_MEMORY_END]         = {"Sound/Resource/Stream/Event_RememberEnd_00.bfstm",                   NULL, 116.0f, 240.0f, 0.44f, 1.8f, -1, DS_CERE_GLOW_SHEIKAH},
    [DS_CERE_MEMORY_END_LAST]    = {"Sound/Resource/Stream/Event_RememberEnd_Last.bfstm",                 NULL, 112.0f, 235.0f, 0.48f, 1.8f, -1, DS_CERE_GLOW_SHEIKAH},
};

typedef struct {
    uint8_t *env;   // 100 Hz normalized 0..255 envelope (0 = gated silent floor)
    int nbins;
    _Atomic bool ready;
    _Atomic uint64_t last_ns;
} CereData;

typedef struct {
    uint64_t hash;
    int cere_id;
} CereCoefEntry;

typedef struct {
    _Atomic int state;  // 0=free, 1=writing, 2=playing, 3=fading
    uint64_t voice;
    int cere_id;
    uint64_t start_ns;
    double bin_pos;
    double phase_lo;
    double phase_hi;
    double pan_phase;
    float env_slew;
    float prev_env;
    float fade;
} CereSlot;

static CereData g_cere[DS_CERE_COUNT];
static CereCoefEntry g_cere_coefs[CERE_COEF_MAX];
static _Atomic int g_cere_ncoefs;
static CereSlot g_cere_slots[CERE_SLOTS];

static void cere_clear_slots(void) {
    for (int i = 0; i < CERE_SLOTS; i++)
        atomic_store_explicit(&g_cere_slots[i].state, 0, memory_order_release);
    for (int i = 0; i < DS_CERE_COUNT; i++)
        atomic_store_explicit(&g_cere[i].last_ns, 0, memory_order_relaxed);
}

static uint64_t spk_coef_hash(const uint8_t *k);

static void cere_register_coef(const uint8_t coef[32], int cere_id) {
    if (cere_id < 0 || cere_id >= DS_CERE_COUNT) return;
    bool zero = true;
    for (int i = 0; i < 32; i++) if (coef[i]) { zero = false; break; }
    if (zero) return;
    uint64_t h = spk_coef_hash(coef);
    int n = atomic_load_explicit(&g_cere_ncoefs, memory_order_relaxed);
    for (int i = 0; i < n; i++) if (g_cere_coefs[i].hash == h) return;
    if (n >= CERE_COEF_MAX) return;
    g_cere_coefs[n].hash = h;
    g_cere_coefs[n].cere_id = cere_id;
    atomic_store_explicit(&g_cere_ncoefs, n + 1, memory_order_release);
}

static bool cere_commit_pcm16(const int16_t *pcm, size_t count, int rate, int cere_id) {
    if (!pcm || !count || rate <= 0 || cere_id < 0 || cere_id >= DS_CERE_COUNT) return false;
    int step = rate / CERE_ENV_HZ;
    if (step < 1) step = 1;
    int nbins = (int)((count + (size_t)step - 1) / (size_t)step);
    if (nbins < 1) nbins = 1;
    if (nbins > CERE_MAX_BINS) nbins = CERE_MAX_BINS;
    float *rms = calloc((size_t)nbins, sizeof(float));
    uint8_t *env = malloc((size_t)nbins);
    if (!rms || !env) { free(rms); free(env); return false; }
    float mx = 0.0f;
    for (int b = 0; b < nbins; b++) {
        size_t s0 = (size_t)b * (size_t)step;
        size_t s1 = s0 + (size_t)step;
        if (s1 > count) s1 = count;
        double acc = 0.0;
        for (size_t i = s0; i < s1; i++) {
            float v = (float)pcm[i] * (1.0f / 32768.0f);
            acc += (double)v * (double)v;
        }
        float r = s1 > s0 ? (float)sqrt(acc / (double)(s1 - s0)) : 0.0f;
        rms[b] = r;
        if (r > mx) mx = r;
    }
    if (mx < 1e-4f) { free(rms); free(env); return false; }
    float floor_v = mx * 0.08f;
    for (int b = 0; b < nbins; b++) {
        if (rms[b] <= floor_v) {
            env[b] = 0;
        } else {
            float norm = (rms[b] - floor_v) / (mx - floor_v);
            norm = powf(fminf(1.0f, fmaxf(0.0f, norm)), 0.72f);
            int q = (int)lroundf(norm * 255.0f);
            env[b] = (uint8_t)(q < 1 ? 1 : q > 255 ? 255 : q);
        }
    }
    free(rms);
    free(g_cere[cere_id].env);
    g_cere[cere_id].env = env;
    g_cere[cere_id].nbins = nbins;
    atomic_store_explicit(&g_cere[cere_id].ready, true, memory_order_release);
    return true;
}

static uint64_t spk_coef_hash(const uint8_t *k) {
    uint64_t h = 0xcbf29ce484222325ull;
    for (int i = 0; i < 32; i++) h = (h ^ k[i]) * 0x100000001b3ull;
    return h ? h : 1;
}

static inline float spk_rand(uint32_t *s) {
    *s = (*s) * 1664525u + 1013904223u;
    return (float)((*s) >> 8) * (1.0f / 16777216.0f);
}

static SpkSlot *spk_slot_alloc(void) {
    for (int i = 0; i < SPK_SLOTS; i++) {
        int expected = 0;
        if (atomic_compare_exchange_strong(&g_spk_slots[i].state, &expected, 1)) {
            g_spk_slots[i].epoch = atomic_load_explicit(&g_duck_epoch, memory_order_acquire);
            return &g_spk_slots[i];
        }
    }
    return NULL;
}

static void spk_clear_slots(void) {
    for (int i = 0; i < SPK_SLOTS; i++) {
        int state = atomic_load_explicit(&g_spk_slots[i].state, memory_order_acquire);
        if (state >= 2) atomic_compare_exchange_strong(&g_spk_slots[i].state, &state, 0);
    }
    for (int i = 0; i < DS_CLIP_COUNT; i++)
        atomic_store_explicit(&g_clip_last_ns[i], 0, memory_order_relaxed);
    atomic_store_explicit(&g_parry_spk_last_ns, 0, memory_order_relaxed);
    atomic_store_explicit(&g_slowmo_spk_last_ns, 0, memory_order_relaxed);
    atomic_store_explicit(&g_slowmo_enter_last_ns, 0, memory_order_relaxed);
    atomic_store_explicit(&g_spk_rain_light, 0.0f, memory_order_relaxed);
    atomic_store_explicit(&g_spk_rain_heavy, 0.0f, memory_order_relaxed);
    atomic_store_explicit(&g_spk_rain_active, false, memory_order_relaxed);
    g_spk_rain_env = 0.0f;
    g_spk_rain_lp = 0.0f;
    dualsense_speaker_set_snow(0);
    g_spk_snow_env = g_spk_snow_lp1 = g_spk_snow_lp2 = 0;
}

void dualsense_speaker_raindrop(float amp, float freq_hz) {
    if (!atomic_load_explicit(&g_spk_hw_active, memory_order_relaxed) || amp <= 1e-4f) return;
    SpkSlot *s = spk_slot_alloc();
    if (!s) return;
    s->type = SPK_VOICE_DROP;
    s->clip_id = -1;
    s->pos = 0;
    s->len = (int)(USB_RATE * 0.014);  // ~14 ms natural organic raindrop patter (0% metallic sine)
    s->gain = (amp > 1.0f ? 1.0f : amp) * 0.34f;
    s->freq = freq_hz < 1200.0f ? 1200.0f : freq_hz > 2600.0f ? 2600.0f : freq_hz;
    s->phase = 0.0f;
    s->env = 1.0f;
    s->decay = expf(-1.0f / (float)(USB_RATE * 0.0040));  // ~4.0 ms natural raindrop decay
    s->lp1 = s->lp2 = 0.0f;
    s->rng = (uint32_t)plat_now_ns() ^ 0x9e3779b9u;
    atomic_store_explicit(&s->state, 2, memory_order_release);
}

void dualsense_speaker_set_rain(float light_lvl, float heavy_lvl, bool active) {
    atomic_store_explicit(&g_spk_rain_light, light_lvl, memory_order_relaxed);
    atomic_store_explicit(&g_spk_rain_heavy, heavy_lvl, memory_order_relaxed);
    atomic_store_explicit(&g_spk_rain_active, active, memory_order_relaxed);
}

void dualsense_speaker_set_snow(float gust) {
    atomic_store_explicit(&g_spk_snow, gust, memory_order_relaxed);
}

void dualsense_speaker_step(int kind, float amp, int depth) {
    if (!atomic_load_explicit(&g_spk_hw_active, memory_order_relaxed) || amp <= 1e-4f) return;
    if (kind == DS_SPK_TACTILE_SLOWMO_ENTER && !claim_cue(&g_slowmo_spk_last_ns, plat_now_ns(), MS(600))) return;
    SpkSlot *s = spk_slot_alloc();
    if (!s) return;
    s->clip_id = -1;
    s->pos = 0;
    s->gain = amp > 1.0f ? 1.0f : amp;
    s->phase = 0.0f;
    s->phase2 = 0.0f;
    s->env = 1.0f;
    s->lp1 = s->lp2 = 0.0f;
    s->rng = (uint32_t)plat_now_ns() ^ 0x6b43a9b5u;
    switch (kind) {
    case DS_SPK_TACTILE_BOW_CREAK:
        s->type = SPK_VOICE_BOW_CREAK;
        s->len = (int)(USB_RATE * 0.040);
        s->freq = 540.0f;
        s->decay = expf(-1.0f / (float)(USB_RATE * 0.015));
        break;
    case DS_SPK_TACTILE_BOW_TWANG:
        s->type = SPK_VOICE_BOW_TWANG;
        s->len = (int)(USB_RATE * 0.110);
        s->freq = 390.0f;
        s->decay = expf(-1.0f / (float)(USB_RATE * 0.030));
        break;
    case DS_SPK_TACTILE_STEP_GRASS:
        // ~36 ms ultra-soft filtered leaf/grass swish (1400..2400 Hz, 0% sine)
        s->type = SPK_VOICE_STEP_GRASS;
        s->len = (int)(USB_RATE * 0.036);
        s->freq = 1400.0f + 1000.0f * spk_rand(&s->rng);
        s->decay = expf(-1.0f / (float)(USB_RATE * 0.013));
        break;
    case DS_SPK_TACTILE_STEP_STONE:
        // ~16 ms dry stony boot "tok" (bandpass 750..1300 Hz + brief 3.5 ms damped 520 Hz thock, 0% metallic ring)
        s->type = SPK_VOICE_STEP_STONE;
        s->len = (int)(USB_RATE * 0.016);
        s->freq = 920.0f + 380.0f * spk_rand(&s->rng);
        s->decay = expf(-1.0f / (float)(USB_RATE * 0.0035));
        break;
    case DS_SPK_TACTILE_STEP_WOOD:
        // ~28 ms warm hollow plank knock (damped 420 + 680 Hz hollow body decaying in 9 ms + dry wood grain)
        s->type = SPK_VOICE_STEP_WOOD;
        s->len = (int)(USB_RATE * 0.028);
        s->freq = 420.0f;
        s->decay = expf(-1.0f / (float)(USB_RATE * 0.0090));
        break;
    case DS_SPK_TACTILE_STEP_METAL:
        // ~45 ms steel clang (the ONLY ground surface with metallic sine harmonics)
        s->type = SPK_VOICE_STEP_METAL;
        s->len = (int)(USB_RATE * 0.045);
        s->freq = 1120.0f;
        s->decay = expf(-1.0f / (float)(USB_RATE * 0.012));
        break;
    case DS_SPK_TACTILE_STEP_WATER:
        s->type = SPK_VOICE_STEP_WATER;
        s->len = (int)(USB_RATE * (.045 + .020 * depth));
        s->freq = 1100.0f + 1100.0f * spk_rand(&s->rng) + (2 - depth) * 260;
        s->decay = expf(-1.0f / (USB_RATE * (.014f + .008f * depth)));
        break;
    case DS_SPK_TACTILE_STEP_SOIL:
    case DS_SPK_TACTILE_STEP_CLOTH:
        s->type = kind == DS_SPK_TACTILE_STEP_SOIL ? SPK_VOICE_STEP_SOIL : SPK_VOICE_STEP_CLOTH;
        s->len = (int)(USB_RATE * .055);
        s->freq = 520 + 90 * spk_rand(&s->rng);
        s->decay = expf(-1.0f / (USB_RATE * .011f));
        break;
    case DS_SPK_TACTILE_THUNDER:
        s->type = SPK_VOICE_THUNDER;
        s->len = (int)(USB_RATE * .28);
        s->decay = expf(-1.0f / (USB_RATE * .075f));
        break;
    case DS_SPK_TACTILE_STEP_SAND:
        // ~58 ms dry granular sand swish (high-mid filtered noise 1800..3400 Hz, soft 12 ms rise, 0% sine!)
        s->type = SPK_VOICE_STEP_SAND;
        s->len = (int)(USB_RATE * 0.058);
        s->freq = 2200.0f + 1200.0f * spk_rand(&s->rng);
        s->decay = expf(-1.0f / (float)(USB_RATE * 0.020));
        break;
    case DS_SPK_TACTILE_STEP_SNOW:
        // ~54 ms crisp powdery snow crunch (2-burst micro-crunch modulated filtered noise 1300..2600 Hz, 0% sine!)
        s->type = SPK_VOICE_STEP_SNOW;
        s->len = (int)(USB_RATE * 0.054);
        s->freq = 1700.0f + 900.0f * spk_rand(&s->rng);
        s->decay = expf(-1.0f / (float)(USB_RATE * 0.019));
        break;
    case DS_SPK_TACTILE_STEP_ICE:
        // ~36 ms crisp brittle ice crackle (2400..4200 Hz filtered noise with crisp onset, 0% metallic sine!)
        s->type = SPK_VOICE_STEP_ICE;
        s->len = (int)(USB_RATE * 0.036);
        s->freq = 2900.0f + 1300.0f * spk_rand(&s->rng);
        s->decay = expf(-1.0f / (float)(USB_RATE * 0.011));
        break;
    case DS_SPK_TACTILE_STEP_BONE:
        // ~26 ms dry hollow skeletal double-clack filtered burst (1100..2200 Hz, 0% metallic sine!)
        s->type = SPK_VOICE_STEP_BONE;
        s->len = (int)(USB_RATE * 0.026);
        s->freq = 1500.0f + 700.0f * spk_rand(&s->rng);
        s->decay = expf(-1.0f / (float)(USB_RATE * 0.0085));
        break;
    case DS_SPK_TACTILE_BLOCK:
    case DS_SPK_TACTILE_PROTECTION: {
        bool protection = kind == DS_SPK_TACTILE_PROTECTION;
        s->type = SPK_VOICE_BLOCK;
        s->freq = protection ? 440.0f : 570.0f;
        s->len = (int)(USB_RATE * (protection ? .095 : .055));
        s->decay = expf(-1.0f / (USB_RATE * (protection ? .022f : .012f)));
        break;
    }
    case DS_SPK_TACTILE_PARRY:
        // ~170 ms crisp, noble, ringing steel parry clang + shimmer (760 + 1320 + 2180 Hz + 2 ms impact click)
        s->type = SPK_VOICE_PARRY;
        s->len = (int)(USB_RATE * 0.170);
        s->freq = 760.0f;
        s->decay = expf(-1.0f / (float)(USB_RATE * 0.052));
        break;
    case DS_SPK_TACTILE_SLOWMO_ENTER:
        // ~280 ms time-warp "whoosh" downward sweep + crystalline fifth chime on Bullet Time / Flurry Rush entry
        s->type = SPK_VOICE_SLOWMO_ENTER;
        s->len = (int)(USB_RATE * 0.280);
        s->freq = 920.0f;
        s->decay = expf(-1.0f / (float)(USB_RATE * 0.105));
        break;
    case DS_SPK_TACTILE_BREAK:
        s->type = SPK_VOICE_BREAK;
        s->len = (int)(USB_RATE * 0.095);
        s->freq = 1350.0f;
        s->decay = expf(-1.0f / (float)(USB_RATE * 0.025));
        break;
    case DS_SPK_TACTILE_GLIDER:
        s->type = SPK_VOICE_GLIDER;
        s->len = (int)(USB_RATE * 0.075);
        s->freq = 620.0f;
        s->decay = expf(-1.0f / (float)(USB_RATE * 0.022));
        break;
    default:
        atomic_store_explicit(&s->state, 0, memory_order_release);
        return;
    }
    if (depth != 2 && kind != DS_SPK_TACTILE_STEP_WATER) {
        float stretch = depth == 3 ? 1.20f : .80f;
        s->len = (int)lroundf(s->len * stretch);
        s->decay = powf(s->decay, 1.0f / stretch);
    }
    atomic_store_explicit(&s->state, 2, memory_order_release);
}

void dualsense_speaker_tactile(int kind, float amp) { dualsense_speaker_step(kind, amp, 2); }

void dualsense_speaker_play_clip(int clip_id, float gain) {
    if (!atomic_load_explicit(&g_spk_hw_active, memory_order_relaxed) ||
        clip_id < 0 || clip_id >= DS_CLIP_COUNT || gain <= 1e-4f) return;
    // Deduplicate triggers arriving from both music_voice_set and dualsense_fx_sounds within 60 ms
    if (!claim_cue(&g_clip_last_ns[clip_id], plat_now_ns(), MS(60))) return;

    // Respect shrine_sensor_volume setting for the Sheikah Sensor beep
#ifdef SW_RUNTIME
    if (clip_id == DS_CLIP_SENSOR) {
        gain *= shrine_sensor_gain(g_settings.shrine_sensor_volume);
        if (gain <= 1e-4f) return;
    }
#endif

    if (atomic_load_explicit(&g_clips[clip_id].ready, memory_order_acquire) && g_clips[clip_id].pcm && g_clips[clip_id].len > 0) {
        SpkSlot *s = spk_slot_alloc();
        if (!s) return;
        s->type = SPK_VOICE_CLIP;
        s->clip_id = clip_id;
        s->pos = 0;
        s->len = g_clips[clip_id].len;
        s->gain = gain > 1.2f ? 1.2f : gain;
        atomic_store_explicit(&s->state, 2, memory_order_release);
        return;
    }
    // Procedural tactile fallbacks for Category A clips when RomFS clips aren't loaded
    if (clip_id == DS_CLIP_BOW_RELEASE) dualsense_speaker_tactile(DS_SPK_TACTILE_BOW_TWANG, gain);
    else if (clip_id == DS_CLIP_WEAPON_BREAK) dualsense_speaker_tactile(DS_SPK_TACTILE_BREAK, gain);
    else if (clip_id == DS_CLIP_GLIDER_OPEN) dualsense_speaker_tactile(DS_SPK_TACTILE_GLIDER, gain);
    else if (clip_id == DS_CLIP_PARRY) dualsense_speaker_tactile(DS_SPK_TACTILE_PARRY, gain);
    else if (clip_id == DS_CLIP_SOIL || clip_id == DS_CLIP_MUD) dualsense_speaker_tactile(DS_SPK_TACTILE_STEP_SOIL, gain);
    else if (clip_id == DS_CLIP_CLOTH) dualsense_speaker_tactile(DS_SPK_TACTILE_STEP_CLOTH, gain);
    else if (clip_id >= DS_CLIP_THUNDER_1 && clip_id <= DS_CLIP_LIGHTNING_CRACK)
        dualsense_speaker_tactile(DS_SPK_TACTILE_THUNDER, gain);
    else if (clip_id == DS_CLIP_WATER_SHALLOW_1 || clip_id == DS_CLIP_WATER_SHALLOW_2 || clip_id == DS_CLIP_WATER_OUT)
        dualsense_speaker_step(DS_SPK_TACTILE_STEP_WATER, gain, 1);
    else if (clip_id == DS_CLIP_WATER_DEEP_1 || clip_id == DS_CLIP_WATER_SWIM_1 || clip_id == DS_CLIP_WATER_SWIM_2)
        dualsense_speaker_step(DS_SPK_TACTILE_STEP_WATER, gain, 2);
    else if (clip_id == DS_CLIP_WATER_DEEP_2 || clip_id == DS_CLIP_WATER_IN)
        dualsense_speaker_step(DS_SPK_TACTILE_STEP_WATER, gain, 3);
    else if (clip_id == DS_CLIP_SNOW_SHALLOW_L || clip_id == DS_CLIP_SNOW_SHALLOW_R)
        dualsense_speaker_step(DS_SPK_TACTILE_STEP_SNOW, gain, 1);
    else if (clip_id == DS_CLIP_SNOW_L || clip_id == DS_CLIP_SNOW_R)
        dualsense_speaker_step(DS_SPK_TACTILE_STEP_SNOW, gain, 2);
    else if (clip_id == DS_CLIP_SNOW_HEAVY_L || clip_id == DS_CLIP_SNOW_HEAVY_R)
        dualsense_speaker_step(DS_SPK_TACTILE_STEP_SNOW, gain, 3);
    else if (clip_id == DS_CLIP_ICE_L || clip_id == DS_CLIP_ICE_R)
        dualsense_speaker_tactile(DS_SPK_TACTILE_STEP_ICE, gain);
    else if (clip_id == DS_CLIP_SAND_L || clip_id == DS_CLIP_SAND_R)
        dualsense_speaker_step(DS_SPK_TACTILE_STEP_SAND, gain, 2);
    else if (clip_id == DS_CLIP_SAND_HEAVY_L || clip_id == DS_CLIP_SAND_HEAVY_R)
        dualsense_speaker_step(DS_SPK_TACTILE_STEP_SAND, gain, 3);
    else if (clip_id == DS_CLIP_GRASS_L || clip_id == DS_CLIP_GRASS_R)
        dualsense_speaker_tactile(DS_SPK_TACTILE_STEP_GRASS, gain);
    else if (clip_id == DS_CLIP_STONE_L || clip_id == DS_CLIP_STONE_R)
        dualsense_speaker_tactile(DS_SPK_TACTILE_STEP_STONE, gain);
    else if (clip_id == DS_CLIP_WOOD_L || clip_id == DS_CLIP_WOOD_R)
        dualsense_speaker_step(DS_SPK_TACTILE_STEP_WOOD, gain, 2);
    else if (clip_id == DS_CLIP_METAL_L || clip_id == DS_CLIP_METAL_R)
        dualsense_speaker_step(DS_SPK_TACTILE_STEP_METAL, gain, 2);
    else if (clip_id == DS_CLIP_BONE_1 || clip_id == DS_CLIP_BONE_2)
        dualsense_speaker_tactile(DS_SPK_TACTILE_STEP_BONE, gain);
    else if (clip_id == DS_CLIP_SLOWMO_ENTER)
        dualsense_speaker_tactile(DS_SPK_TACTILE_SLOWMO_ENTER, gain);
}

void ds_speaker_render_bus(float *out_mono, int n, double rate, bool allow_audio, float master_gain) {
    static uint32_t render_epoch;
    uint32_t epoch = atomic_load_explicit(&g_duck_epoch, memory_order_acquire);
    if (render_epoch != epoch) {
        // A paused audio device can skip the entire fade. Discard old filter tails on its own thread.
        g_spk_rain_env = g_spk_rain_lp = 0;
        g_spk_snow_env = g_spk_snow_lp1 = g_spk_snow_lp2 = 0;
        g_spk_hpf_inited = false;
        render_epoch = epoch;
    }
    if (!g_spk_hpf_inited) {
        ds_hpf350_init(&g_spk_hpf, rate);
        g_spk_hpf_inited = true;
    }
    bool active = allow_audio && master_gain > 1e-4f;
    float rain_l = atomic_load_explicit(&g_spk_rain_light, memory_order_relaxed);
    float rain_h = atomic_load_explicit(&g_spk_rain_heavy, memory_order_relaxed);
    bool rain_on = active && atomic_load_explicit(&g_spk_rain_active, memory_order_relaxed);
    float rain_tgt = rain_on ? fminf(1.0f, 0.025f * rain_l + 0.050f * rain_h) : 0.0f;
    // Snow weather wind stays on main speakers + VCM palm breeze + RGB (never synthetic white-noise hiss on 20 mm speaker).
    float snow_tgt = 0.0f;
    (void)g_spk_snow;
    // Smooth ~100 ms fade for rain whisper (clean fade-out on indoor/pause/menu/cutscene/unfocus)
    float k_rain = 1.0f - expf(-1.0f / (float)(rate * 0.100));
    float dt = (float)(1.0 / rate);

    for (int i = 0; i < n; i++) {
        float sum = 0.0f;
        // 1. Delicate high-passed rain whisper bus (soft ambient texture, never harsh white-noise hiss)
        g_spk_rain_env += (rain_tgt - g_spk_rain_env) * k_rain;
        if (g_spk_rain_env > 1e-4f) {
            float wn = spk_rand(&g_spk_rng) * 2.0f - 1.0f;
            g_spk_rain_lp += (wn - g_spk_rain_lp) * 0.18f;
            sum += g_spk_rain_lp * g_spk_rain_env;
        }
        g_spk_snow_env += (snow_tgt - g_spk_snow_env) * k_rain;
        if (g_spk_snow_env > 1e-4f) {
            float wn = spk_rand(&g_spk_rng) * 2 - 1;
            g_spk_snow_lp1 += (wn - g_spk_snow_lp1) * .12f;
            g_spk_snow_lp2 += (g_spk_snow_lp1 - g_spk_snow_lp2) * .12f;
            sum += .055f * g_spk_snow_lp2 * g_spk_snow_env;
        }
        // 2. Polyphonic 8-slot lock-free clip & procedural mixer
        for (int k = 0; k < SPK_SLOTS; k++) {
            SpkSlot *s = &g_spk_slots[k];
            int st = atomic_load_explicit(&s->state, memory_order_acquire);
            if (st == 2) {
                s->pos = 0;
                atomic_store_explicit(&s->state, 3, memory_order_relaxed);
                st = 3;
            }
            if (st != 3) continue;
            if (!active || s->epoch != epoch || s->pos >= s->len) {
                atomic_store_explicit(&s->state, 0, memory_order_release);
                continue;
            }
            float sample = 0.0f;
            if (s->type == SPK_VOICE_CLIP) {
                const SpkClip *c = &g_clips[s->clip_id];
                if (c->pcm && s->pos < c->len) sample = c->pcm[s->pos] * s->gain;
                else {
                    atomic_store_explicit(&s->state, 0, memory_order_release);
                    continue;
                }
            } else {
                float t = (float)s->pos * dt;
                float wn = spk_rand(&s->rng) * 2.0f - 1.0f;
                switch (s->type) {
                case SPK_VOICE_DROP: {
                    // Natural soft raindrop patter on grass/earth (1-pole 6 dB/oct LP noise, 0% metallic sine ring)
                    float k = 1.0f - expf(-(float)TAU * s->freq * dt);
                    s->lp1 += (wn - s->lp1) * k;
                    float atk = t < 0.0008f ? (t / 0.0008f) : 1.0f;
                    sample = s->gain * atk * s->env * s->lp1 * 2.6f;
                    break;
                }
                case SPK_VOICE_BOW_CREAK: {
                    float mod = 0.5f + 0.5f * sinf((float)TAU * 95.0f * t);
                    s->phase += (float)TAU * (s->freq + 120.0f * mod) * dt;
                    sample = s->gain * s->env * (0.35f * sinf(s->phase) + 0.30f * wn * mod);
                    break;
                }
                case SPK_VOICE_BOW_TWANG: {
                    float f = s->freq * (1.0f + 0.14f * s->env);
                    s->phase += (float)TAU * f * dt;
                    float snap = s->pos < (int)(rate * 0.0025) ? wn * 0.8f : 0.0f;
                    sample = s->gain * s->env * (0.55f * sinf(s->phase) + 0.25f * sinf(2.0f * s->phase) +
                                                 0.12f * sinf(3.0f * s->phase) + snap);
                    break;
                }
                case SPK_VOICE_STEP_SOIL:
                case SPK_VOICE_STEP_CLOTH: {
                    bool soil = s->type == SPK_VOICE_STEP_SOIL;
                    s->lp1 += (wn - s->lp1) * (soil ? .22f : .11f);
                    s->lp2 += (s->lp1 - s->lp2) * .16f;
                    float body = soil ? .24f * sinf((float)TAU * s->freq * t) : 0;
                    float atk = fminf(1, t / (soil ? .002f : .007f));
                    sample = s->gain * s->env * atk * (2 * s->lp2 + body);
                    break;
                }
                case SPK_VOICE_THUNDER: {
                    // Crisp short thunderclap crack + brief damped roll (avoiding long windy rumble on the 20 mm speaker)
                    s->lp1 += (wn - s->lp1) * (.22f + .38f * s->env);
                    s->lp2 += (s->lp1 - s->lp2) * .20f;
                    float crack = t < .018f ? (1.0f - t / .018f) * wn * .65f : 0.0f;
                    sample = s->gain * fminf(1, t / .002f) * (s->env * (s->lp1 - .35f * s->lp2) + crack);
                    break;
                }
                case SPK_VOICE_STEP_GRASS: {
                    // Ultra-soft filtered leaf/grass swish (1400..2400 Hz bandpass noise, 0% sine)
                    float k_hi = 1.0f - expf(-(float)TAU * s->freq * dt);
                    float k_lo = 1.0f - expf(-(float)TAU * 1100.0f * dt);
                    s->lp1 += (wn - s->lp1) * k_hi;
                    s->lp2 += (s->lp1 - s->lp2) * k_lo;
                    float bp = s->lp1 - s->lp2;
                    float atk = t < 0.007f ? (t / 0.007f) : 1.0f;
                    sample = s->gain * atk * s->env * bp * 3.4f;
                    break;
                }
                case SPK_VOICE_STEP_STONE: {
                    // Dry stony boot "tok": bandpass noise 750..1300 Hz + brief 3.5 ms damped 520 Hz dry thock (ZERO metallic ring!)
                    float k_hi = 1.0f - expf(-(float)TAU * s->freq * dt);
                    float k_lo = 1.0f - expf(-(float)TAU * 750.0f * dt);
                    s->lp1 += (wn - s->lp1) * k_hi;
                    s->lp2 += (s->lp1 - s->lp2) * k_lo;
                    float bp = s->lp1 - s->lp2;
                    s->phase += (float)TAU * 520.0f * dt;
                    float thock = 0.25f * sinf(s->phase);
                    float atk = t < 0.0005f ? (t / 0.0005f) : 1.0f;
                    sample = s->gain * atk * s->env * (bp * 2.8f + thock);
                    break;
                }
                case SPK_VOICE_STEP_WOOD: {
                    // Warm hollow plank knock: damped 420 + 680 Hz hollow resonance decaying in 9 ms + dry wood-grain noise
                    float k_hi = 1.0f - expf(-(float)TAU * 1400.0f * dt);
                    float k_lo = 1.0f - expf(-(float)TAU * 500.0f * dt);
                    s->lp1 += (wn - s->lp1) * k_hi;
                    s->lp2 += (s->lp1 - s->lp2) * k_lo;
                    float wood_n = (s->lp1 - s->lp2) * expf(-t / 0.0040f) * 1.9f;
                    s->phase += (float)TAU * s->freq * dt;
                    float hollow = 0.50f * sinf(s->phase) + 0.28f * sinf((680.0f / 420.0f) * s->phase);
                    float atk = t < 0.0008f ? (t / 0.0008f) : 1.0f;
                    sample = s->gain * atk * (s->env * hollow + wood_n);
                    break;
                }
                case SPK_VOICE_STEP_METAL: {
                    // Ringing steel step (ONLY ground material with metallic sine harmonics)
                    s->phase += (float)TAU * s->freq * dt;
                    sample = s->gain * s->env * (0.60f * sinf(s->phase) + 0.35f * sinf(1.74f * s->phase));
                    break;
                }
                case SPK_VOICE_STEP_WATER: {
                    // Fallback water splash (used only when RomFS native water clips aren't loaded):
                    // droplet-modulated 2-pole splash burst, avoiding flat maraca-like white noise.
                    float k = 1.0f - expf(-(float)TAU * s->freq * dt);
                    s->lp1 += (wn - s->lp1) * k;
                    s->lp2 += (s->lp1 - s->lp2) * (k * 0.55f);
                    float atk = t < 0.004f ? (t / 0.004f) : 1.0f;
                    float ripple = 0.55f + 0.45f * sinf((float)TAU * 38.0f * t);
                    sample = s->gain * atk * s->env * ripple * (s->lp1 - 0.35f * s->lp2) * 3.1f;
                    break;
                }
                case SPK_VOICE_STEP_SAND: {
                    // Dry granular sand swish: high-mid filtered noise 1800..3400 Hz with soft 12 ms rise, 0% sine!
                    float k_hi = 1.0f - expf(-(float)TAU * s->freq * dt);
                    float k_lo = 1.0f - expf(-(float)TAU * 1600.0f * dt);
                    s->lp1 += (wn - s->lp1) * k_hi;
                    s->lp2 += (s->lp1 - s->lp2) * k_lo;
                    float bp = s->lp1 - s->lp2;
                    float atk = t < 0.012f ? (t / 0.012f) : 1.0f;
                    sample = s->gain * atk * s->env * bp * 3.4f;
                    break;
                }
                case SPK_VOICE_STEP_SNOW: {
                    // Crisp powdery snow crunch: 2-burst micro-crunch modulated filtered noise 1300..2600 Hz, 0% sine!
                    float k_hi = 1.0f - expf(-(float)TAU * s->freq * dt);
                    float k_lo = 1.0f - expf(-(float)TAU * 1150.0f * dt);
                    s->lp1 += (wn - s->lp1) * k_hi;
                    s->lp2 += (s->lp1 - s->lp2) * k_lo;
                    float bp = s->lp1 - s->lp2;
                    float u = .054f * (float)s->pos / s->len;
                    float b1 = u < .022f ? sinf((float)PI * u / .022f) : 0.0f;
                    float b2 = u >= .016f ? .85f * sinf((float)PI * (u - .016f) / .038f) : 0.0f;
                    float mod = fmaxf(b1, b2);
                    sample = s->gain * (0.25f * s->env + 0.75f * mod) * bp * 3.5f;
                    break;
                }
                case SPK_VOICE_STEP_ICE: {
                    // Crisp brittle ice crackle: 2400..4200 Hz filtered noise with sharp brittle onset, 0% metallic sine!
                    float k_hi = 1.0f - expf(-(float)TAU * s->freq * dt);
                    float k_lo = 1.0f - expf(-(float)TAU * 2200.0f * dt);
                    s->lp1 += (wn - s->lp1) * k_hi;
                    s->lp2 += (s->lp1 - s->lp2) * k_lo;
                    float bp = s->lp1 - s->lp2;
                    float atk = t < 0.0012f ? (t / 0.0012f) : 1.0f;
                    float crack = t < 0.006f ? 1.45f : 1.0f;
                    sample = s->gain * atk * crack * s->env * bp * 3.5f;
                    break;
                }
                case SPK_VOICE_STEP_BONE: {
                    // Dry hollow skeletal double-clack filtered burst 1100..2200 Hz, 0% metallic sine!
                    float k_hi = 1.0f - expf(-(float)TAU * s->freq * dt);
                    float k_lo = 1.0f - expf(-(float)TAU * 950.0f * dt);
                    s->lp1 += (wn - s->lp1) * k_hi;
                    s->lp2 += (s->lp1 - s->lp2) * k_lo;
                    float bp = s->lp1 - s->lp2;
                    float c1 = (t < 0.010f) ? expf(-t / 0.0026f) : 0.0f;
                    float c2 = (t >= 0.010f) ? 0.85f * expf(-(t - 0.010f) / 0.0040f) : 0.0f;
                    float atk = t < 0.0006f ? (t / 0.0006f) : 1.0f;
                    sample = s->gain * atk * (c1 + c2) * bp * 4.0f;
                    break;
                }
                case SPK_VOICE_BLOCK: {
                    s->lp1 += .22f * (wn - s->lp1);
                    s->phase += (float)TAU * s->freq * dt;
                    sample = s->gain * s->env * fminf(1, t / .001f) * (.45f * sinf(s->phase) + s->lp1);
                    break;
                }
                case SPK_VOICE_PARRY: {
                    // Crisp, noble, ringing steel parry clang + shimmer (760 + 1320 + 2180 Hz + 2 ms impact click)
                    s->phase += (float)TAU * s->freq * dt;
                    float click = t < 0.002f ? wn * (1.0f - t / 0.002f) * 0.70f : 0.0f;
                    float shim = expf(-t / 0.032f);
                    float body = 0.44f * sinf(s->phase) +
                                 0.32f * sinf((1320.0f / 760.0f) * s->phase) +
                                 0.24f * shim * sinf((2180.0f / 760.0f) * s->phase);
                    sample = s->gain * (s->env * body + click);
                    break;
                }
                case SPK_VOICE_SLOWMO_ENTER: {
                    // ~280 ms pure airy downward-swept time-dilation whoosh (0% electronic sine chime/beep)
                    float f_lp = 460.0f + 780.0f * expf(-t / 0.095f);
                    float k_lp = 1.0f - expf(-(float)TAU * f_lp * dt);
                    s->lp1 += (wn - s->lp1) * k_lp;
                    float k_lo = 1.0f - expf(-(float)TAU * 320.0f * dt);
                    s->lp2 += (s->lp1 - s->lp2) * k_lo;
                    float bp = s->lp1 - 0.45f * s->lp2;
                    float atk = t < 0.026f ? (t / 0.026f) : 1.0f;
                    sample = s->gain * atk * expf(-t / 0.115f) * bp * 2.4f;
                    break;
                }
                case SPK_VOICE_BREAK: {
                    s->phase += (float)TAU * s->freq * dt;
                    sample = s->gain * s->env * (0.65f * wn + 0.35f * sinf(s->phase));
                    break;
                }
                case SPK_VOICE_GLIDER: {
                    float env2 = sinf((float)PI * (float)s->pos / (float)(s->len > 1 ? s->len : 1));
                    s->phase += (float)TAU * s->freq * dt;
                    sample = s->gain * env2 * (0.55f * wn + 0.25f * sinf(s->phase));
                    break;
                }
                default:
                    break;
                }
                s->env *= s->decay;
            }
            s->pos++;
            if (s->pos >= s->len) atomic_store_explicit(&s->state, 0, memory_order_release);
            sum += sample;
        }
        // 3. 350 Hz 2nd-order Butterworth HPF + generous headroom soft limiter (never clips even at 100%)
        float filtered = ds_hpf350_process(&g_spk_hpf, sum);
        float out = active ? (0.55f * tanhf((filtered * master_gain) / 0.55f)) : 0.0f;
        out_mono[i] = isfinite(out) ? out : 0.0f;
    }
}

static inline uint16_t bars_rd16(const uint8_t *p, bool be) {
    return be ? (uint16_t)((p[0] << 8) | p[1]) : (uint16_t)(p[0] | (p[1] << 8));
}
static inline uint32_t bars_rd32(const uint8_t *p, bool be) {
    return be ? ((uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3])
              : ((uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24);
}
static inline int32_t bars_rd32i(const uint8_t *p, bool be) { return (int32_t)bars_rd32(p, be); }

static void spk_register_coef_entry(const uint8_t coef_le[32], int clip_id, int duck_class) {
    uint64_t h = spk_coef_hash(coef_le);
    int cur = atomic_load_explicit(&g_spk_ncoefs, memory_order_relaxed);
    for (int j = 0; j < cur; j++)
        if (g_spk_coefs[j].hash == h) return;
    if (cur < SPK_COEF_MAX) {
        g_spk_coefs[cur] = (SpkCoefEntry){h, clip_id, duck_class};
        atomic_store_explicit(&g_spk_ncoefs, cur + 1, memory_order_release);
    }
}

#ifdef SW_RUNTIME
// Extract all channel ADPCM coefficient hashes for a named wave in a BARS archive
static void register_bars_coefs(const uint8_t *b, size_t n, const char *name, int clip_id, int duck_class) {
    if (!b || n < 16 || memcmp(b, "BARS", 4)) return;
    bool be = (b[8] == 0xFE && b[9] == 0xFF);
    uint32_t entries = bars_rd32(b + 12, be);
    size_t pairs = 16 + (size_t)entries * 4;
    if (entries > 4096 || pairs + (size_t)entries * 8 > n) return;
    size_t want = strlen(name);
    for (uint32_t i = 0; i < entries; i++) {
        size_t amta = bars_rd32(b + pairs + i * 8, be), audio = bars_rd32(b + pairs + i * 8 + 4, be);
        if (amta + 0x1C > n || memcmp(b + amta, "AMTA", 4)) continue;
        bool abe = (b[amta + 4] == 0xFE && b[amta + 5] == 0xFF);
        size_t strg = amta + bars_rd32(b + amta + 0x18, abe);
        if (strg + 8 > n || memcmp(b + strg, "STRG", 4)) continue;
        size_t slen = bars_rd32(b + strg + 4, abe);
        if (strg + 8 + slen > n || slen < want || memcmp(b + strg + 8, name, want) || (slen > want && b[strg + 8 + want]))
            continue;
        if (audio + 0x20 > n || memcmp(b + audio, "FWAV", 4)) return;
        bool wbe = (b[audio + 4] == 0xFE && b[audio + 5] == 0xFF);
        uint16_t nsec = bars_rd16(b + audio + 0x10, wbe);
        size_t info = 0, isz = 0;
        for (uint16_t s = 0; s < nsec && s < 8; s++) {
            size_t r = audio + 0x14 + (size_t)s * 12;
            if (r + 12 > n) return;
            if (bars_rd16(b + r, wbe) == 0x7000) {
                info = audio + bars_rd32(b + r + 4, wbe);
                isz = bars_rd32(b + r + 8, wbe);
            }
        }
        if (!info || isz < 0x24 || info + isz > n || memcmp(b + info, "INFO", 4) || b[info + 8] != 2) return;
        uint32_t nch = bars_rd32(b + info + 0x1C, wbe);
        for (uint32_t c = 0; c < nch && c < 8 && 0x20 + (size_t)(c + 1) * 8 <= isz; c++) {
            int32_t rel = bars_rd32i(b + info + 0x1C + 4 + c * 8 + 4, wbe);
            if (rel < 0 || 0x1C + (size_t)rel + 16 > isz) continue;
            size_t ci = info + 0x1C + (size_t)rel;
            int32_t a = bars_rd32i(b + ci + 12, wbe);
            if (a <= 0 || ci + (size_t)a + 32 > info + isz) continue;
            uint8_t coef_le[32];
            for (int k = 0; k < 16; k++) {
                uint16_t v = bars_rd16(b + ci + (size_t)a + (size_t)k * 2, wbe);
                coef_le[k * 2] = (uint8_t)(v & 0xFF);
                coef_le[k * 2 + 1] = (uint8_t)(v >> 8);
            }
            uint64_t h = spk_coef_hash(coef_le);
            int cur = atomic_load_explicit(&g_spk_ncoefs, memory_order_relaxed);
            bool dup = false;
            for (int j = 0; j < cur; j++)
                if (g_spk_coefs[j].hash == h) { dup = true; break; }
            if (!dup && cur < SPK_COEF_MAX) {
                g_spk_coefs[cur] = (SpkCoefEntry){h, clip_id, duck_class};
                atomic_store_explicit(&g_spk_ncoefs, cur + 1, memory_order_release);
            }
        }
        return;
    }
}
#endif

static bool spk_commit_pcm16(const int16_t *pcm16, size_t count, int rate, int clip_id) {
    if (!pcm16 || rate <= 0 || count == 0) return false;
    // Keep long low-frequency tails on the main speakers; trim leading silence on splash/ambient clips first.
    bool thunder = clip_id >= DS_CLIP_THUNDER_1 && clip_id <= DS_CLIP_THUNDER_3;
    bool bolt = clip_id == DS_CLIP_LIGHTNING_CRACK;
    bool water = clip_id >= DS_CLIP_WATER_SHALLOW_1 && clip_id <= DS_CLIP_WATER_OUT;
    bool ground_foley = clip_id >= DS_CLIP_SNOW_SHALLOW_L && clip_id <= DS_CLIP_BONE_2;
    bool slowmo = clip_id == DS_CLIP_SLOWMO_ENTER;
    size_t skip = 0;
    if (water || ground_foley) {
        int pk16 = 0;
        for (size_t i = 0; i < count; i++) {
            int a = pcm16[i] < 0 ? -(int)pcm16[i] : (int)pcm16[i];
            if (a > pk16) pk16 = a;
        }
        int thr = pk16 / 25;
        if (thr < 64) thr = 64;
        while (skip < count / 2 && (pcm16[skip] < 0 ? -(int)pcm16[skip] : (int)pcm16[skip]) < thr) skip++;
        pcm16 += skip;
        count -= skip;
    } else if (thunder) {
        // Offset distant thunder variants slightly into the real lightning crack body so each roll sounds distinct & crisp.
        size_t off_ms = (size_t)(clip_id - DS_CLIP_THUNDER_1) * 35u;
        size_t off = (size_t)rate * off_ms / 1000u;
        if (off < count / 2) { pcm16 += off; count -= off; }
    }
    size_t cap_ms = 0;
    if (bolt) cap_ms = 360;
    else if (thunder) cap_ms = 260;
    else if (slowmo) cap_ms = 320;
    else if (clip_id == DS_CLIP_WATER_SHALLOW_1 || clip_id == DS_CLIP_WATER_SHALLOW_2) cap_ms = 240;
    else if (clip_id == DS_CLIP_WATER_DEEP_1 || clip_id == DS_CLIP_WATER_DEEP_2) cap_ms = 340;
    else if (clip_id == DS_CLIP_WATER_SWIM_1 || clip_id == DS_CLIP_WATER_SWIM_2) cap_ms = 420;
    else if (clip_id == DS_CLIP_WATER_IN) cap_ms = 480;
    else if (clip_id == DS_CLIP_WATER_OUT) cap_ms = 380;
    else if (clip_id == DS_CLIP_SNOW_HEAVY_L || clip_id == DS_CLIP_SNOW_HEAVY_R) cap_ms = 240;
    else if (ground_foley) cap_ms = 180;
    if (cap_ms && count > (size_t)rate * cap_ms / 1000) count = (size_t)rate * cap_ms / 1000;
    size_t out_n = (size_t)(((uint64_t)count * USB_RATE + (uint64_t)rate / 2) / (uint64_t)rate);
    if (out_n == 0 || out_n > USB_RATE * 6) return false;
    float *out = malloc(out_n * sizeof(float));
    if (!out) return false;
    double step = (double)rate / (double)USB_RATE;
    double pk = 0.0;
    // Master quiet/low-heavy clips in the speaker's audible band; never over-boost sub-bass noise into wind roar.
    bool master = clip_id == DS_CLIP_CLOTH || slowmo;
    DsHpf350 band;
    if (master) ds_hpf350_init(&band, USB_RATE);
    // Slightly soften upper crackle on distant thunder variants so near strikes sound crisper than distant rolls.
    float dist_lp = 0.0f;
    float dist_k = 1.0f - expf(-(float)TAU * 1650.0f / (float)USB_RATE);
    double energy = 0;
    size_t fade_out = bolt ? (USB_RATE * 140 / 1000) : thunder ? (USB_RATE * 110 / 1000) :
                      slowmo ? (USB_RATE * 120 / 1000) : water ? (USB_RATE * 70 / 1000) :
                      ground_foley ? (USB_RATE * 18 / 1000) : 0;
    size_t fade_in = slowmo ? (USB_RATE * 25 / 1000) : (water || ground_foley) ? (USB_RATE * 2 / 1000) : (bolt || thunder) ? (USB_RATE * 2 / 1000) : 0;
    for (size_t i = 0; i < out_n; i++) {
        double src = (double)i * step;
        size_t idx = (size_t)src;
        float f = (float)(src - (double)idx);
        float s0 = idx < count ? (float)pcm16[idx] * (1.0f / 32768.0f) : 0.0f;
        float s1 = idx + 1 < count ? (float)pcm16[idx + 1] * (1.0f / 32768.0f) : s0;
        float v = s0 + (s1 - s0) * f;
        if (thunder) {
            dist_lp += (v - dist_lp) * dist_k;
            v = dist_lp;
        }
        if (master) {
            v = ds_hpf350_process(&band, v);
            energy += (double)v * v;
        }
        if (fade_in && i < fade_in) v *= (float)i / (float)fade_in;
        if (fade_out && out_n - i < fade_out) v *= (float)(out_n - i) / (float)fade_out;
        out[i] = v;
        if (fabs(v) > pk) pk = fabs(v);
    }
    if (master) {
        if (pk < 1e-5 || !isfinite(energy)) { free(out); return false; }
        float tgt_pk = slowmo ? .45f : .60f;
        float tgt_rms = slowmo ? .070f : .085f;
        float scale = fminf(64, fminf(tgt_pk / pk, tgt_rms / sqrt(energy / out_n)));
        size_t lead = 0;
        if (!slowmo)
            while (lead < out_n / 2 && fabsf(out[lead]) < .03f * pk) lead++;
        out_n -= lead;
        for (size_t i = 0; i < out_n; i++)
            out[i] = out[i + lead] * scale * (!slowmo && i < 24 ? (float)i / 24 : 1);
    } else if (bolt || thunder) {
        float tgt = bolt ? 0.58f : 0.42f;
        if (pk > 1e-4) {
            float scale = fminf(3.0f, tgt / (float)pk);
            for (size_t i = 0; i < out_n; i++) out[i] *= scale;
        }
    } else if (pk > 0.01 && pk < 0.65) {  // gentle headroom boost for quiet UI cues without risking saturation
        float scale = (float)(0.65 / pk);
        if (scale > 1.8f) scale = 1.8f;
        for (size_t i = 0; i < out_n; i++) out[i] *= scale;
    } else if (pk > 0.65) {
        float scale = (float)(0.65 / pk);
        for (size_t i = 0; i < out_n; i++) out[i] *= scale;
    }
    g_clips[clip_id].pcm = out;
    g_clips[clip_id].len = (int)out_n;
    atomic_store_explicit(&g_clips[clip_id].ready, true, memory_order_release);
    return true;
}

// Pre-decode a standalone Nintendo BFSTM DSP-ADPCM stream (e.g. Shield_JustGird.bfstm) & register all channel ADPCM coefs
static bool load_bfstm_clip(const uint8_t *d, size_t n, int clip_id, int duck_class) {
    if (!d || n < 0x40 || memcmp(d, "FSTM", 4)) return false;
    bool be = (d[4] == 0xFE && d[5] == 0xFF);
    uint16_t nsec = bars_rd16(d + 0x10, be);
    size_t info_off = 0, info_sz = 0, data_off = 0, data_sz = 0;
    for (uint16_t s = 0; s < nsec && s < 8; s++) {
        size_t r = 0x14 + (size_t)s * 12;
        if (r + 12 > n) return false;
        uint16_t typ = bars_rd16(d + r, be);
        size_t off = bars_rd32(d + r + 4, be), sz = bars_rd32(d + r + 8, be);
        if (off > n || sz > n - off) return false;
        if (typ == 0x4000) info_off = off, info_sz = sz;
        else if (typ == 0x4002) data_off = off, data_sz = sz;
    }
    if (!info_off || info_sz < 0x28 || !data_off || data_sz < 0x20 ||
        memcmp(d + info_off, "INFO", 4) || memcmp(d + data_off, "DATA", 4))
        return false;
    const uint8_t *body = d + info_off + 8;
    size_t blen = info_sz - 8;
    if (bars_rd16(body, be) != 0x4100 || bars_rd16(body + 16, be) != 0x0101) return false;
    int32_t si_rel = bars_rd32i(body + 4, be);
    int32_t tab_rel = bars_rd32i(body + 20, be);
    if (si_rel <= 0 || (size_t)si_rel + 0x38 > blen || tab_rel <= 0 || (size_t)tab_rel + 4 > blen) return false;
    const uint8_t *si = body + si_rel;
    uint8_t enc = si[0], nch = si[2];
    uint32_t rate = bars_rd32(si + 0x04, be), nsamp = bars_rd32(si + 0x0C, be);
    uint32_t nblk = bars_rd32(si + 0x10, be), blksz = bars_rd32(si + 0x14, be), blksmp = bars_rd32(si + 0x18, be);
    uint32_t last_blksmp = bars_rd32(si + 0x20, be), sdata_rel = bars_rd32(si + 0x34, be);
    if (enc != 2 || nch == 0 || nch > 8 || !rate || !nsamp || nsamp > rate * 6u || !nblk || !blksz) return false;
    if (bars_rd16(si + 0x30, be) != 0x1F00) return false;
    size_t pcm_base = data_off + 8 + sdata_rel;
    if (pcm_base >= n) return false;

    const uint8_t *tab = body + tab_rel;
    uint32_t ch_cnt = bars_rd32(tab, be);
    if (ch_cnt == 0 || ch_cnt > 8 || (size_t)tab_rel + 4 + (size_t)ch_cnt * 8 > blen) return false;
    int16_t coef0[16] = {0};
    bool have_c0 = false;
    for (uint32_t c = 0; c < ch_cnt; c++) {
        int32_t ci_rel = bars_rd32i(tab + 4 + (size_t)c * 8 + 4, be);
        if (ci_rel <= 0 || (size_t)tab_rel + (size_t)ci_rel + 8 > blen) continue;
        const uint8_t *ch = tab + ci_rel;
        int32_t a_rel = bars_rd32i(ch + 4, be);
        if (bars_rd16(ch, be) != 0x0300 || a_rel <= 0 ||
            (size_t)tab_rel + (size_t)ci_rel + (size_t)a_rel + 32 > blen) continue;
        const uint8_t *adpcm = ch + a_rel;
        uint8_t coef_le[32];
        for (int k = 0; k < 16; k++) {
            uint16_t v = bars_rd16(adpcm + (size_t)k * 2, be);
            coef_le[k * 2] = (uint8_t)(v & 0xFF);
            coef_le[k * 2 + 1] = (uint8_t)(v >> 8);
            if (c == 0) coef0[k] = (int16_t)v;
        }
        if (c == 0) have_c0 = true;
        spk_register_coef_entry(coef_le, clip_id, duck_class);
    }
    if (!have_c0) return false;

    int16_t *pcm16 = malloc((size_t)nsamp * sizeof(int16_t));
    if (!pcm16) return false;
    int h1 = 0, h2 = 0;
    size_t out_pos = 0;
    for (uint32_t b = 0; b < nblk && out_pos < nsamp; b++) {
        uint32_t bsmp = (b == nblk - 1) ? last_blksmp : blksmp;
        size_t pos = pcm_base + (size_t)b * (size_t)nch * (size_t)blksz;
        uint32_t rem = bsmp;
        while (rem > 0 && out_pos < nsamp && pos + 8 <= n) {
            const uint8_t *fr = d + pos;
            int scale = 1 << (fr[0] & 0xF);
            int ci = (fr[0] >> 4) & 7;
            int c1 = coef0[ci * 2], c2 = coef0[ci * 2 + 1];
            uint32_t take = rem < 14 ? rem : 14;
            for (uint32_t j = 0; j < take && out_pos < nsamp; j++) {
                int nib = (j & 1) ? (fr[1 + j / 2] & 0xF) : (fr[1 + j / 2] >> 4);
                if (nib >= 8) nib -= 16;
                int s = (((nib * scale) << 11) + 1024 + c1 * h1 + c2 * h2) >> 11;
                if (s > 32767) s = 32767;
                else if (s < -32768) s = -32768;
                h2 = h1;
                h1 = s;
                pcm16[out_pos++] = (int16_t)s;
            }
            rem -= take;
            pos += 8;
        }
    }
    bool ok = out_pos > 0 && spk_commit_pcm16(pcm16, out_pos, (int)rate, clip_id);
    free(pcm16);
    return ok;
}

static bool load_bfstm_ceremony(const uint8_t *d, size_t n, int cere_id) {
    if (!d || n < 0x40 || memcmp(d, "FSTM", 4)) return false;
    bool be = (d[4] == 0xFE && d[5] == 0xFF);
    uint16_t nsec = bars_rd16(d + 0x10, be);
    size_t info_off = 0, info_sz = 0, data_off = 0, data_sz = 0;
    for (uint16_t s = 0; s < nsec && s < 8; s++) {
        size_t r = 0x14 + (size_t)s * 12;
        if (r + 12 > n) return false;
        uint16_t typ = bars_rd16(d + r, be);
        size_t off = bars_rd32(d + r + 4, be), sz = bars_rd32(d + r + 8, be);
        if (off > n || sz > n - off) return false;
        if (typ == 0x4000) info_off = off, info_sz = sz;
        else if (typ == 0x4002) data_off = off, data_sz = sz;
    }
    if (!info_off || info_sz < 0x28 || !data_off || data_sz < 0x20 ||
        memcmp(d + info_off, "INFO", 4) || memcmp(d + data_off, "DATA", 4))
        return false;
    const uint8_t *body = d + info_off + 8;
    size_t blen = info_sz - 8;
    if (bars_rd16(body, be) != 0x4100 || bars_rd16(body + 16, be) != 0x0101) return false;
    int32_t si_rel = bars_rd32i(body + 4, be), tab_rel = bars_rd32i(body + 20, be);
    if (si_rel <= 0 || (size_t)si_rel + 0x38 > blen || tab_rel <= 0 || (size_t)tab_rel + 4 > blen) return false;
    const uint8_t *si = body + si_rel;
    uint8_t enc = si[0], nch = si[2];
    uint32_t rate = bars_rd32(si + 0x04, be), nsamp = bars_rd32(si + 0x0C, be);
    uint32_t nblk = bars_rd32(si + 0x10, be), blksz = bars_rd32(si + 0x14, be), blksmp = bars_rd32(si + 0x18, be);
    uint32_t last_blksmp = bars_rd32(si + 0x20, be), sdata_rel = bars_rd32(si + 0x34, be);
    if (enc != 2 || nch == 0 || nch > 8 || !rate || !nsamp || nsamp > rate * 25u || !nblk || !blksz) return false;
    if (bars_rd16(si + 0x30, be) != 0x1F00) return false;
    size_t pcm_base = data_off + 8 + sdata_rel;
    if (pcm_base >= n) return false;

    const uint8_t *tab = body + tab_rel;
    uint32_t ch_cnt = bars_rd32(tab, be);
    if (ch_cnt == 0 || ch_cnt > 8 || (size_t)tab_rel + 4 + (size_t)ch_cnt * 8 > blen) return false;
    int16_t coef0[16] = {0};
    bool have_c0 = false;
    for (uint32_t c = 0; c < ch_cnt; c++) {
        int32_t ci_rel = bars_rd32i(tab + 4 + (size_t)c * 8 + 4, be);
        if (ci_rel <= 0 || (size_t)tab_rel + (size_t)ci_rel + 8 > blen) continue;
        const uint8_t *ch = tab + ci_rel;
        int32_t a_rel = bars_rd32i(ch + 4, be);
        if (bars_rd16(ch, be) != 0x0300 || a_rel <= 0 ||
            (size_t)tab_rel + (size_t)ci_rel + (size_t)a_rel + 32 > blen) continue;
        const uint8_t *adpcm = ch + a_rel;
        uint8_t coef_le[32];
        for (int k = 0; k < 16; k++) {
            uint16_t v = bars_rd16(adpcm + (size_t)k * 2, be);
            coef_le[k * 2] = (uint8_t)(v & 0xFF);
            coef_le[k * 2 + 1] = (uint8_t)(v >> 8);
            if (c == 0) coef0[k] = (int16_t)v;
        }
        if (c == 0) have_c0 = true;
        cere_register_coef(coef_le, cere_id);
    }
    if (!have_c0) return false;

    int16_t *pcm16 = malloc((size_t)nsamp * sizeof(int16_t));
    if (!pcm16) return false;
    int h1 = 0, h2 = 0;
    size_t out_pos = 0;
    for (uint32_t b = 0; b < nblk && out_pos < nsamp; b++) {
        uint32_t bsmp = (b == nblk - 1) ? last_blksmp : blksmp;
        size_t pos = pcm_base + (size_t)b * (size_t)nch * (size_t)blksz;
        uint32_t rem = bsmp;
        while (rem > 0 && out_pos < nsamp && pos + 8 <= n) {
            const uint8_t *fr = d + pos;
            int scale = 1 << (fr[0] & 0xF);
            int ci = (fr[0] >> 4) & 7;
            int c1 = coef0[ci * 2], c2 = coef0[ci * 2 + 1];
            uint32_t take = rem < 14 ? rem : 14;
            for (uint32_t j = 0; j < take && out_pos < nsamp; j++) {
                int nib = (j & 1) ? (fr[1 + j / 2] & 0xF) : (fr[1 + j / 2] >> 4);
                if (nib >= 8) nib -= 16;
                int s = (((nib * scale) << 11) + 1024 + c1 * h1 + c2 * h2) >> 11;
                if (s > 32767) s = 32767;
                else if (s < -32768) s = -32768;
                h2 = h1;
                h1 = s;
                pcm16[out_pos++] = (int16_t)s;
            }
            rem -= take;
            pos += 8;
        }
    }
    bool ok = out_pos > 0 && cere_commit_pcm16(pcm16, out_pos, (int)rate, cere_id);
    free(pcm16);
    return ok;
}

#ifdef SW_RUNTIME
static bool load_one_clip(const uint8_t *bars, size_t size, const char *name, int clip_id, int duck_class) {
    if (duck_class != DS_DUCK_NONE) register_bars_coefs(bars, size, name, clip_id, duck_class);
    int rate = 0;
    size_t count = 0;
    int16_t *pcm16 = ach_bars_sound(bars, size, name, &rate, &count);
    if (!pcm16 || !rate || !count) {
        free(pcm16);
        return false;
    }
    bool ok = spk_commit_pcm16(pcm16, count, rate, clip_id);
    free(pcm16);
    return ok;
}

static bool load_bars_ceremony(const uint8_t *b, size_t n, const char *name, int cere_id) {
    if (!b || n < 16 || memcmp(b, "BARS", 4)) return false;
    bool be = (b[8] == 0xFE && b[9] == 0xFF);
    uint32_t cnt = bars_rd32(b + 12, be);
    size_t pairs = 16 + (size_t)cnt * 4;
    if (pairs + (size_t)cnt * 8 > n) return false;
    for (uint32_t i = 0; i < cnt; i++) {
        size_t amta = bars_rd32(b + pairs + (size_t)i * 8, be);
        size_t audio = bars_rd32(b + pairs + (size_t)i * 8 + 4, be);
        if (amta + 0x1C > n || memcmp(b + amta, "AMTA", 4)) continue;
        bool abe = (b[amta + 4] == 0xFE && b[amta + 5] == 0xFF);
        size_t strg = amta + bars_rd32(b + amta + 0x18, abe);
        if (strg + 8 > n || memcmp(b + strg, "STRG", 4)) continue;
        size_t slen = bars_rd32(b + strg + 4, abe);
        if (strg + 8 + slen > n || !slen) continue;
        size_t nlen = strlen(name);
        if (nlen >= slen || memcmp(b + strg + 8, name, nlen) || b[strg + 8 + nlen] != 0) continue;
        if (audio == 0xFFFFFFFFu || audio + 0x20 > n || memcmp(b + audio, "FWAV", 4)) return false;
        bool wbe = (b[audio + 4] == 0xFE && b[audio + 5] == 0xFF);
        uint16_t nsec = bars_rd16(b + audio + 0x10, wbe);
        for (uint16_t s = 0; s < nsec && s < 8 && audio + 0x14 + (size_t)(s + 1) * 12 <= n; s++) {
            size_t ref = audio + 0x14 + (size_t)s * 12;
            if (bars_rd16(b + ref, wbe) != 0x7000) continue;
            size_t io = audio + bars_rd32(b + ref + 4, wbe), isz = bars_rd32(b + ref + 8, wbe);
            if (io + isz > n || isz < 0x20 || memcmp(b + io, "INFO", 4) || b[io + 8] != 2) break;
            uint32_t nch = bars_rd32(b + io + 0x1C, wbe);
            for (uint32_t c = 0; c < nch && c < 8 && 0x20 + (size_t)(c + 1) * 8 <= isz; c++) {
                int32_t rel = bars_rd32i(b + io + 0x20 + (size_t)c * 8 + 4, wbe);
                if (rel < 0 || 0x1C + (size_t)rel + 16 > isz) continue;
                const uint8_t *ci = b + io + 0x1C + rel;
                int32_t a = bars_rd32i(ci + 12, wbe);
                if (a <= 0 || 0x1C + (size_t)rel + (size_t)a + 32 > isz) continue;
                uint8_t coef[32];
                for (int k = 0; k < 16; k++) {
                    uint16_t v = bars_rd16(ci + a + (size_t)k * 2, wbe);
                    coef[k * 2] = (uint8_t)(v & 0xFF);
                    coef[k * 2 + 1] = (uint8_t)(v >> 8);
                }
                cere_register_coef(coef, cere_id);
            }
            break;
        }
        int rate = 0;
        size_t count = 0;
        int16_t *pcm16 = ach_bars_sound(b, n, name, &rate, &count);
        if (!pcm16 || !count || rate <= 0) { free(pcm16); return false; }
        bool ok = cere_commit_pcm16(pcm16, count, rate, cere_id);
        free(pcm16);
        return ok;
    }
    return false;
}

static void load_ceremony_envelopes(const char *romfs_dir) {
    int ok = 0;
    uint8_t *scene_buf = NULL;
    size_t scene_sz = 0;
    {
        char path[1200];
        snprintf(path, sizeof path, "%s/Sound/Resource/M_SceneStatic.bars", romfs_dir);
        scene_buf = gf_load(path, 64u << 20, &scene_sz);
    }
    for (int id = 0; id < DS_CERE_COUNT; id++) {
        if (k_cere_defs[id].bars_name) {
            if (scene_buf && load_bars_ceremony(scene_buf, scene_sz, k_cere_defs[id].bars_name, id)) ok++;
        } else {
            char path[1200];
            snprintf(path, sizeof path, "%s/%s", romfs_dir, k_cere_defs[id].rel);
            size_t sz = 0;
            uint8_t *buf = gf_load(path, 8u << 20, &sz);
            if (buf) {
                if (load_bfstm_ceremony(buf, sz, id)) ok++;
                free(buf);
            }
        }
    }
    free(scene_buf);
    LOG("[dualsense] ceremony/warp haptic envelopes: %d/%d ready, %d ADPCM voice keys\n",
        ok, DS_CERE_COUNT, atomic_load_explicit(&g_cere_ncoefs, memory_order_acquire));
}

void dualsense_speaker_load_clips(const char *romfs_dir) {
    static _Atomic bool loaded;
    if (!romfs_dir || atomic_exchange(&loaded, true)) return;
    static const struct { const char *rel; const char *name; const char *fallback; int id; int duck; } k_clips[] = {
        {"Sound/Resource/M_UI.bars", "Sys_Item_SheikSensor", NULL, DS_CLIP_SENSOR, DS_DUCK_SENSOR},
        {"Sound/Resource/M_UI.bars", "SheikerStoneOpen_04_light", NULL, DS_CLIP_SLATE_OPEN, DS_DUCK_CATB},
        {"Sound/Resource/M_UI.bars", "SheikerStoneClose_04", NULL, DS_CLIP_SLATE_CLOSE, DS_DUCK_CATB},
        {"Sound/Resource/M_UI.bars", "Sys_Camera_Shutter", NULL, DS_CLIP_CAM_SHUTTER, DS_DUCK_CATB},
        {"Sound/Resource/M_UI.bars", "Sys_Camera_Detect", NULL, DS_CLIP_CAM_DETECT, DS_DUCK_CATB},
        {"Sound/Resource/M_UI.bars", "Sys_DivineProtection_Charged", NULL, DS_CLIP_DIVINE_READY, DS_DUCK_CATB},
        {"Sound/Resource/M_UI.bars", "FindKorog_Solve", NULL, DS_CLIP_KOROK_SOLVE, DS_DUCK_CATB},
        {"Sound/Resource/M_UI.bars", "Sys_HeartAlert_L", NULL, DS_CLIP_HEART_L, DS_DUCK_CATB},
        {"Sound/Resource/M_UI.bars", "Sys_HeartAlert_S", NULL, DS_CLIP_HEART_S, DS_DUCK_CATB},
        {"Sound/Resource/M_UI.bars", "Sys_MainScreen_Lockon", NULL, DS_CLIP_LOCKON, DS_DUCK_CATB},
        {"Sound/Resource/M_UI.bars", "Sys_Item_IceMaker_Making", NULL, DS_CLIP_CRYONIS, DS_DUCK_CATB},
        {"Sound/Resource/M_SceneStatic.bars", "Pl_Kago_Ready", NULL, DS_CLIP_KAGO_READY, DS_DUCK_CATB},
        {"Sound/Resource/M_SceneStatic.bars", "RemoteBomb", NULL, DS_CLIP_BOMB, DS_DUCK_CATB},
        {"Sound/Resource/M_SceneStatic.bars", "Bow_Release1", "SE_BW_SHOT_EMPTY", DS_CLIP_BOW_RELEASE, DS_DUCK_NONE},
        {"Sound/Resource/M_SceneStatic.bars", "Weapon_Broken", NULL, DS_CLIP_WEAPON_BREAK, DS_DUCK_NONE},
        {"Sound/Resource/M_SceneStatic.bars", "Pl_Parashawl_Equip00", NULL, DS_CLIP_GLIDER_OPEN, DS_DUCK_NONE},
        {"Sound/Resource/M_SceneStatic.bars", "Water_Pl_MoveShallowNormal01", NULL, DS_CLIP_WATER_SHALLOW_1, DS_DUCK_NONE},
        {"Sound/Resource/M_SceneStatic.bars", "Water_Pl_MoveShallowNormal03", NULL, DS_CLIP_WATER_SHALLOW_2, DS_DUCK_NONE},
        {"Sound/Resource/M_SceneStatic.bars", "Water_Pl_MoveMdlDepthNormal03", NULL, DS_CLIP_WATER_DEEP_1, DS_DUCK_NONE},
        {"Sound/Resource/M_SceneStatic.bars", "Water_Pl_MoveDeepNormal00", NULL, DS_CLIP_WATER_DEEP_2, DS_DUCK_NONE},
        {"Sound/Resource/M_SceneStatic.bars", "Water_Pl_SwimHand_MdlSizeMdlSpd00", NULL, DS_CLIP_WATER_SWIM_1, DS_DUCK_NONE},
        {"Sound/Resource/M_SceneStatic.bars", "Water_Pl_SwimHand_LargeSlow00", NULL, DS_CLIP_WATER_SWIM_2, DS_DUCK_NONE},
        {"Sound/Resource/M_SceneStatic.bars", "Water_In_LargeFast00", NULL, DS_CLIP_WATER_IN, DS_DUCK_NONE},
        {"Sound/Resource/M_SceneStatic.bars", "Water_Out_LargeFast00", NULL, DS_CLIP_WATER_OUT, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_Soil.bars", "Mt_Soil_Pl_MoveNormal_HeelL00", NULL, DS_CLIP_SOIL, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_GrassWithMud.bars", "Mt_GrassWithMud_Pl_MoveNormal_HeelL00", NULL, DS_CLIP_MUD, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_Cloth.bars", "Mt_Cloth_Pl_MoveNormal_HeelL00", NULL, DS_CLIP_CLOTH, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_SnowShallow.bars", "Mt_SnowShallow_Pl_MoveNormal_HeelL00", NULL, DS_CLIP_SNOW_SHALLOW_L, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_SnowShallow.bars", "Mt_SnowShallow_Pl_MoveNormal_HeelR00", NULL, DS_CLIP_SNOW_SHALLOW_R, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_Snow.bars", "Mt_Snow_Pl_MoveNormal_HeelL00", NULL, DS_CLIP_SNOW_L, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_Snow.bars", "Mt_Snow_Pl_MoveNormal_HeelR00", NULL, DS_CLIP_SNOW_R, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_HeavySnow.bars", "Mt_HeavySnow_Pl_MoveNormal_HeelL00", NULL, DS_CLIP_SNOW_HEAVY_L, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_HeavySnow.bars", "Mt_HeavySnow_Pl_MoveNormal_HeelR00", NULL, DS_CLIP_SNOW_HEAVY_R, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_IceHard.bars", "Mt_IceHard_Pl_MoveNormal_HeelL00", NULL, DS_CLIP_ICE_L, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_IceHard.bars", "Mt_IceHard_Pl_MoveNormal_HeelR00", NULL, DS_CLIP_ICE_R, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_Sand.bars", "Mt_Sand_Pl_MoveNormal_HeelL00", NULL, DS_CLIP_SAND_L, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_Sand.bars", "Mt_Sand_Pl_MoveNormal_HeelR00", NULL, DS_CLIP_SAND_R, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_HeavySand.bars", "Mt_HeavySand_Pl_MoveNormal_HeelL00", NULL, DS_CLIP_SAND_HEAVY_L, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_HeavySand.bars", "Mt_HeavySand_Pl_MoveNormal_HeelR00", NULL, DS_CLIP_SAND_HEAVY_R, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_Grass.bars", "Mt_Grass_Pl_MoveNormal_HeelL00", NULL, DS_CLIP_GRASS_L, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_Grass.bars", "Mt_Grass_Pl_MoveNormal_HeelR00", NULL, DS_CLIP_GRASS_R, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_Stone.bars", "Mt_Stone_Pl_MoveNormal_HeelL00", NULL, DS_CLIP_STONE_L, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_Stone.bars", "Mt_Stone_Pl_MoveNormal_HeelR00", NULL, DS_CLIP_STONE_R, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_Wood.bars", "Mt_Wood_Pl_MoveNormal_HeelL00", NULL, DS_CLIP_WOOD_L, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_Wood.bars", "Mt_Wood_Pl_MoveNormal_HeelR00", NULL, DS_CLIP_WOOD_R, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_Metal.bars", "Mt_Metal_Pl_MoveNormal_HeelL00", NULL, DS_CLIP_METAL_L, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_Metal.bars", "Mt_Metal_Pl_MoveNormal_HeelR00", NULL, DS_CLIP_METAL_R, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_Bone.bars", "Mt_Bone_Pl_MoveNormal_HeelL00", NULL, DS_CLIP_BONE_1, DS_DUCK_NONE},
        {"Sound/Resource/M_Mt_BonePile.bars", "Mt_BonePile_Pl_MoveNormal_HeelL00", NULL, DS_CLIP_BONE_2, DS_DUCK_NONE},
        {"Voice/Common/NV_Korogu_Man_Young_Normal00.bars", "NV_Korogu_Man_Young_Normal00_HiddenKorok_Appear00", NULL,
         DS_CLIP_KOROK_APPEAR, DS_DUCK_CATB},
    };
    static const char *const k_archives[] = {
        "Sound/Resource/M_UI.bars",
        "Sound/Resource/M_SceneStatic.bars",
        "Sound/Resource/M_Mt_Soil.bars",
        "Sound/Resource/M_Mt_GrassWithMud.bars",
        "Sound/Resource/M_Mt_Cloth.bars",
        "Sound/Resource/M_Mt_SnowShallow.bars",
        "Sound/Resource/M_Mt_Snow.bars",
        "Sound/Resource/M_Mt_HeavySnow.bars",
        "Sound/Resource/M_Mt_IceHard.bars",
        "Sound/Resource/M_Mt_Sand.bars",
        "Sound/Resource/M_Mt_HeavySand.bars",
        "Sound/Resource/M_Mt_Grass.bars",
        "Sound/Resource/M_Mt_Stone.bars",
        "Sound/Resource/M_Mt_Wood.bars",
        "Sound/Resource/M_Mt_Metal.bars",
        "Sound/Resource/M_Mt_Bone.bars",
        "Sound/Resource/M_Mt_BonePile.bars",
        "Voice/Common/NV_Korogu_Man_Young_Normal00.bars",
    };
    int ok = 0;
    for (size_t a = 0; a < sizeof k_archives / sizeof *k_archives; a++) {
        char path[1200];
        snprintf(path, sizeof path, "%s/%s", romfs_dir, k_archives[a]);
        size_t sz = 0;
        uint8_t *buf = gf_load(path, 64u << 20, &sz);
        if (!buf) continue;
        for (size_t i = 0; i < sizeof k_clips / sizeof *k_clips; i++) {
            if (strcmp(k_clips[i].rel, k_archives[a])) continue;
            if (load_one_clip(buf, sz, k_clips[i].name, k_clips[i].id, k_clips[i].duck)) ok++;
            else if (k_clips[i].fallback && load_one_clip(buf, sz, k_clips[i].fallback, k_clips[i].id, k_clips[i].duck)) ok++;
        }
        free(buf);
    }
    // Pre-decode BotW's authentic Perfect Guard (盾反) stream clip Shield_JustGird.bfstm (Cat A: main speaker stays 0 dB)
    {
        char path[1200];
        snprintf(path, sizeof path, "%s/Sound/Resource/Stream/Shield_JustGird.bfstm", romfs_dir);
        size_t sz = 0;
        uint8_t *buf = gf_load(path, 4u << 20, &sz);
        if (buf) {
            if (load_bfstm_clip(buf, sz, DS_CLIP_PARRY, DS_DUCK_NONE)) ok++;
            free(buf);
        }
    }
    // Pre-decode BotW's authentic Bullet Time / Flurry Rush slow-motion clip (SE_Scene_SlowLoop from Pack/TitleBG.pack)
    {
        char path[1200];
        snprintf(path, sizeof path, "%s/Pack/TitleBG.pack", romfs_dir);
        GfFile *pf = gf_open(path);
        if (pf) {
            uint8_t head[0x20];
            uint32_t doff = 0;
            if (gf_pread(pf, head, sizeof head, 0) == (int64_t)sizeof head && !memcmp(head, "SARC", 4) &&
                (doff = bars_rd32(head + 0xC, false)) <= (16u << 20) && doff >= 0x20) {
                uint8_t *tab = malloc(doff);
                if (tab && gf_pread(pf, tab, doff, 0) == (int64_t)doff) {
                    uint32_t cnt = bars_rd16(tab + 0x1A, false);
                    size_t names_at = 0x20 + (size_t)cnt * 16 + 8;
                    for (uint32_t i = 0; i < cnt && names_at <= doff; i++) {
                        uint32_t attr = bars_rd32(tab + 0x20 + i * 16 + 4, false);
                        uint32_t s = bars_rd32(tab + 0x20 + i * 16 + 8, false);
                        uint32_t e = bars_rd32(tab + 0x20 + i * 16 + 12, false);
                        size_t at = names_at + (size_t)(attr & 0xFFFFFFu) * 4;
                        if (!(attr >> 24) || at >= doff || e <= s || !memchr(tab + at, 0, doff - at)) continue;
                        if (strcmp((const char *)tab + at, "Sound/Resource/ExpressionSound.bars")) continue;
                        size_t sz = e - s;
                        uint8_t *buf = sz < (32u << 20) ? malloc(sz) : NULL;
                        if (buf && gf_pread(pf, buf, sz, (uint64_t)doff + s) == (int64_t)sz) {
                            if (load_one_clip(buf, sz, "SE_Scene_SlowLoop", DS_CLIP_SLOWMO_ENTER, DS_DUCK_NONE)) ok++;
                        }
                        free(buf);
                        break;
                    }
                }
                free(tab);
            }
            gf_close(pf);
        }
    }
    LOG("[dualsense] speaker clips pre-decoded: %d/%zu (48 kHz mono), %d ADPCM voice keys\n",
        ok, sizeof k_clips / sizeof *k_clips + 2u, atomic_load_explicit(&g_spk_ncoefs, memory_order_acquire));
    load_ceremony_envelopes(romfs_dir);
}
#else
void dualsense_speaker_load_clips(const char *romfs_dir) { (void)romfs_dir; }
#endif

static void cere_start(uint64_t voice, int cere_id, uint64_t now) {
    if (cere_id < 0 || cere_id >= DS_CERE_COUNT ||
        !atomic_load_explicit(&g_cere[cere_id].ready, memory_order_acquire))
        return;
    // Stereo streams acquire L+R voices in the same frame; 600 ms cooldown ensures exactly ONE ceremony track starts.
    if (!claim_cue(&g_cere[cere_id].last_ns, now, MS(600))) return;
    // Reclaim any wall-clock-expired slots first (critical in lightbar-only mode where render_ceremony_vcm is skipped).
    for (int i = 0; i < CERE_SLOTS; i++) {
        int st = atomic_load_explicit(&g_cere_slots[i].state, memory_order_acquire);
        if (st == 2) {
            int sid = g_cere_slots[i].cere_id;
            uint64_t dur = (sid >= 0 && sid < DS_CERE_COUNT) ? (uint64_t)g_cere[sid].nbins * MS(10) : 0;
            if (now >= g_cere_slots[i].start_ns && now - g_cere_slots[i].start_ns >= dur)
                atomic_compare_exchange_strong(&g_cere_slots[i].state, &st, 0);
        }
    }
    int target = -1;
    for (int i = 0; i < CERE_SLOTS; i++) {
        int exp = 0;
        if (atomic_compare_exchange_strong(&g_cere_slots[i].state, &exp, 1)) {
            target = i;
            break;
        }
    }
    if (target < 0) {
        // All 4 slots still live: evict the oldest slot so rapid sequential ceremonies never starve.
        int oldest = 0;
        uint64_t best_ts = UINT64_MAX;
        for (int i = 0; i < CERE_SLOTS; i++) {
            int st = atomic_load_explicit(&g_cere_slots[i].state, memory_order_acquire);
            if ((st == 2 || st == 3) && g_cere_slots[i].start_ns < best_ts) {
                best_ts = g_cere_slots[i].start_ns;
                oldest = i;
            }
        }
        int exp = atomic_load_explicit(&g_cere_slots[oldest].state, memory_order_acquire);
        if ((exp == 2 || exp == 3) && atomic_compare_exchange_strong(&g_cere_slots[oldest].state, &exp, 1))
            target = oldest;
    }
    if (target < 0) return;
    g_cere_slots[target].voice = voice;
    g_cere_slots[target].cere_id = cere_id;
    g_cere_slots[target].start_ns = now;
    g_cere_slots[target].bin_pos = 0.0;
    g_cere_slots[target].phase_lo = 0.0;
    g_cere_slots[target].phase_hi = 0.0;
    g_cere_slots[target].pan_phase = 0.0;
    g_cere_slots[target].env_slew = 0.0f;
    g_cere_slots[target].prev_env = 0.0f;
    g_cere_slots[target].fade = 1.0f;
    atomic_store_explicit(&g_cere_slots[target].state, 2, memory_order_release);
    if (ds_log())
        LOG("[dualsense] ceremony/warp haptic start: id=%d (%d bins)\n", cere_id, g_cere[cere_id].nbins);
}

void dualsense_speaker_on_voice(uint64_t voice, const int16_t *coefs) {
    uint64_t h = 0;
    if (coefs) h = spk_coef_hash((const uint8_t *)coefs);

    // Check Shrine Guidance Stone / Monk Spirit Orb / Fast-Travel Warp ceremony streams first (active in cutscenes!).
    int nc = atomic_load_explicit(&g_cere_ncoefs, memory_order_acquire);
    if (h && nc > 0) {
        for (int i = 0; i < nc; i++) {
            if (g_cere_coefs[i].hash == h) {
                if (hd_focus && (g_settings.dualsense_ambient_haptics || g_settings.dualsense_lightbar != DS_LIGHTBAR_OFF))
                    cere_start(voice, g_cere_coefs[i].cere_id, plat_now_ns());
                break;
            }
        }
    }

    int n = atomic_load_explicit(&g_spk_ncoefs, memory_order_acquire);
    int duck = DS_DUCK_NONE, clip = -1;
    if (h && n > 0) {
        for (int i = 0; i < n; i++) {
            if (g_spk_coefs[i].hash == h) {
                duck = g_spk_coefs[i].duck_class;
                clip = g_spk_coefs[i].clip_id;
                break;
            }
        }
    }
    if ((clip == DS_CLIP_HEART_L || clip == DS_CLIP_HEART_S) && !dualsense_heart_alert_allowed()) {
        clip = -1;
        duck = DS_DUCK_NONE;
    }
    pthread_mutex_lock(&g_spk_voice_lock);
    int idx = -1;
    for (int i = 0; i < g_spk_nvoices; i++)
        if (g_spk_voices[i].voice == voice) { idx = i; break; }
    if (duck == DS_DUCK_NONE) {
        if (idx >= 0) g_spk_voices[idx] = g_spk_voices[--g_spk_nvoices];
    } else {
        if (idx < 0 && g_spk_nvoices < SPK_VOICE_TRACK_MAX) idx = g_spk_nvoices++;
        if (idx >= 0) g_spk_voices[idx] = (SpkVoiceTrack){voice, duck};
    }
    pthread_mutex_unlock(&g_spk_voice_lock);

    if (!world_output) return;
    if (clip == DS_CLIP_PARRY) {
        // Real BotW Perfect Guard (Shield_JustGird.bfstm) triggered: fire lightbar + VCM + real clip (deduped >= 120 ms)!
        dualsense_parry(true);
        return;
    }

    if (clip == DS_CLIP_HEART_L || clip == DS_CLIP_HEART_S)
        dualsense_glow(DS_GLOW_LOW_LIFE, 1.0f);

    if (clip >= 0 && atomic_load_explicit(&g_spk_hw_active, memory_order_relaxed) &&
        !atomic_load_explicit(&g_headset_fallback, memory_order_relaxed) &&
        g_settings.dualsense_speaker_mode != DS_SPEAKER_OFF) {
        dualsense_speaker_play_clip(clip, 0.72f);
        if (clip == DS_CLIP_SENSOR) {
            dualsense_glow(DS_GLOW_SENSOR, 0.95f);
            dualsense_fx_impact(0.32f, 0, 230.0f, 10.0f);
        }
    }
}

void dualsense_speaker_drop_voice(uint64_t voice) {
    for (int i = 0; i < CERE_SLOTS; i++) {
        if (atomic_load_explicit(&g_cere_slots[i].state, memory_order_acquire) == 2 &&
            g_cere_slots[i].voice == voice) {
            int exp = 2;
            atomic_compare_exchange_strong(&g_cere_slots[i].state, &exp, 3);  // smooth 25 ms fade-out on skip/end
        }
    }
    pthread_mutex_lock(&g_spk_voice_lock);
    for (int i = 0; i < g_spk_nvoices; i++) {
        if (g_spk_voices[i].voice == voice) {
            g_spk_voices[i] = g_spk_voices[--g_spk_nvoices];
            break;
        }
    }
    pthread_mutex_unlock(&g_spk_voice_lock);
}

float dualsense_speaker_voice_duck(uint64_t voice) {
    int duck = DS_DUCK_NONE;
    pthread_mutex_lock(&g_spk_voice_lock);
    for (int i = 0; i < g_spk_nvoices; i++) {
        if (g_spk_voices[i].voice == voice) {
            duck = g_spk_voices[i].duck_class;
            break;
        }
    }
    pthread_mutex_unlock(&g_spk_voice_lock);
    if (duck == DS_DUCK_NONE) return 1.0f;
    return dualsense_speaker_duck_for(g_settings.dualsense_speaker_mode,
                                      atomic_load_explicit(&g_spk_hw_active, memory_order_relaxed),
                                      atomic_load_explicit(&g_headset_fallback, memory_order_relaxed),
                                      duck);
}

uint32_t dualsense_speaker_duck_epoch(void) { return atomic_load_explicit(&g_duck_epoch, memory_order_acquire); }

static _Atomic int g_spk_mode_cached = -1;

static void bump_duck_state(bool spk_hw, bool headset, int mode) {
    bool old_hw = atomic_exchange_explicit(&g_spk_hw_active, spk_hw, memory_order_relaxed);
    bool old_hs = atomic_exchange_explicit(&g_headset_fallback, headset, memory_order_relaxed);
    int old_mode = atomic_exchange_explicit(&g_spk_mode_cached, mode, memory_order_relaxed);
    if (old_hw != spk_hw || old_hs != headset || old_mode != mode)
        atomic_fetch_add_explicit(&g_duck_epoch, 1, memory_order_release);
}

// ------------------------------------------------------------------ Headphone / Default Playback Safety Guard
// A successful query of a different device supersedes the SDL snapshot taken at game start.
static int win32_default_playback_is_dualsense(void) {
#if defined(_WIN32) && defined(SW_RUNTIME)
    static const GUID k_clsid_enum = {0xBCDE0395, 0xE52F, 0x467C, {0x8E, 0x3D, 0xC4, 0x57, 0x92, 0x91, 0x69, 0x2E}};
    static const GUID k_iid_enum   = {0xA95664D2, 0x9614, 0x4F35, {0xA7, 0x46, 0xDE, 0x8D, 0xB6, 0x36, 0x17, 0xE6}};
    static const PROPERTYKEY k_pkey_friendly = {{0xa45c254e, 0xdf1c, 0x4efd, {0x80, 0x20, 0x67, 0xd1, 0x46, 0xa8, 0x50, 0xe0}}, 14};

    HRESULT hr = CoInitializeEx(NULL, COINIT_MULTITHREADED);
    bool uninit = SUCCEEDED(hr);
    int match = -1;
    IMMDeviceEnumerator *en = NULL;
    if (SUCCEEDED(CoCreateInstance(&k_clsid_enum, NULL, CLSCTX_ALL, &k_iid_enum, (void **)&en)) && en) {
        IMMDevice *dev = NULL;
        if (SUCCEEDED(IMMDeviceEnumerator_GetDefaultAudioEndpoint(en, eRender, eMultimedia, &dev)) && dev) {
            IPropertyStore *ps = NULL;
            if (SUCCEEDED(IMMDevice_OpenPropertyStore(dev, STGM_READ, &ps)) && ps) {
                PROPVARIANT pv;
                PropVariantInit(&pv);
                if (SUCCEEDED(IPropertyStore_GetValue(ps, &k_pkey_friendly, &pv)) && pv.vt == VT_LPWSTR && pv.pwszVal) {
                    char utf8[256] = "";
                    if (WideCharToMultiByte(CP_UTF8, 0, pv.pwszVal, -1, utf8, (int)sizeof utf8, NULL, NULL) > 1)
                        match = SDL_strcasestr(utf8, "DualSense") || SDL_strcasestr(utf8, "Wireless Controller");
                }
                PropVariantClear(&pv);
                IPropertyStore_Release(ps);
            }
            IMMDevice_Release(dev);
        }
        IMMDeviceEnumerator_Release(en);
    }
    if (uninit) CoUninitialize();
    return match;
#else
    return -1;
#endif
}

static uint64_t playback_next_check;

static bool check_headset_fallback(uint64_t now) {
    static bool cached;
    if (now < playback_next_check) return cached;
    playback_next_check = now + MS(2000);
    int live = win32_default_playback_is_dualsense();
    bool is_ds = live == 1;
#ifdef SW_RUNTIME
    if (live < 0) is_ds = audio_default_is_dualsense();
#endif
    if (is_ds != cached && ds_log())
        LOG("[dualsense] speaker safety guard: default playback %s DualSense\n", is_ds ? "IS" : "is not");
    cached = is_ds;
    return cached;
}

// ------------------------------------------------------------------ VCM + Speaker Audio Synthesis (haptics thread)
typedef struct {
    double phase[2];
    float amp[2], freq[2];
} Actuator;

static Actuator act[2];
static float vcm_duck_gain = 1.0f;
static _Atomic unsigned vcm_epoch;

// ---- Cutscene / Pre-rendered Movie Cinema LFE Haptics (active strictly in DS_MODE_CUTSCENE)
enum { DS_CINEMA_RING = 512, DS_CINEMA_MASK = DS_CINEMA_RING - 1 };
#define DS_CINEMA_RATE 3000.0

static _Atomic bool g_cinema_wanted;
static _Atomic uint32_t g_cinema_gen;
static _Atomic uint32_t g_cinema_wr;
static _Atomic uint32_t g_cinema_rd;
static float g_cinema_ring[DS_CINEMA_RING][2];
static DsCinemaDsp g_cinema_dsp;
static uint32_t g_cinema_dsp_gen;
static float g_cinema_cur_l, g_cinema_cur_r, g_cinema_nxt_l, g_cinema_nxt_r;
static double g_cinema_frac;
static float g_cinema_yield;

static void cinema_bq_lp(DsCinemaBiquad *q, double fc, double fs) {
    double w = TAU * fc / fs, c = cos(w), s = sin(w), a = s / (2.0 * 0.7071067811865476);
    double b0 = (1.0 - c) * 0.5, b1 = 1.0 - c, b2 = b0;
    double a0 = 1.0 + a, a1 = -2.0 * c, a2 = 1.0 - a;
    q->b0 = b0 / a0; q->b1 = b1 / a0; q->b2 = b2 / a0;
    q->a1 = a1 / a0; q->a2 = a2 / a0;
    q->x1 = q->x2 = q->y1 = q->y2 = 0.0;
}

static void cinema_bq_hp(DsCinemaBiquad *q, double fc, double fs) {
    double w = TAU * fc / fs, c = cos(w), s = sin(w), a = s / (2.0 * 0.7071067811865476);
    double b0 = (1.0 + c) * 0.5, b1 = -(1.0 + c), b2 = b0;
    double a0 = 1.0 + a, a1 = -2.0 * c, a2 = 1.0 - a;
    q->b0 = b0 / a0; q->b1 = b1 / a0; q->b2 = b2 / a0;
    q->a1 = a1 / a0; q->a2 = a2 / a0;
    q->x1 = q->x2 = q->y1 = q->y2 = 0.0;
}

static inline double cinema_bq_step(DsCinemaBiquad *q, double x) {
    double y = q->b0 * x + q->b1 * q->x1 + q->b2 * q->x2 - q->a1 * q->y1 - q->a2 * q->y2;
    q->x2 = q->x1; q->x1 = x;
    q->y2 = q->y1; q->y1 = y;
    return y;
}

static inline float cinema_smoothstep(float e0, float e1, float x) {
    float t = (x - e0) / (e1 - e0);
    if (t <= 0.0f) return 0.0f;
    if (t >= 1.0f) return 1.0f;
    return t * t * (3.0f - 2.0f * t);
}

void ds_cinema_dsp_init(DsCinemaDsp *d, uint32_t sample_rate) {
    memset(d, 0, sizeof *d);
    if (sample_rate < 8000 || sample_rate > 192000) sample_rate = 48000;
    d->sample_rate = sample_rate;
    double fs = (double)sample_rate;
    for (int ch = 0; ch < 2; ch++) {
        cinema_bq_lp(&d->lp[ch], 85.0, fs);
        cinema_bq_hp(&d->hp[ch], 24.0, fs);
    }
    cinema_bq_lp(&d->lfe_lp, 110.0, fs);
    cinema_bq_hp(&d->lfe_hp, 20.0, fs);
    d->k_sub_atk  = 1.0f - expf(-1.0f / (float)(0.012 * fs));
    d->k_sub_rel  = 1.0f - expf(-1.0f / (float)(0.090 * fs));
    d->k_mid_atk  = 1.0f - expf(-1.0f / (float)(0.015 * fs));
    d->k_mid_rel  = 1.0f - expf(-1.0f / (float)(0.080 * fs));
    d->k_gate_atk = 1.0f - expf(-1.0f / (float)(0.020 * fs));
    d->k_gate_rel = 1.0f - expf(-1.0f / (float)(0.140 * fs));
    d->active = true;
}

void ds_cinema_dsp_step(DsCinemaDsp *d, float fl, float fr, float lfe, float *out_l, float *out_r) {
    if (!isfinite(fl)) fl = 0.0f;
    if (!isfinite(fr)) fr = 0.0f;
    if (!isfinite(lfe)) lfe = 0.0f;
    double slfe = cinema_bq_step(&d->lfe_lp, (double)lfe);
    float hlfe = (float)cinema_bq_step(&d->lfe_hp, slfe);
    float alfe = fabsf(hlfe);
    d->lfe_env += (alfe - d->lfe_env) * (alfe > d->lfe_env ? d->k_sub_atk : d->k_sub_rel);
    float lfe_g = cinema_smoothstep(0.003f, 0.012f, d->lfe_env);

    float in[2] = {fl, fr};
    float out[2] = {0.0f, 0.0f};
    for (int ch = 0; ch < 2; ch++) {
        double y = cinema_bq_step(&d->lp[ch], (double)in[ch]);
        float sub = (float)cinema_bq_step(&d->hp[ch], y);
        float asub = fabsf(sub);
        float amid = fabsf(in[ch] - (float)y);
        d->sub_env[ch] += (asub - d->sub_env[ch]) * (asub > d->sub_env[ch] ? d->k_sub_atk : d->k_sub_rel);
        d->mid_env[ch] += (amid - d->mid_env[ch]) * (amid > d->mid_env[ch] ? d->k_mid_atk : d->k_mid_rel);
        // Speech rejection: human voices sit predominantly above 140 Hz (sub/total ~0.10-0.16),
        // whereas explosions, Calamity roars, and Guardian beams exceed 0.30-0.65.
        float ratio = d->sub_env[ch] / (d->sub_env[ch] + d->mid_env[ch] + 1e-5f);
        float sub_g = cinema_smoothstep(0.009f, 0.022f, d->sub_env[ch]) * cinema_smoothstep(0.28f, 0.45f, ratio);
        float tgt = lfe_g > sub_g ? lfe_g : sub_g;
        d->gate[ch] += (tgt - d->gate[ch]) * (tgt > d->gate[ch] ? d->k_gate_atk : d->k_gate_rel);
        out[ch] = 0.88f * tanhf((sub * 11.5f + hlfe * 20.0f) * d->gate[ch]);
    }
    *out_l = out[0];
    *out_r = out[1];
}

bool dualsense_cinema_audio_wanted(void) {
    return atomic_load_explicit(&g_cinema_wanted, memory_order_relaxed);
}

void dualsense_cinema_audio(const float *fl, const float *fr, const float *lfe, uint32_t n, uint32_t sample_rate) {
    if (!atomic_load_explicit(&g_cinema_wanted, memory_order_relaxed)) {
        if (g_cinema_dsp.active) memset(&g_cinema_dsp, 0, sizeof g_cinema_dsp);
        return;
    }
    if (!fl || !fr || !n) return;
    if (sample_rate < 8000 || sample_rate > 192000) sample_rate = 48000;
    uint32_t gen = atomic_load_explicit(&g_cinema_gen, memory_order_acquire);
    if (!g_cinema_dsp.active || g_cinema_dsp.sample_rate != sample_rate || g_cinema_dsp_gen != gen) {
        ds_cinema_dsp_init(&g_cinema_dsp, sample_rate);
        g_cinema_dsp_gen = gen;
    }
    double step = DS_CINEMA_RATE / (double)sample_rate;
    uint32_t wr = atomic_load_explicit(&g_cinema_wr, memory_order_relaxed);
    uint32_t rd = atomic_load_explicit(&g_cinema_rd, memory_order_acquire);
    for (uint32_t i = 0; i < n; i++) {
        float ol = 0.0f, or_ = 0.0f;
        ds_cinema_dsp_step(&g_cinema_dsp, fl[i], fr[i], lfe ? lfe[i] : 0.0f, &ol, &or_);
        g_cinema_dsp.decim_phase += step;
        if (g_cinema_dsp.decim_phase >= 1.0) {
            g_cinema_dsp.decim_phase -= 1.0;
            if ((uint32_t)(wr - rd) < DS_CINEMA_RING - 1) {
                g_cinema_ring[wr & DS_CINEMA_MASK][0] = ol;
                g_cinema_ring[wr & DS_CINEMA_MASK][1] = or_;
                wr++;
            }
        }
    }
    atomic_store_explicit(&g_cinema_wr, wr, memory_order_release);
}

static void reset_actuators(void) {
    memset(act, 0, sizeof act);
    vcm_duck_gain = 1.0f;
    g_cinema_cur_l = g_cinema_cur_r = g_cinema_nxt_l = g_cinema_nxt_r = 0.0f;
    g_cinema_frac = 0.0;
    g_cinema_yield = 0.0f;
    atomic_store_explicit(&g_cinema_rd, atomic_load_explicit(&g_cinema_wr, memory_order_acquire), memory_order_release);
}

static bool render_ceremony_vcm(float *fx_l, float *fx_r, int n, double rate, float gain) {
    if (!g_settings.dualsense_ambient_haptics || gain <= 1e-4f) return false;
    bool active = false;
    double bin_step = (double)CERE_ENV_HZ / rate;
    float k_env = 1.0f - expf(-1.0f / (float)(rate * 0.012));  // smooth 12 ms envelope interpolation
    float fade_step = 1.0f / (float)(rate * 0.025);            // clean 25 ms skip fade-out
    for (int s = 0; s < CERE_SLOTS; s++) {
        CereSlot *sl = &g_cere_slots[s];
        int st = atomic_load_explicit(&sl->state, memory_order_acquire);
        if (st != 2 && st != 3) continue;
        int id = sl->cere_id;
        if (id < 0 || id >= DS_CERE_COUNT || !atomic_load_explicit(&g_cere[id].ready, memory_order_acquire)) {
            atomic_store_explicit(&sl->state, 0, memory_order_release);
            continue;
        }
        const CereDef *def = &k_cere_defs[id];
        const uint8_t *env_tab = g_cere[id].env;
        int nbins = g_cere[id].nbins;
        bool done = false;
        for (int i = 0; i < n; i++) {
            int b0 = (int)sl->bin_pos;
            if (b0 >= nbins) {
                done = true;
                break;
            }
            int b1 = b0 + 1 < nbins ? b0 + 1 : b0;
            float frac = (float)(sl->bin_pos - (double)b0);
            float raw_env = ((float)env_tab[b0] * (1.0f - frac) + (float)env_tab[b1] * frac) * (1.0f / 255.0f);
            sl->bin_pos += bin_step;
            if (st == 3) {
                sl->fade -= fade_step;
                if (sl->fade <= 0.0f) {
                    sl->fade = 0.0f;
                    done = true;
                    break;
                }
            }
            sl->env_slew += (raw_env - sl->env_slew) * k_env;
            float e = sl->env_slew * sl->fade;
            float rise = fmaxf(0.0f, e - sl->prev_env) * 6.0f;
            if (rise > 1.0f) rise = 1.0f;
            sl->prev_env = e;
            if (e < 1e-4f) continue;

            float prog = nbins > 1 ? (float)b0 / (float)(nbins - 1) : 0.0f;
            float pitch_mul = def->pitch_dir > 0 ? (0.88f + 0.34f * prog)
                            : def->pitch_dir < 0 ? (1.22f - 0.32f * prog) : 1.0f;
            double f_lo = (double)def->base_hz * (double)pitch_mul;
            double f_hi = (double)def->hi_hz * (double)pitch_mul;
            sl->phase_lo += TAU * f_lo / rate;
            if (sl->phase_lo >= TAU) sl->phase_lo -= TAU;
            sl->phase_hi += TAU * f_hi / rate;
            if (sl->phase_hi >= TAU) sl->phase_hi -= TAU;
            float sig = (0.76f * (float)sin(sl->phase_lo) + (0.24f + 0.28f * rise) * (float)sin(sl->phase_hi));
            float amp = gain * def->gain * e;
            float gl = 1.0f, gr = 1.0f;
            if (def->swirl_hz > 0.0f) {
                sl->pan_phase += TAU * (double)def->swirl_hz / rate;
                if (sl->pan_phase >= TAU) sl->pan_phase -= TAU;
                float p = (float)sin(sl->pan_phase);
                gl = 0.72f + 0.28f * p;
                gr = 0.72f - 0.28f * p;
            }
            fx_l[i] += amp * gl * sig;
            fx_r[i] += amp * gr * sig;
            active = true;
        }
        if (done) atomic_store_explicit(&sl->state, 0, memory_order_release);
    }
    return active;
}

static void render_cinema_vcm(float *fx_l, float *fx_r, int n, double rate, float gain, bool suppress) {
    bool want = !suppress && g_settings.dualsense_ambient_haptics && gain > 1e-4f &&
                atomic_load_explicit(&g_cinema_wanted, memory_order_relaxed);
    uint32_t wr = atomic_load_explicit(&g_cinema_wr, memory_order_acquire);
    uint32_t rd = atomic_load_explicit(&g_cinema_rd, memory_order_relaxed);
    if (!want && g_cinema_yield <= 1e-4f) {
        if (rd != wr) atomic_store_explicit(&g_cinema_rd, wr, memory_order_release);
        g_cinema_cur_l = g_cinema_cur_r = g_cinema_nxt_l = g_cinema_nxt_r = 0.0f;
        return;
    }
    // Cap buffered latency at ~32 ms (96 frames @ 3 kHz) so video/haptics never drift out of sync.
    uint32_t avail = wr - rd;
    if (avail > 96) {
        rd = wr - 45;
        avail = 45;
    }
    double step = DS_CINEMA_RATE / rate;
    float k_yield = 1.0f - expf(-1.0f / (float)(rate * 0.015));
    float k_decay = expf(-1.0f / (float)(rate * 0.008));
    float target_yield = want ? 1.0f : 0.0f;
    for (int i = 0; i < n; i++) {
        g_cinema_yield += (target_yield - g_cinema_yield) * k_yield;
        g_cinema_frac += step;
        while (g_cinema_frac >= 1.0) {
            g_cinema_frac -= 1.0;
            g_cinema_cur_l = g_cinema_nxt_l;
            g_cinema_cur_r = g_cinema_nxt_r;
            if (avail > 0) {
                g_cinema_nxt_l = g_cinema_ring[rd & DS_CINEMA_MASK][0];
                g_cinema_nxt_r = g_cinema_ring[rd & DS_CINEMA_MASK][1];
                rd++;
                avail--;
            } else {
                g_cinema_nxt_l *= 0.85f;
                g_cinema_nxt_r *= 0.85f;
            }
        }
        float f = (float)g_cinema_frac;
        float sl = g_cinema_cur_l + (g_cinema_nxt_l - g_cinema_cur_l) * f;
        float sr = g_cinema_cur_r + (g_cinema_nxt_r - g_cinema_cur_r) * f;
        if (avail == 0 && fabsf(g_cinema_nxt_l) < 1e-4f && fabsf(g_cinema_nxt_r) < 1e-4f) {
            g_cinema_cur_l *= k_decay;
            g_cinema_cur_r *= k_decay;
        }
        float g = gain * g_cinema_yield;
        fx_l[i] += sl * g;
        fx_r[i] += sr * g;
    }
    atomic_store_explicit(&g_cinema_rd, rd, memory_order_release);
}

static bool cere_lightbar_sample(uint64_t now, uint8_t out_rgb[3], float *out_alpha) {
    float best_level = 0.0f;
    int best_glow = DS_CERE_GLOW_NONE;
    for (int s = 0; s < CERE_SLOTS; s++) {
        CereSlot *sl = &g_cere_slots[s];
        int st = atomic_load_explicit(&sl->state, memory_order_acquire);
        if (st != 2) continue;
        int id = sl->cere_id;
        if (id < 0 || id >= DS_CERE_COUNT || !atomic_load_explicit(&g_cere[id].ready, memory_order_acquire)) continue;
        int glow = k_cere_defs[id].glow_kind;
        if (glow == DS_CERE_GLOW_NONE) continue;
        uint64_t age_ns = now >= sl->start_ns ? now - sl->start_ns : 0;
        int bin = (int)(age_ns / MS(10));
        int nbins = g_cere[id].nbins;
        if (bin < 0 || bin >= nbins) {
            if (bin >= nbins) atomic_compare_exchange_strong(&sl->state, &st, 0);  // auto-reclaim expired slot
            continue;
        }
        float e = (float)g_cere[id].env[bin] * (1.0f / 255.0f);
        float win = 1.0f;
        if (bin < 8) win = (float)(bin + 1) / 8.0f;
        if (nbins - bin < 15) win *= (float)(nbins - bin) / 15.0f;
        float level = (0.20f + 0.80f * e) * win;
        if (level > best_level) {
            best_level = level;
            best_glow = glow;
        }
    }
    if (best_glow == DS_CERE_GLOW_NONE || best_level < 0.02f) return false;
    static const uint8_t k_col[][3] = {
        [DS_CERE_GLOW_SHEIKAH] = { 30, 168, 255},  // Ancient Sheikah Blue (#1EA8FF)
        [DS_CERE_GLOW_ORB]     = {255, 216, 110},  // Sacred Spirit Orb Gold (#FFD86E)
        [DS_CERE_GLOW_WARP]    = { 40, 200, 255},  // Sheikah Warp Cyan (#28C8FF)
    };
    for (int c = 0; c < 3; c++) out_rgb[c] = (uint8_t)lroundf((float)k_col[best_glow][c] * best_level);
    if (out_alpha) *out_alpha = best_level;
    return true;
}

static pthread_mutex_t vcm_synth_lock = PTHREAD_MUTEX_INITIALIZER;

static void synth_vcm(float *l, float *r, int n, double rate) {
    pthread_mutex_lock(&vcm_synth_lock);
    enum { MAX_N = 256 };
    if (n > MAX_N) n = MAX_N;
    float nat_l[MAX_N], nat_r[MAX_N], fx_l[MAX_N], fx_r[MAX_N];
    VibrationValue v[2] = {0};
    uint64_t now = plat_now_ns();
    uint64_t alive = atomic_load_explicit(&alive_ns, memory_order_relaxed);
    bool live = hd_live && hd_focus && within_ns(now, alive, 200000000ull);
    bool native = live && native_vcm_output;
    // No callback is guaranteed between losing and regaining focus.
    static unsigned render_epoch;
    unsigned epoch = atomic_load_explicit(&vcm_epoch, memory_order_acquire);
    if (!native || render_epoch != epoch) {
        reset_actuators();
        render_epoch = epoch;
    }
    if (native) vibration_values(v);
    float gain = live ? (float)g_settings.rumble_strength / 100.0f : 0.0f, top = (float)rate * .45f;
    float amp[2][2], freq[2][2];
    float native_amp = 0.0f;
    for (int s = 0; s < 2; s++) {
        amp[s][0] = gain * v[s].low_amplitude, amp[s][1] = gain * v[s].high_amplitude;
        if (amp[s][0] > native_amp) native_amp = amp[s][0];
        if (amp[s][1] > native_amp) native_amp = amp[s][1];
        float lo = v[s].low_frequency, hi = v[s].high_frequency;
        freq[s][0] = isfinite(lo) && lo > 0 ? fminf(fmaxf(lo, 20), fminf(1300, top)) : 160;
        freq[s][1] = isfinite(hi) && hi > 0 ? fminf(fmaxf(hi, 20), fminf(1300, top)) : 320;
    }
    const float ka = 1.0f - expf(-1.0f / (float)(rate * .002)), kf = 1.0f - expf(-1.0f / (float)(rate * .001));
    for (int i = 0; i < n; i++) {
        for (int s = 0; s < 2; s++) {
            Actuator *a = &act[s];
            float sum = 0, amps = 0;
            for (int b = 0; b < 2; b++) {
                a->amp[b] += (amp[s][b] - a->amp[b]) * ka;
                a->freq[b] = a->amp[b] < 1e-4f ? freq[s][b] : a->freq[b] + (freq[s][b] - a->freq[b]) * kf;
                a->phase[b] += TAU * a->freq[b] / rate;
                if (a->phase[b] >= TAU) a->phase[b] -= TAU;
                sum += a->amp[b] * (float)sin(a->phase[b]);
                amps += a->amp[b];
            }
            if (amps > 1) sum /= amps;
            (s ? nat_r : nat_l)[i] = sum;
        }
    }
    memset(fx_l, 0, sizeof(float) * (size_t)n);
    memset(fx_r, 0, sizeof(float) * (size_t)n);
    dualsense_fx_render(fx_l, fx_r, n, rate, gain);
    bool cere_active = native && render_ceremony_vcm(fx_l, fx_r, n, rate, gain);
    if (native) render_cinema_vcm(fx_l, fx_r, n, rate, gain, cere_active);
    ds_vcm_duck_mix(l, r, nat_l, nat_r, fx_l, fx_r, n, rate, native_amp, &vcm_duck_gain);
    pthread_mutex_unlock(&vcm_synth_lock);
}

// ------------------------------------------------------------------ USB 4-ch 48 kHz unified audio stream
static void SDLCALL usb_feed(void *userdata, SDL_AudioStream *st, int additional, int total) {
    (void)userdata; (void)total;
    enum { CHUNK = 240 };
    float l[CHUNK], r[CHUNK], spk[CHUNK], buf[CHUNK * USB_CHANNELS];
    int frames = additional / (int)(USB_CHANNELS * sizeof(float));
    uint64_t now = plat_now_ns();
    uint64_t alive = atomic_load_explicit(&alive_ns, memory_order_relaxed);
    bool spk_allow = hd_focus && world_output && within_ns(now, alive, 200000000ull) &&
                     atomic_load_explicit(&g_spk_hw_active, memory_order_relaxed) &&
                     !atomic_load_explicit(&g_headset_fallback, memory_order_relaxed) &&
                     g_settings.dualsense_speaker_mode != DS_SPEAKER_OFF;
    float game_vol = g_settings.volume > 0.0f ? fminf(g_settings.volume, 1.0f) : 0.0f;
    float spk_gain = game_vol * ds_speaker_sw_trim(g_settings.dualsense_speaker_volume);
    while (frames > 0) {
        int n = frames < CHUNK ? frames : CHUNK;
        synth_vcm(l, r, n, USB_RATE);
        ds_speaker_render_bus(spk, n, USB_RATE, spk_allow, spk_gain);
        for (int i = 0; i < n; i++) {
            // Mirror speaker bus to BOTH Ch 0 (FL) and Ch 1 (FR) — HID r[7]=0x30 reads Ch 2 (index 1)!
            buf[i * USB_CHANNELS + 0] = spk[i];
            buf[i * USB_CHANNELS + 1] = spk[i];
            buf[i * USB_CHANNELS + HAPTIC_L] = l[i];
            buf[i * USB_CHANNELS + HAPTIC_R] = r[i];
        }
        SDL_PutAudioStreamData(st, buf, (int)(sizeof(float) * USB_CHANNELS * (size_t)n));
        frames -= n;
    }
}

static SDL_AudioStream *usb_stream;
static SDL_AudioDeviceID usb_device;
static SDL_Gamepad *usb_pad;
static uint64_t usb_next_scan_ns, usb_next_check_ns;
static bool usb_warned;

static bool device_listed(SDL_AudioDeviceID dev) {
    int n = 0;
    bool found = false;
    SDL_AudioDeviceID *ids = SDL_GetAudioPlaybackDevices(&n);
    for (int i = 0; ids && i < n; i++) found |= ids[i] == dev;
    SDL_free(ids);
    return found;
}

static SDL_AudioDeviceID find_device(void) {
    int n = 0;
    SDL_AudioDeviceID found = 0, *ids = SDL_GetAudioPlaybackDevices(&n);
    for (int i = 0; ids && i < n && !found; i++) {
        const char *name = SDL_GetAudioDeviceName(ids[i]);
        if (!name || (!SDL_strcasestr(name, "DualSense") && !SDL_strcasestr(name, "Wireless Controller"))) continue;
        SDL_AudioSpec spec;
        int frames = 0;
        if (!SDL_GetAudioDeviceFormat(ids[i], &spec, &frames)) continue;
        if (ds_log()) LOG("[dualsense] audio device '%s': %d channels, %d Hz\n", name, spec.channels, spec.freq);
        if (spec.channels >= USB_CHANNELS) found = ids[i];
        else if (!usb_warned) {
            usb_warned = true;
            LOG("[dualsense] '%s' has %d audio channels, not 4: no USB HD haptics/speaker (Windows: Sound settings -> Quadraphonic)\n",
                name, spec.channels);
        }
    }
    SDL_free(ids);
    return found;
}

static void usb_close(void) {
    if (!usb_stream) return;
    bump_duck_state(false, false, g_settings.dualsense_speaker_mode);
    SDL_DestroyAudioStream(usb_stream);
    usb_stream = NULL, usb_device = 0, usb_pad = NULL;
    LOG("[dualsense] USB 4-ch HD haptics & speaker stream off\n");
}

static void usb_open(SDL_Gamepad *pad, SDL_AudioDeviceID dev) {
    SDL_AudioSpec spec = {SDL_AUDIO_F32, USB_CHANNELS, USB_RATE};
    const char *h = SDL_GetHint(SDL_HINT_AUDIO_DEVICE_SAMPLE_FRAMES);
    char prev[32] = "";
    bool had = h != NULL;
    if (had) SDL_strlcpy(prev, h, sizeof prev);
    SDL_SetHint(SDL_HINT_AUDIO_DEVICE_SAMPLE_FRAMES, "256");
    SDL_AudioStream *st = SDL_OpenAudioDeviceStream(dev, &spec, usb_feed, NULL);
    if (had) SDL_SetHint(SDL_HINT_AUDIO_DEVICE_SAMPLE_FRAMES, prev);
    else SDL_ResetHint(SDL_HINT_AUDIO_DEVICE_SAMPLE_FRAMES);
    if (!st) {
        LOG("[dualsense] DualSense USB audio device didn't open: %s\n", SDL_GetError());
        return;
    }
    pthread_mutex_lock(&vcm_synth_lock);
    reset_actuators();
    pthread_mutex_unlock(&vcm_synth_lock);
    spk_clear_slots();
    ds_hpf350_init(&g_spk_hpf, USB_RATE);
    g_spk_hpf_inited = true;
    playback_next_check = 0;
    usb_stream = st, usb_device = dev, usb_pad = pad;
    SDL_ResumeAudioStreamDevice(st);
    LOG("[dualsense] USB 4-ch HD haptics & speaker stream on '%s'\n", SDL_GetAudioDeviceName(dev));
}

static bool usb_update(SDL_Gamepad *pad, bool want, uint64_t now) {
    static bool audio_init;
    if (want && !SDL_WasInit(SDL_INIT_AUDIO) && !audio_init)
        audio_init = SDL_InitSubSystem(SDL_INIT_AUDIO);
    want = want && SDL_WasInit(SDL_INIT_AUDIO);
    if (usb_stream && (!want || pad != usb_pad)) usb_close();
    if (usb_stream && now >= usb_next_check_ns) {
        usb_next_check_ns = now + 1000000000ull;
        if (!device_listed(usb_device)) usb_close();
    }
    if (!usb_stream && want && now >= usb_next_scan_ns) {
        usb_next_scan_ns = now + 2000000000ull;
        SDL_AudioDeviceID dev = find_device();
        if (dev) usb_open(pad, dev);
        usb_next_check_ns = now + 1000000000ull;
    }
    return usb_stream != NULL;
}

// ------------------------------------------------------------------ Bluetooth 0x32 3 kHz haptics reports (async worker)
// Packet framing (crc_step, s8, bt_report) is adapted from Pedro-Cesar-Rocha/rx580-SavageWindRecomp (MIT),
// implementing the Sony DualSense Bluetooth HID output report 0x32 wire format documented by SAxense
// (https://apps.sdore.me/SAxense) and ds5-bt-haptics / DS5Dongle (no MPL-2.0 source code copied; see THIRD_PARTY.md).
#define BT_RATE 3000
#define BT_FRAMES 32
#define BT_REPORT 142
#define BT_PERIOD_NS 10666667ull
#define BT_QUIET_LIMIT 48
#define BT_FALLBACK_FAILS 4
#define BT_MAX_FAILS 8
#define BT_BACKOFF_MIN_NS 5000000000ull
#define BT_BACKOFF_MAX_NS 60000000000ull

static uint32_t crc_table[256];

static uint32_t crc_step(uint32_t c, const uint8_t *p, size_t n) {
    if (!crc_table[1])
        for (uint32_t i = 0; i < 256; i++) {
            uint32_t x = i;
            for (int k = 0; k < 8; k++) x = x & 1 ? 0xEDB88320u ^ (x >> 1) : x >> 1;
            crc_table[i] = x;
        }
    for (size_t i = 0; i < n; i++) c = crc_table[(c ^ p[i]) & 0xff] ^ (c >> 8);
    return c;
}

static int8_t s8(float v) {
    static uint32_t d = 0x6b43a9b5u;
    d = d * 1664525u + 1013904223u;
    float a = (float)(d >> 16 & 0xff) / 256.0f, b = (float)(d >> 24) / 256.0f;
    int x = v == 0 ? 0 : (int)lrintf(v * 127 + (a - b));
    return (int8_t)(x > 127 ? 127 : x < -128 ? -128 : x);
}

static void bt_report(uint8_t *rep, const float *l, const float *r, unsigned seq, unsigned counter, bool saxense) {
    memset(rep, 0, BT_REPORT);
    rep[0] = 0x32, rep[1] = (uint8_t)((seq & 15) << 4);
    uint8_t *smp;
    if (saxense) {
        rep[2] = 0x91, rep[3] = 7, rep[4] = 0xFE, rep[9] = 0xFF, rep[10] = (uint8_t)counter;
        rep[11] = 0x92, rep[12] = BT_FRAMES * 2;
        smp = rep + 13;
    } else {
        rep[2] = 0x91, rep[3] = 4, rep[4] = 0x66, rep[5] = 48, rep[6] = 48, rep[7] = (uint8_t)counter;
        rep[8] = 0x92, rep[9] = BT_FRAMES * 2;
        smp = rep + 10;
    }
    for (int i = 0; i < BT_FRAMES; i++) smp[2 * i] = (uint8_t)s8(l[i]), smp[2 * i + 1] = (uint8_t)s8(r[i]);
    static const uint8_t header = 0xA2;
    uint32_t crc = ~crc_step(crc_step(0xFFFFFFFFu, &header, 1), rep, BT_REPORT - 4);
    rep[BT_REPORT - 4] = (uint8_t)crc, rep[BT_REPORT - 3] = (uint8_t)(crc >> 8);
    rep[BT_REPORT - 2] = (uint8_t)(crc >> 16), rep[BT_REPORT - 1] = (uint8_t)(crc >> 24);
}

static void bt_norm_serial_ascii(const char *src, char *dst, size_t cap) {
    if (!cap) return;
    size_t n = 0;
    for (; src && *src && n + 1 < cap; src++) {
        unsigned char c = (unsigned char)*src;
        if (c == ':' || c == '-' || c == ' ' || c == '\t') continue;
        if (c >= 'A' && c <= 'Z') c = (unsigned char)(c - 'A' + 'a');
        dst[n++] = (char)c;
    }
    dst[n] = '\0';
}

static void bt_norm_serial_wide(const wchar_t *src, char *dst, size_t cap) {
    if (!cap) return;
    size_t n = 0;
    for (; src && *src && n + 1 < cap; src++) {
        wchar_t c = *src;
        if (c == L':' || c == L'-' || c == L' ' || c == L'\t') continue;
        if (c >= L'A' && c <= L'Z') c = (wchar_t)(c - L'A' + L'a');
        if (c > 0 && c < 128) dst[n++] = (char)c;
    }
    dst[n] = '\0';
}

typedef struct {
    SDL_Gamepad *pad;  // opaque token for change detection; never dereferenced on the worker thread
    char path[512];
    char serial[128];  // normalized lowercase serial without ':'/'-'
    unsigned short vid, pid;
} BtTarget;

static bool bt_target_same(const BtTarget *a, const BtTarget *b) {
    return a->pad == b->pad && a->vid == b->vid && a->pid == b->pid &&
           !strcmp(a->path, b->path) && !strcmp(a->serial, b->serial);
}

// Worker thread only: opens this exact controller's Bluetooth HID handle without ever picking another player's pad.
static SDL_hid_device *bt_open_target(const BtTarget *t) {
    SDL_hid_init();
    if (t->path[0]) {
        SDL_hid_device *d = SDL_hid_open_path(t->path);
        if (d) return d;
    }
    // Never fall back to an arbitrary Bluetooth DualSense if serial is unavailable: a second player's pad could be picked.
    if (!t->serial[0]) return NULL;
    unsigned short vid = t->vid ? t->vid : 0x054c;
    unsigned short pids[2] = {t->pid ? t->pid : 0x0ce6, t->pid ? 0 : 0x0df2};
    SDL_hid_device *d = NULL;
    for (int k = 0; k < 2 && pids[k] && !d; k++) {
        SDL_hid_device_info *all = SDL_hid_enumerate(vid, pids[k]);
        for (SDL_hid_device_info *i = all; i && !d; i = i->next) {
            if (i->bus_type != SDL_HID_API_BUS_BLUETOOTH || !i->path || !i->serial_number) continue;
            char norm[128];
            bt_norm_serial_wide(i->serial_number, norm, sizeof norm);
            if (norm[0] && !strcmp(norm, t->serial)) d = SDL_hid_open_path(i->path);
        }
        SDL_hid_free_enumeration(all);
    }
    return d;
}

static pthread_mutex_t bt_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t bt_cond = PTHREAD_COND_INITIALIZER;
static pthread_cond_t bt_state_cond = PTHREAD_COND_INITIALIZER;
static bool bt_worker_started;
static bool bt_worker_idle = true;
static bool bt_try_pending;
static BtTarget bt_target;
static uint64_t bt_backoff_ns = BT_BACKOFF_MIN_NS;
static uint64_t bt_retry_at_ns;
static _Atomic bool bt_want;
static _Atomic bool bt_confirmed;
static _Atomic uint64_t bt_req_gen;
static _Atomic uint64_t bt_active_gen;

static void bt_note_failure_locked(uint64_t my_gen) {
    if (atomic_load_explicit(&bt_req_gen, memory_order_acquire) == my_gen &&
        atomic_load_explicit(&bt_want, memory_order_acquire)) {
        uint64_t delay = bt_backoff_ns ? bt_backoff_ns : BT_BACKOFF_MIN_NS;
        bt_retry_at_ns = plat_now_ns() + delay;
        bt_backoff_ns = delay < BT_BACKOFF_MAX_NS / 2 ? delay * 2 : BT_BACKOFF_MAX_NS;
    }
}

static void *bt_worker(void *arg) {
    (void)arg;
    const char *f = getenv("SAVAGEWIND_DS_BT_FORMAT");
    bool saxense = f && !strcmp(f, "saxense");
    uint8_t rep[BT_REPORT];
    float l[BT_FRAMES], r[BT_FRAMES];
    float zeros[BT_FRAMES] = {0};
    for (;;) {
        BtTarget req;
        uint64_t my_gen;
        pthread_mutex_lock(&bt_lock);
        while (!atomic_load_explicit(&bt_want, memory_order_relaxed) || !bt_try_pending) {
            bt_worker_idle = true;
            pthread_cond_broadcast(&bt_state_cond);
            pthread_cond_wait(&bt_cond, &bt_lock);
        }
        bt_try_pending = false;
        bt_worker_idle = false;
        req = bt_target;
        my_gen = atomic_load_explicit(&bt_req_gen, memory_order_acquire);
        pthread_mutex_unlock(&bt_lock);

        SDL_hid_device *dev = bt_open_target(&req);
        if (!dev) {
            static uint64_t logged_gen = UINT64_MAX;
            if (logged_gen != my_gen) {
                logged_gen = my_gen;
                LOG("[dualsense] Bluetooth HID handle unavailable (fallback to SDL rumble): %s\n", SDL_GetError());
            }
            pthread_mutex_lock(&bt_lock);
            bt_note_failure_locked(my_gen);
            pthread_mutex_unlock(&bt_lock);
            continue;
        }

        // Probe with one silent 0x32 report BEFORE marking HD haptics active: if another app holds exclusive write
        // access (SDL opened a read-only handle on Windows), normal SDL rumble stays uninterrupted.
        unsigned seq = 0, counter = 0;
        bt_report(rep, zeros, zeros, seq++, counter++, saxense);
        if (SDL_hid_write(dev, rep, sizeof rep) < 0) {
            static uint64_t logged_probe_gen = UINT64_MAX;
            if (logged_probe_gen != my_gen) {
                logged_probe_gen = my_gen;
                LOG("[dualsense] Bluetooth haptics write denied (fallback to SDL rumble): %s\n", SDL_GetError());
            }
            SDL_hid_close(dev);
            pthread_mutex_lock(&bt_lock);
            bt_note_failure_locked(my_gen);
            pthread_mutex_unlock(&bt_lock);
            continue;
        }

        bool still_wanted = false;
        pthread_mutex_lock(&bt_lock);
        if (atomic_load_explicit(&bt_want, memory_order_acquire) &&
            atomic_load_explicit(&bt_req_gen, memory_order_acquire) == my_gen) {
            pthread_mutex_lock(&vcm_synth_lock);
            reset_actuators();
            pthread_mutex_unlock(&vcm_synth_lock);
            bt_backoff_ns = BT_BACKOFF_MIN_NS;
            bt_retry_at_ns = 0;
            atomic_store_explicit(&bt_active_gen, my_gen, memory_order_release);
            atomic_store_explicit(&bt_confirmed, true, memory_order_release);
            pthread_cond_broadcast(&bt_state_cond);
            still_wanted = true;
        }
        pthread_mutex_unlock(&bt_lock);
        if (!still_wanted) {
            SDL_hid_close(dev);
            continue;
        }

        LOG("[dualsense] HD haptics over Bluetooth on (report 0x32, 3 kHz)\n");
        unsigned quiet = 1, fails = 0;  // (probe packet was silent)
        bool failed_out = false;
        uint64_t next = plat_now_ns() + BT_PERIOD_NS;
        while (atomic_load_explicit(&bt_want, memory_order_acquire) &&
               atomic_load_explicit(&bt_req_gen, memory_order_acquire) == my_gen) {
            synth_vcm(l, r, BT_FRAMES, BT_RATE);
            bool silent = true;
            for (int i = 0; i < BT_FRAMES && silent; i++) silent = fabsf(l[i]) < 1.0f / 256 && fabsf(r[i]) < 1.0f / 256;
            quiet = silent ? quiet + 1 : 0;
            if (quiet < BT_QUIET_LIMIT) {
                bt_report(rep, l, r, seq++, counter++, saxense);
                if (SDL_hid_write(dev, rep, sizeof rep) < 0) {
                    if (!fails++) LOG("[dualsense] Bluetooth haptics report not sent: %s\n", SDL_GetError());
                    if (fails == BT_FALLBACK_FAILS) {
                        pthread_mutex_lock(&bt_lock);
                        atomic_store_explicit(&bt_confirmed, false, memory_order_release);
                        pthread_cond_broadcast(&bt_state_cond);
                        pthread_mutex_unlock(&bt_lock);
                    }
                    if (fails >= BT_MAX_FAILS) {
                        failed_out = true;
                        break;
                    }
                } else if (fails) {
                    bool was_dropped = fails >= BT_FALLBACK_FAILS;
                    fails = 0;
                    if (was_dropped) {
                        pthread_mutex_lock(&bt_lock);
                        if (atomic_load_explicit(&bt_want, memory_order_acquire) &&
                            atomic_load_explicit(&bt_req_gen, memory_order_acquire) == my_gen) {
                            atomic_store_explicit(&bt_confirmed, true, memory_order_release);
                            pthread_cond_broadcast(&bt_state_cond);
                        }
                        pthread_mutex_unlock(&bt_lock);
                    }
                }
            }
            if (!atomic_load_explicit(&bt_want, memory_order_acquire) ||
                atomic_load_explicit(&bt_req_gen, memory_order_acquire) != my_gen)
                break;
            uint64_t now = plat_now_ns();
            if (now > next + 50000000ull || next > now + 50000000ull) next = now;
            else plat_wait_until_ns(next);
            next += BT_PERIOD_NS;
        }

        atomic_store_explicit(&bt_confirmed, false, memory_order_release);
        SDL_hid_close(dev);
        LOG("[dualsense] HD haptics over Bluetooth off\n");
        if (failed_out) {
            pthread_mutex_lock(&bt_lock);
            bt_note_failure_locked(my_gen);
            pthread_mutex_unlock(&bt_lock);
        }
    }
    return NULL;
}

static void bt_close(void) {
    pthread_mutex_lock(&bt_lock);
    bool had = atomic_load_explicit(&bt_want, memory_order_relaxed);
    atomic_store_explicit(&bt_want, false, memory_order_release);
    atomic_store_explicit(&bt_confirmed, false, memory_order_release);
    bt_try_pending = false;
    bt_backoff_ns = BT_BACKOFF_MIN_NS;
    bt_retry_at_ns = 0;
    memset(&bt_target, 0, sizeof bt_target);
    if (had) {
        atomic_fetch_add_explicit(&bt_req_gen, 1, memory_order_acq_rel);
        pthread_cond_signal(&bt_cond);
    }
    pthread_mutex_unlock(&bt_lock);
}

static void bt_close_if_pad(SDL_Gamepad *gone) {
    if (!gone) return;
    pthread_mutex_lock(&bt_lock);
    bool match = bt_target.pad == gone;
    pthread_mutex_unlock(&bt_lock);
    if (match) bt_close();
}

static bool bt_is_confirmed(SDL_Gamepad *pad) {
    if (!pad) return false;
    pthread_mutex_lock(&bt_lock);
    uint64_t gen = atomic_load_explicit(&bt_req_gen, memory_order_acquire);
    bool ok = bt_target.pad == pad &&
              atomic_load_explicit(&bt_want, memory_order_acquire) &&
              atomic_load_explicit(&bt_confirmed, memory_order_acquire) &&
              atomic_load_explicit(&bt_active_gen, memory_order_acquire) == gen;
    pthread_mutex_unlock(&bt_lock);
    return ok;
}

static bool bt_update(SDL_Gamepad *pad, bool want, uint64_t now) {
    if (!want || !pad) {
        bt_close();
        return false;
    }
    BtTarget cur = {0};
    cur.pad = pad;
    cur.vid = SDL_GetGamepadVendor(pad);
    cur.pid = SDL_GetGamepadProduct(pad);
    const char *p = SDL_GetGamepadPath(pad);
    if (p) snprintf(cur.path, sizeof cur.path, "%s", p);
    bt_norm_serial_ascii(SDL_GetGamepadSerial(pad), cur.serial, sizeof cur.serial);

    pthread_mutex_lock(&bt_lock);
    if (!bt_worker_started) {
        pthread_t t;
        if (pthread_create(&t, NULL, bt_worker, NULL) == 0) {
            pthread_detach(t);
            bt_worker_started = true;
        }
    }
    if (!bt_worker_started) {
        pthread_mutex_unlock(&bt_lock);
        return false;
    }
    bool was_want = atomic_load_explicit(&bt_want, memory_order_relaxed);
    if (!was_want || !bt_target_same(&bt_target, &cur)) {
        bt_target = cur;
        atomic_store_explicit(&bt_want, true, memory_order_release);
        atomic_store_explicit(&bt_confirmed, false, memory_order_release);
        atomic_fetch_add_explicit(&bt_req_gen, 1, memory_order_acq_rel);
        bt_backoff_ns = BT_BACKOFF_MIN_NS;
        bt_retry_at_ns = 0;
        bt_try_pending = true;
        pthread_cond_signal(&bt_cond);
    } else if (bt_worker_idle && !bt_try_pending && now >= bt_retry_at_ns) {
        bt_try_pending = true;
        pthread_cond_signal(&bt_cond);
    }
    uint64_t gen = atomic_load_explicit(&bt_req_gen, memory_order_acquire);
    bool active = atomic_load_explicit(&bt_confirmed, memory_order_acquire) &&
                  atomic_load_explicit(&bt_active_gen, memory_order_acquire) == gen;
    pthread_mutex_unlock(&bt_lock);
    return active;
}

static bool hd_update(SDL_Gamepad *pad, uint64_t now, bool *out_usb) {
    bool want_hd = g_settings.dualsense_haptics && g_settings.rumble && is_dualsense(pad);
    bool want_spk = is_dualsense(pad) && g_settings.dualsense_speaker_mode != DS_SPEAKER_OFF;
    bool wireless = is_dualsense(pad) && SDL_GetGamepadConnectionState(pad) == SDL_JOYSTICK_CONNECTION_WIRELESS;
    bool want_usb = (want_hd || want_spk) && !wireless;
    bool want_bt = want_hd && wireless;
    // Close any inactive transport BEFORE opening the active one so both threads never share act[] / vcm_duck_gain.
    if (!want_bt) bt_close();
    if (!want_usb) usb_close();
    bool usb = usb_update(pad, want_usb, now);
    bool bt = bt_update(pad, want_bt, now);
    if (out_usb) *out_usb = usb;
    // Report HD haptics active ONLY when VCM actuators are actually driven (USB Ch 3-4 or BT 0x32).
    return (usb && want_hd) || bt;
}

// ------------------------------------------------------------------ Adaptive Triggers (R2 + L2)
typedef struct { uint8_t r[11], l[11]; uint16_t press[2], hold[2]; } Triggers;
#define PULL(tenths) ((uint16_t)((tenths) * 3276.7f))

static void trig_off(uint8_t *e) {
    memset(e, 0, 11);
    e[0] = 0x05;
}

static void trig_zones(uint8_t *e, const uint8_t z[10]) {
    unsigned zones = 0;
    uint32_t force = 0;
    for (int i = 0; i < 10; i++) {
        int s = z[i];
        if (s <= 0) continue;
        if (s > 8) s = 8;
        zones |= 1u << i;
        force |= (uint32_t)((s - 1) & 7) << (3 * i);
    }
    memset(e, 0, 11);
    if (!zones) {
        e[0] = 0x05;
        return;
    }
    e[0] = 0x21, e[1] = zones & 0xff, e[2] = zones >> 8 & 0xff;
    e[3] = force & 0xff, e[4] = force >> 8 & 0xff, e[5] = force >> 16 & 0xff, e[6] = force >> 24 & 0xff;
}

static void trig_zones_lerp(uint8_t *e, const uint8_t a[10], const uint8_t b[10], float p) {
    if (p < 0.0f) p = 0.0f;
    if (p > 1.0f) p = 1.0f;
    uint8_t z[10];
    for (int i = 0; i < 10; i++) {
        int v = (int)lroundf((float)a[i] + ((float)b[i] - (float)a[i]) * p);
        z[i] = (uint8_t)(v < 0 ? 0 : v > 8 ? 8 : v);
    }
    trig_zones(e, z);
}

static _Atomic uint64_t te_ns[DS_TE_COUNT];
static _Atomic int te_arg[DS_TE_COUNT];
static _Atomic unsigned te_count[DS_TE_COUNT];

static _Atomic uint64_t g_guard_just_ns;
static _Atomic uint64_t g_dodge_ns;
static _Atomic uint64_t g_exhausted_ns;
static _Atomic bool g_stam_exhausted_latch;
static _Atomic uint64_t g_combat_ns;
static _Atomic bool g_blood_moon_music;

static DsBowTracker g_bow_tracker;
static _Atomic uint32_t g_bow_cur_state;
static _Atomic bool g_bow_allow_draw;
static _Atomic int g_bow_axis = 1, g_guard_axis;
static bool tpulled[2], guard_raised, magnet_held, trigger_dirty;
static unsigned action_axes = 3;
static _Atomic uint64_t g_bow_shot_clear_ns;

int dualsense_action_axis(bool bow) {
    return atomic_load_explicit(bow ? &g_bow_axis : &g_guard_axis, memory_order_relaxed);
}

static int bound_axis(int host) {
    return host == PADB_LTRIGGER ? 0 : host == PADB_RTRIGGER ? 1 : -1;
}

static int action_axis(int primary, int alt, int last, unsigned *mask) {
    int a = bound_axis(primary), b = bound_axis(alt);
    if (a >= 0) *mask |= 1u << a;
    if (b >= 0) *mask |= 1u << b;
    if (a >= 0 && tpulled[a]) return a;
    if (b >= 0 && tpulled[b]) return b;
    // Keep the hand that actually released the string until the next press.
    if (last >= 0 && (last == a || last == b)) return last;
    return a >= 0 ? a : b;
}

int dualsense_bind_triggers(int bow, int bow_alt, int guard, int guard_alt, bool holding_magnet) {
    unsigned mask = 0;
    int b = action_axis(bow, bow_alt, g_bow_axis, &mask);
    int g = action_axis(guard, guard_alt, g_guard_axis, &mask);
    trigger_dirty |= mask != action_axes || b != g_bow_axis || g != g_guard_axis || holding_magnet != magnet_held;
    action_axes = mask;
    g_bow_axis = b;
    g_guard_axis = g;
    magnet_held = holding_magnet;
    return b == 0 ? TENSION_LEFT : b == 1 ? TENSION_RIGHT : TENSION_NONE;
}

void dualsense_note_guard_just(void) { atomic_store_explicit(&g_guard_just_ns, plat_now_ns(), memory_order_relaxed); }
void dualsense_note_dodge(void) { atomic_store_explicit(&g_dodge_ns, plat_now_ns(), memory_order_relaxed); }
void dualsense_set_blood_moon(bool active) { atomic_store_explicit(&g_blood_moon_music, active, memory_order_relaxed); }

bool dualsense_recent_parry(uint64_t now) {
    return within_ns(now, atomic_load_explicit(&g_parry_hit_ns, memory_order_relaxed), MS(120));
}

static void dualsense_speaker_parry_clang(float gain) {
    if (!atomic_load_explicit(&g_spk_hw_active, memory_order_relaxed) ||
        atomic_load_explicit(&g_headset_fallback, memory_order_relaxed) ||
        g_settings.dualsense_speaker_mode == DS_SPEAKER_OFF || gain <= 1e-4f) return;
    uint64_t now = plat_now_ns();
    if (!claim_cue(&g_parry_spk_last_ns, now, MS(120))) return;
    dualsense_speaker_play_clip(DS_CLIP_PARRY, gain);
}

void dualsense_parry(bool with_clang) {
    uint64_t now = plat_now_ns();
    if (with_clang) {
        if (!claim_cue(&g_parry_hit_ns, now, MS(120))) return;
        atomic_store_explicit(&g_guard_just_ns, 0, memory_order_relaxed);
    }
    dualsense_glow(DS_GLOW_PARRY, 1.0f);
    dualsense_fx_impact(0.75f, with_clang ? (g_guard_axis == 1 ? 2 : 1) : 0, 140.0f, 35.0f);
    if (with_clang) dualsense_speaker_parry_clang(0.72f);
}

void dualsense_slowmo_enter(void) {
    uint64_t now = plat_now_ns();
    if (!claim_cue(&g_slowmo_enter_last_ns, now, MS(600))) return;
    dualsense_glow(DS_GLOW_SLOWMO, 1.0f);
    dualsense_fx_vcm_pulse(0.38f, 68.0f, 85.0f);
    dualsense_speaker_play_clip(DS_CLIP_SLOWMO_ENTER, 0.58f);
}

void dualsense_bow_state(uint32_t raw_state, uint64_t now_ns) {
    bool released = false, allow_draw = false;
    uint32_t old = g_bow_tracker.prev_state;
    ds_bow_transition(&g_bow_tracker, raw_state, now_ns, &released, &allow_draw);
    trigger_dirty |= old != g_bow_tracker.prev_state;
    atomic_store_explicit(&g_bow_cur_state, g_bow_tracker.prev_state, memory_order_relaxed);
    atomic_store_explicit(&g_bow_allow_draw, allow_draw, memory_order_relaxed);
    if (released) {
        // #1676: immediately clear bow trigger and fire phase-locked VCM recoil + speaker bowstring twang!
        atomic_store_explicit(&g_bow_shot_clear_ns, now_ns, memory_order_relaxed);
        dualsense_fx_bow_release();
    }
}

void dualsense_trigger_event(int ev, int arg) {
    if (ev <= DS_TE_NONE || ev >= DS_TE_COUNT) return;
    uint64_t now = plat_now_ns();
    atomic_store_explicit(&te_arg[ev], arg, memory_order_relaxed);
    atomic_fetch_add_explicit(&te_count[ev], 1, memory_order_relaxed);
    atomic_store_explicit(&te_ns[ev], now, memory_order_relaxed);
    // Single-shot atomic consumption: fire at most ONCE per perfect guard or perfect dodge (never 200x/sec in Flurry Rush!).
    if (ev == DS_TE_GUARD) {
        atomic_store_explicit(&g_combat_ns, now, memory_order_relaxed);
        uint64_t gj = atomic_load_explicit(&g_guard_just_ns, memory_order_relaxed);
        int pct = g_settings.perfect_guard_window;
        uint64_t gate = MS(133) * (pct > 100 ? pct : 100) / 100;
        if (within_ns(now, gj, gate) &&
            atomic_compare_exchange_strong_explicit(&g_guard_just_ns, &gj, 0, memory_order_relaxed, memory_order_relaxed))
            dualsense_parry(true);
    } else if (ev == DS_TE_SLOWMO) {
        dualsense_glow(DS_GLOW_SLOWMO, 1.0f);
        uint64_t dj = atomic_load_explicit(&g_dodge_ns, memory_order_relaxed);
        if (within_ns(now, dj, MS(700)) &&
            atomic_compare_exchange_strong_explicit(&g_dodge_ns, &dj, 0, memory_order_relaxed, memory_order_relaxed)) {
            dualsense_glow(DS_GLOW_PARRY, 1.0f);
            dualsense_slowmo_enter();
        }
    }
}

static uint64_t since(int ev, uint64_t now) {
    uint64_t t = atomic_load_explicit(&te_ns[ev], memory_order_relaxed);
    if (!t) return UINT64_MAX;
    return now <= t ? 0 : now - t;
}

float dualsense_thunder_gain(uint64_t now) {
    uint64_t age = since(DS_TE_HURT, now);
    if (age >= MS(300)) return 1;
    return age <= MS(120) ? .25f : .25f + .75f * (float)(age - MS(120)) / MS(180);
}

// Responsive hold-to-draw / release-to-shoot trigger thresholds (32% press, 18% release hysteresis)
#define TRIG_PRESS_PCT 3.2f
#define TRIG_HOLD_PCT  1.8f
#define DRAW_MS        450

static uint64_t draw_ns;

static void trig_choose(Triggers *t, bool play, int bow_tension_hint, bool slowmo_active, uint64_t now) {
    memset(t->press, 0, sizeof t->press), memset(t->hold, 0, sizeof t->hold);
    if (!play) {
        trig_off(t->r), trig_off(t->l);
        draw_ns = 0;
        return;
    }
    int bow_side = g_bow_axis, shd_side = g_guard_axis;
    for (int side = 0; side < 2; side++) {
        if (!(action_axes & (1u << side))) continue;
        t->press[side] = PULL(TRIG_PRESS_PCT);
        t->hold[side] = PULL(TRIG_HOLD_PCT);
    }

    uint32_t bow_cur = atomic_load_explicit(&g_bow_cur_state, memory_order_relaxed);
    bool bow_allow = atomic_load_explicit(&g_bow_allow_draw, memory_order_relaxed) || bow_tension_hint != TENSION_NONE;
#ifdef SW_RUNTIME
    bool aiming = input_aiming();
#else
    bool aiming = bow_allow;
#endif
    // #1676 safety: if bow just released (or broke on release), keep the bow trigger strictly off (0x05) so it never latches heavy.
    uint64_t shot_clear = atomic_load_explicit(&g_bow_shot_clear_ns, memory_order_relaxed);
    bool bow_shot_slack = bow_cur == DS_BOW_SHOT ||
                          (!bow_allow && (within_ns(now, shot_clear, MS(180)) || since(DS_TE_BOW_RELEASE, now) < MS(110)));

    bool zl = shd_side >= 0 && tpulled[shd_side] && guard_raised;
    bool zr = bow_side >= 0 && tpulled[bow_side];
    bool bow_active = !bow_shot_slack && zr &&
                      ((aiming && bow_allow) || (bow_tension_hint != TENSION_NONE));
    bool bow_nocking = bow_active && (bow_cur == DS_BOW_NOCK || bow_cur == DS_BOW_NOCK_AGAIN);
    bool bow_drawing = bow_active && !bow_nocking;
    if (!bow_drawing) draw_ns = 0;
    else if (!draw_ns) draw_ns = now;

    // Exclusively smooth sustained 0x21 hold curves on L2/R2 (zero 0x26/0x23/0x27 mechanical stepper clacking;
    // silent VCM HD haptics carry climbing, swimming, hooves, impacts, blasts, lock-on, ticks, and shocks).
    static const uint8_t k_magne_hold[10] = {0, 0, 1, 1, 2, 2, 2, 3, 3, 3};
    if (!zl && !bow_active && magnet_held) {
        trig_zones(t->l, k_magne_hold);
        trig_zones(t->r, k_magne_hold);
        draw_ns = 0;
        return;
    }

    trig_off(t->l);
    trig_off(t->r);
    uint8_t *bow_t = bow_side == 0 ? t->l : t->r;
    uint8_t *shd_t = shd_side == 1 ? t->r : t->l;

    // BotW Bow R2 (L2 if left-handed): 0x21 continuous 10-zone progressive bowstring tension (NO 0x22 gun-wall collapse!).
    // Flat-ground bow: comfortable light-to-medium progressive draw {0,0,1,2,2,3,4,5,5,6}.
    // Bullet Time bow: distinctly heavier, tauter draw {0,1,3,5,6,7,8,8,8,8} immediately felt in mid-air slow-mo!
    static const uint8_t k_bow_nock[10]        = {0, 0, 1, 1, 2, 2, 3, 3, 4, 4};
    static const uint8_t k_bow_full[10]        = {0, 0, 1, 2, 2, 3, 4, 5, 5, 6};
    static const uint8_t k_bow_slowmo_nock[10] = {0, 1, 2, 4, 5, 6, 7, 7, 8, 8};
    static const uint8_t k_bow_slowmo[10]      = {0, 1, 3, 5, 6, 7, 8, 8, 8, 8};
    bool in_slowmo = slowmo_active || since(DS_TE_SLOWMO, now) < MS(350);
    if (bow_shot_slack || !bow_active) {
        trig_off(bow_t);
    } else if (bow_nocking) {
        trig_zones(bow_t, in_slowmo ? k_bow_slowmo_nock : k_bow_nock);
    } else {
        float p = now > draw_ns ? (float)(now - draw_ns) / (float)MS(DRAW_MS) : 0.0f;
        float s = since(DS_TE_BOW_DRAW, now) < MS(400) ? te_arg[DS_TE_BOW_DRAW] / 5.0f : 0.0f;
        if (s > p) p = s;
        if (p > 1.0f) p = 1.0f;
        if (in_slowmo) trig_zones_lerp(bow_t, k_bow_slowmo_nock, k_bow_slowmo, p);
        else trig_zones_lerp(bow_t, k_bow_nock, k_bow_full, p);
    }

    // Shield trigger (L2 right-handed, R2 left-handed): continuous 0x21 steady hold weight, smoothly bracing on block hits, 0x05 idle.
    static const uint8_t k_shield_hold[10]  = {0, 0, 0, 1, 2, 2, 3, 3, 4, 4};
    static const uint8_t k_shield_brace[10] = {0, 0, 1, 2, 3, 4, 5, 6, 7, 7};
    int g = te_arg[DS_TE_GUARD];
    g = g < 0 ? 0 : g > 3 ? 3 : g;
    if (zl && !(bow_active && bow_side == shd_side)) {
        if (since(DS_TE_GUARD, now) < MS(160 + 40 * g))
            trig_zones_lerp(shd_t, k_shield_hold, k_shield_brace, 0.55f + 0.15f * (float)g);
        else
            trig_zones(shd_t, k_shield_hold);
    }
}

// ------------------------------------------------------------------ RGB Lightbar + 5 White Player LEDs
typedef struct { uint8_t r, g, b, flicker; uint16_t ms; uint16_t hold_ms; } Glow;
static const Glow glows[DS_GLOW_COUNT] = {
    [DS_GLOW_HURT]       = {255,   0,   0, 0,  670, 220},  // Vivid full-red 220 ms hold + 450 ms smooth decay
    [DS_GLOW_LOW_LIFE]   = {255,   0,   0, 0,  900,   0},  // Pure blood-red #FF0000 lub-dub heartbeat
    [DS_GLOW_SHOCK]      = {255, 225,  60, 1,  550,   0},
    [DS_GLOW_FIRE]       = {255,  85,   0, 1,  750,   0},
    [DS_GLOW_FROST]      = {150, 215, 255, 0,  900,   0},
    [DS_GLOW_GUARDIAN]   = {255,   0,  40, 0,  240,   0},
    [DS_GLOW_STASIS]     = {255, 180,   0, 0,  280,   0},
    [DS_GLOW_MAGNESIS]   = {255,  30, 150, 0,  320,   0},
    [DS_GLOW_CRYONIS]    = { 70, 225, 255, 0,  650,   0},
    [DS_GLOW_BOMB]       = { 40, 140, 255, 0,  500,   0},
    [DS_GLOW_FLASH]      = {220, 240, 255, 1,  550, 120},  // Electric white-blue lightning double-flicker
    [DS_GLOW_HEAL]       = {255,  70, 115, 0,  900,   0},
    [DS_GLOW_SHRINE]     = {  0, 195, 255, 0,  320,   0},
    [DS_GLOW_PARRY]      = {180, 250, 255, 0,  350, 120},  // Cyan-white parry / flurry dodge flash
    [DS_GLOW_SENSOR]     = {  0, 215, 255, 0,  280,   0},  // Sheikah Sensor blue blink
    [DS_GLOW_BLOOD_MOON] = {210,  10,  20, 0, 1500,   0},  // Blood Moon crimson breath
    [DS_GLOW_EXHAUSTED]  = {255, 184,   0, 0, 3000,   0},  // Exhausted stamina fast 3 Hz vivid Amber-Gold #FFB800 blink
    [DS_GLOW_SLOWMO]     = { 70, 245, 255, 0,  350, 200},  // Bullet Time / Link Time Ice-Cyan
    [DS_GLOW_REVALI]     = { 30, 250, 170, 0, 2200, 1100}, // Revali's Gale: Wind Emerald-Cyan
    [DS_GLOW_DARUK]      = {255,  80,  10, 0, 2000, 1000}, // Daruk's Protection: Goron Orange-Red
    [DS_GLOW_URBOSA]     = {255, 220,  15, 0, 2200, 1100}, // Urbosa's Fury: Electric Lightning Gold
    [DS_GLOW_MIPHA]      = { 55, 225, 255, 0, 2800, 1400}, // Mipha's Grace: Healing Aqua Cyan
};

static _Atomic uint64_t glow_ns[DS_GLOW_COUNT];
static _Atomic float glow_amp[DS_GLOW_COUNT];

void dualsense_glow(int kind, float strength) {
    if (kind <= DS_GLOW_NONE || kind >= DS_GLOW_COUNT) return;
    float s = strength < .2f ? .2f : strength > 1.0f ? 1.0f : strength;
    atomic_store_explicit(&glow_amp[kind], s, memory_order_relaxed);
    atomic_store_explicit(&glow_ns[kind], plat_now_ns(), memory_order_release);
}

static void apply_glow(float c[3], int k, const uint64_t glow_ts[DS_GLOW_COUNT],
                       const float glow_strength[DS_GLOW_COUNT], uint64_t now_ns) {
    uint64_t t = glow_ts ? glow_ts[k] : 0;
    if (!t || !glows[k].ms) return;
    uint64_t age = now_ns >= t ? now_ns - t : 0;
    float dur = (float)glows[k].ms * 1e6f;
    if ((float)age >= dur) return;
    float w;
    if (k == DS_GLOW_FLASH) {
        // Crisp 20 Hz-visible lightning double-flicker: Bolt 1 (0..120 ms) -> Dip (120..190 ms) -> Bolt 2 (190..310 ms) -> Fade
        float age_ms = (float)age * 1e-6f;
        float env;
        if (glow_strength && glow_strength[k] < .55f) env = 1 - age_ms / glows[k].ms;
        else if (age_ms <= 120.0f) env = 1.0f;
        else if (age_ms <= 190.0f) env = 0.22f;
        else if (age_ms <= 310.0f) env = 0.88f;
        else {
            float u = (age_ms - 310.0f) / ((float)glows[k].ms - 310.0f);
            env = 0.88f * (1.0f - u) * (1.0f - u);
        }
        w = (glow_strength ? glow_strength[k] : 1.0f) * env;
    } else {
        float hold = (float)glows[k].hold_ms * 1e6f;
        float env = 1.0f;
        if ((float)age > hold && dur > hold) {
            float u = ((float)age - hold) / (dur - hold);
            env = (1.0f - u) * (1.0f - u);
        }
        w = (glow_strength ? glow_strength[k] : 1.0f) * env;
        if (glows[k].flicker) {
            uint32_t h = (uint32_t)(now_ns / 40000000ull) * 2654435761u + (uint32_t)k;
            w *= .45f + .55f * (float)(h >> 24) / 255.0f;
        }
    }
    c[0] += ((float)glows[k].r - c[0]) * w;
    c[1] += ((float)glows[k].g - c[1]) * w;
    c[2] += ((float)glows[k].b - c[2]) * w;
}

static void apply_exhausted_glow(float c[3], const uint64_t glow_ts[DS_GLOW_COUNT],
                                 const float glow_strength[DS_GLOW_COUNT], uint64_t now_ns) {
    uint64_t t = glow_ts ? glow_ts[DS_GLOW_EXHAUSTED] : 0;
    if (!t) return;
    uint64_t age = now_ns >= t ? now_ns - t : 0;
    float dur = (float)glows[DS_GLOW_EXHAUSTED].ms * 1e6f;
    if ((float)age >= dur) return;
    float strength = glow_strength ? glow_strength[DS_GLOW_EXHAUSTED] : 1.0f;
    // Fast 3 Hz vivid Amber-Gold blink: {255, 184, 0} (#FFB800) <-> {70, 42, 0} (B == 0, 100% distinct from red Low HP!)
    float phase = 0.5f + 0.5f * sinf((float)((double)now_ns * 1e-9 * TAU * 3.0));
    float tr =  70.0f + (255.0f -  70.0f) * phase;
    float tg =  42.0f + (184.0f -  42.0f) * phase;
    float tb =   0.0f;
    float w = strength;
    float rem = dur - (float)age;
    if (rem < 300e6f) {
        float u = rem / 300e6f;
        w *= u * u;
    }
    c[0] += (tr - c[0]) * w;
    c[1] += (tg - c[1]) * w;
    c[2] += (tb - c[2]) * w;
}

float ds_low_hp_lub_dub_env(uint64_t now_ns) {
    // Shared 900 ms (~1.11 Hz) lub-dub heartbeat rhythm:
    //   Beat 1 ("lub"):   0..130 ms (peak 1.00 around 45 ms, raised-sine 0 -> 1 -> 0)
    //   Gap:            130..185 ms (0.0)
    //   Beat 2 ("dub"): 185..320 ms (peak 0.78 around 235 ms, raised-sine 0 -> 0.78 -> 0)
    //   Quiet rest:     320..900 ms (0.0)
    float phase_ms = (float)((now_ns % MS(900)) * 1e-6);
    if (phase_ms < 45.0f) {
        return 0.5f - 0.5f * cosf((float)PI * phase_ms / 45.0f);
    }
    if (phase_ms < 130.0f) {
        return 0.5f + 0.5f * cosf((float)PI * (phase_ms - 45.0f) / 85.0f);
    }
    if (phase_ms >= 185.0f && phase_ms < 235.0f) {
        return 0.78f * (0.5f - 0.5f * cosf((float)PI * (phase_ms - 185.0f) / 50.0f));
    }
    if (phase_ms >= 235.0f && phase_ms < 320.0f) {
        return 0.78f * (0.5f + 0.5f * cosf((float)PI * (phase_ms - 235.0f) / 85.0f));
    }
    return 0.0f;
}

bool ds_is_low_hp(bool play, int cur_hearts_q, int max_hearts_q) {
    return play && cur_hearts_q > 0 && cur_hearts_q < max_hearts_q &&
           cur_hearts_q <= 12 && ((float)cur_hearts_q / (float)max_hearts_q <= 0.34f);
}

bool dualsense_heart_alert_allowed(void) {
    int cur, max;
    return !link_health_read(&cur, &max) || ds_is_low_hp(true, cur, max);
}

static void apply_low_hp_color(float c[3], uint64_t now_ns) {
    // Pure blood-red #FF0000 modulated by lub-dub envelope (0.16 dark crimson rest -> 1.00 peak; G == 0, B == 0)
    float br = 0.16f + 0.84f * ds_low_hp_lub_dub_env(now_ns);
    c[0] = 255.0f * br;
    c[1] = 0.0f;
    c[2] = 0.0f;
}

static float sky_color[3];
static uint64_t sky_ns;

static void weather_color(uint8_t out[3], DsWeather weather, uint64_t now) {
    static const uint8_t palette[][3] = {
        [DS_CLEAR] = {20, 215, 55}, [DS_CLOUDY] = {20, 215, 55},
        [DS_RAIN] = {20, 125, 195}, [DS_HEAVY_RAIN] = {18, 88, 158},
        [DS_SNOW] = {194, 217, 239}, [DS_HEAVY_SNOW] = {130, 159, 201},
        [DS_THUNDERSTORM] = {85, 72, 143}, [DS_THUNDER_RAIN] = {54, 81, 140},
        [DS_SUN_SHOWER] = {36, 185, 135},
    };
    if (weather < DS_CLEAR || weather > DS_SUN_SHOWER) weather = DS_CLEAR;
    float intensity = weather == DS_HEAVY_SNOW ? .85f + .15f * ds_snow_gust(weather, now) : 1;
    float k = sky_ns && now >= sky_ns ? 1 - expf(-(float)(now - sky_ns) / 100000000.0f) : 1;
    sky_ns = now;
    for (int i = 0; i < 3; i++) {
        sky_color[i] += (intensity * palette[weather][i] - sky_color[i]) * k;
        out[i] = (uint8_t)lroundf(sky_color[i]);
    }
}

void ds_lightbar_compute_mode(uint8_t out_rgb[3], int lightbar_mode, DsSessionMode mode, const uint8_t *ambient,
                              bool in_combat, bool blood_moon, int cur_hearts_q, int max_hearts_q,
                              const uint64_t glow_ts[DS_GLOW_COUNT], const float glow_strength[DS_GLOW_COUNT],
                              uint64_t now_ns) {
    float c[3] = {20.0f, 215.0f, 55.0f};  // Layer 9: Link Classic Hero Green ambient
    if (mode == DS_MODE_PAUSED) {
        c[0] = 8.0f, c[1] = 70.0f, c[2] = 20.0f;  // Softly dimmed Hero Green in menus/pause/title
    } else if (mode == DS_MODE_CUTSCENE) {
        // Cinema blackout during in-engine cutscenes and pre-rendered movies; subtle dark crimson breath for Blood Moon cutscenes.
        if (lightbar_mode == DS_LIGHTBAR_DYNAMIC && blood_moon) {
            float breath = 0.35f + 0.65f * (0.5f + 0.5f * sinf((float)((double)now_ns * 1e-9 * TAU * 0.45)));
            c[0] = 115.0f * breath;
            c[1] =   5.0f * breath;
            c[2] =  11.0f * breath;
        } else {
            c[0] = 0.0f, c[1] = 0.0f, c[2] = 0.0f;
        }
    } else if (mode == DS_MODE_DIALOGUE) {
        // Keep calm scene ambiance during NPC dialogue without menu-green snap, combat orange, or low-HP flashing.
        if (lightbar_mode == DS_LIGHTBAR_HEALTH) {
            if (cur_hearts_q >= 0 && max_hearts_q > 0 && (float)cur_hearts_q / (float)max_hearts_q <= 0.60f)
                c[0] = 240.0f, c[1] = 185.0f, c[2] = 20.0f;
        } else {
            if (ambient) for (int i = 0; i < 3; i++) c[i] = ambient[i];
            if (blood_moon) {
                float breath = 0.45f + 0.55f * (0.5f + 0.5f * sinf((float)((double)now_ns * 1e-9 * TAU * 0.45)));
                c[0] = 210.0f * breath;
                c[1] =  10.0f * breath;
                c[2] =  20.0f * breath;
            }
        }
    } else if (lightbar_mode == DS_LIGHTBAR_HEALTH) {
        bool low_hp = ds_is_low_hp(true, cur_hearts_q, max_hearts_q);
        if (low_hp) {
            apply_low_hp_color(c, now_ns);
        } else if (cur_hearts_q >= 0 && max_hearts_q > 0) {
            float frac = (float)cur_hearts_q / (float)max_hearts_q;
            if (frac > 0.60f) {
                c[0] = 20.0f, c[1] = 215.0f, c[2] = 55.0f;
            } else {
                c[0] = 240.0f, c[1] = 185.0f, c[2] = 20.0f;
            }
            apply_exhausted_glow(c, glow_ts, glow_strength, now_ns);
        } else {
            apply_exhausted_glow(c, glow_ts, glow_strength, now_ns);
        }
        // Vivid full-red Hurt flash always overlays at top priority in Health mode too
        apply_glow(c, DS_GLOW_HURT, glow_ts, glow_strength, now_ns);
    } else {
        // Dynamic mode priority stack (9 lowest -> 1 highest):
        // 8. Rain Cool Blue-Teal / Combat Warm Amber / Shrine / Weather / Elemental flashes
        if (ambient) for (int i = 0; i < 3; i++) c[i] = ambient[i];
        if (in_combat) c[0] = 195.0f, c[1] =  95.0f, c[2] =  25.0f;
        static const uint8_t layer8[] = {
            DS_GLOW_SHRINE, DS_GLOW_HEAL, DS_GLOW_FROST, DS_GLOW_FIRE,
            DS_GLOW_GUARDIAN, DS_GLOW_SHOCK,
        };
        for (size_t i = 0; i < sizeof layer8; i++) apply_glow(c, layer8[i], glow_ts, glow_strength, now_ns);

        // 7. Blood Moon Crimson Breath
        if (blood_moon) {
            float breath = 0.45f + 0.55f * (0.5f + 0.5f * sinf((float)((double)now_ns * 1e-9 * TAU * 0.45)));
            c[0] = 210.0f * breath;
            c[1] =  10.0f * breath;
            c[2] =  20.0f * breath;
        } else {
            apply_glow(c, DS_GLOW_BLOOD_MOON, glow_ts, glow_strength, now_ns);
        }

        // 6. Runes (Bomb, Cryonis, Stasis, Magnesis) & Sheikah Sensor Blink
        static const uint8_t layer6[] = {
            DS_GLOW_BOMB, DS_GLOW_CRYONIS, DS_GLOW_STASIS, DS_GLOW_MAGNESIS, DS_GLOW_SENSOR,
        };
        for (size_t i = 0; i < sizeof layer6; i++) apply_glow(c, layer6[i], glow_ts, glow_strength, now_ns);

        // 5b. Exhausted Stamina Touchpad RGB Lightbar Flash (fast 3 Hz vivid Amber-Gold #FFB800, above runes/blood moon/weather)
        apply_exhausted_glow(c, glow_ts, glow_strength, now_ns);

        // 5. Low HP Pure Blood-Red (#FF0000) 900 ms Lub-Dub Heartbeat
        if (ds_is_low_hp(true, cur_hearts_q, max_hearts_q)) {
            apply_low_hp_color(c, now_ns);
        } else if ((cur_hearts_q < 0 || max_hearts_q <= 0) && glow_ts &&
                   within_ns(now_ns, glow_ts[DS_GLOW_LOW_LIFE], MS(900))) {
            apply_low_hp_color(c, now_ns);
        }

        // 4. Bullet Time / Link Time Ice-Cyan
        apply_glow(c, DS_GLOW_SLOWMO, glow_ts, glow_strength, now_ns);

        // 3. Four Champion Abilities (most recently triggered active Champion wins)
        static const uint8_t champs[4] = {DS_GLOW_REVALI, DS_GLOW_DARUK, DS_GLOW_URBOSA, DS_GLOW_MIPHA};
        int best_champ = DS_GLOW_NONE;
        uint64_t best_ts = 0;
        for (int i = 0; i < 4; i++) {
            int k = champs[i];
            uint64_t t = glow_ts ? glow_ts[k] : 0;
            if (!t) continue;
            uint64_t age = now_ns >= t ? now_ns - t : 0;
            if (age < (uint64_t)glows[k].ms * 1000000ull && t >= best_ts) {
                best_ts = t;
                best_champ = k;
            }
        }
        if (best_champ != DS_GLOW_NONE) apply_glow(c, best_champ, glow_ts, glow_strength, now_ns);

        // 2b. Thunderstorm / Lightning Electric White-Blue Double-Flicker (right below Hurt & Parry!)
        apply_glow(c, DS_GLOW_FLASH, glow_ts, glow_strength, now_ns);

        // 2. Perfect Parry / Flurry Dodge Cyan-White Flash
        apply_glow(c, DS_GLOW_PARRY, glow_ts, glow_strength, now_ns);

        // 1. Hurt Vivid Red Flash (TOP PRIORITY!)
        apply_glow(c, DS_GLOW_HURT, glow_ts, glow_strength, now_ns);
    }
    for (int i = 0; i < 3; i++)
        out_rgb[i] = (uint8_t)lroundf(c[i] < 0.0f ? 0.0f : c[i] > 255.0f ? 255.0f : c[i]);
}

void ds_lightbar_compute(uint8_t out_rgb[3], int lightbar_mode, bool play, const uint8_t *ambient, bool in_combat,
                         bool blood_moon, int cur_hearts_q, int max_hearts_q,
                         const uint64_t glow_ts[DS_GLOW_COUNT], const float glow_strength[DS_GLOW_COUNT],
                         uint64_t now_ns) {
    ds_lightbar_compute_mode(out_rgb, lightbar_mode, play ? DS_MODE_PLAY : DS_MODE_PAUSED, ambient, in_combat,
                             blood_moon, cur_hearts_q, max_hearts_q, glow_ts, glow_strength, now_ns);
}

typedef struct {
    bool pinfo_ok;
    float stamina;
    bool exhausted;
    bool stamina_refilled;
    bool crouched;
    int unlocked;
    bool r_wind, r_fire, r_elec, r_water;
} PlayerLedState;

static float g_max_stamina_seen = 1000.0f;
static DsStaminaTracker g_stam_tracker = {.max_stamina_seen = 1000.0f, .prev_stamina = -1.0f};
static DsLowHpVcmState g_low_hp_vcm;
static DsExhaustedVcmState g_exh_vcm;
static _Atomic bool g_low_hp_active;
static uint64_t g_champ_prev_player;
static bool g_champ_prev_valid;
static int32_t g_prev_c_wind, g_prev_c_fire, g_prev_c_elec;
static float g_prev_t_wind, g_prev_t_fire, g_prev_t_elec, g_prev_t_water;
static int g_prev_cur_q = -1;
static uint64_t g_prev_dmg_ns;

bool dualsense_low_hp_active(void) { return atomic_load_explicit(&g_low_hp_active, memory_order_relaxed); }

int ds_low_hp_vcm_step(DsLowHpVcmState *st, uint64_t now_ns, bool active) {
    if (!st || !active) {
        if (st) {
            st->active = false;
            st->beat1_fired = false;
            st->beat2_fired = false;
        }
        return 0;
    }
    uint64_t cycle = now_ns / MS(900);
    uint64_t phase_ms = (now_ns % MS(900)) / 1000000ull;
    if (!st->active || cycle != st->cycle) {
        st->cycle = cycle;
        st->beat1_fired = false;
        st->beat2_fired = false;
        st->active = true;
    }
    if (!st->beat1_fired && phase_ms < 130ull) {
        st->beat1_fired = true;
        return 1;
    }
    if (!st->beat2_fired && phase_ms >= 185ull && phase_ms < 320ull) {
        st->beat2_fired = true;
        return 2;
    }
    return 0;
}

bool ds_exhausted_vcm_step(DsExhaustedVcmState *st, uint64_t now_ns, bool active) {
    if (!st || !active) {
        if (st) st->active = false;
        return false;
    }
    // 3 Hz panting / fatigue micro-tap cadence (every ~333 ms, edge-triggered once per cycle)
    uint64_t cycle = now_ns / 333333333ull;
    if (!st->active || cycle != st->cycle) {
        st->cycle = cycle;
        st->active = true;
        return true;
    }
    return false;
}

void ds_stamina_update(DsStaminaTracker *st, bool play, float stamina, uint64_t now_ns,
                       bool *out_exhausted, bool *out_refilled) {
    bool refilled = false;
    if (!st) {
        if (out_exhausted) *out_exhausted = false;
        if (out_refilled) *out_refilled = false;
        return;
    }
    if (!(st->max_stamina_seen >= 1000.0f) || !isfinite(st->max_stamina_seen)) st->max_stamina_seen = 1000.0f;
    if (isfinite(stamina) && stamina > st->max_stamina_seen && stamina <= 3500.0f) st->max_stamina_seen = stamina;
    if (play && isfinite(stamina)) {
        if (st->prev_stamina > 20.0f && stamina <= 5.0f) {
            if (!st->latched) st->exhausted_ns = now_ns;
            st->latched = true;
        }
        if (st->latched) {
            bool recovered = !within_ns(now_ns, st->exhausted_ns, MS(500)) &&
                             stamina >= st->max_stamina_seen * 0.95f;
            if (recovered || !within_ns(now_ns, st->exhausted_ns, MS(15000))) {
                st->latched = false;
                st->exhausted_ns = 0;
                refilled = recovered;
            }
        }
        st->prev_stamina = stamina;
    } else {
        st->prev_stamina = isfinite(stamina) ? stamina : -1.0f;
    }
    if (out_exhausted) *out_exhausted = st->latched;
    if (out_refilled) *out_refilled = refilled;
}

static void update_vital_vcm(uint64_t now, bool vcm_ok, bool low_hp, bool exhausted, bool stamina_refilled) {
    atomic_store_explicit(&g_low_hp_active, vcm_ok && low_hp, memory_order_relaxed);
    float step_scale = within_ns(now, dualsense_fx_last_step_ns(), MS(220)) ? 0.45f : 1.0f;
    int beat = ds_low_hp_vcm_step(&g_low_hp_vcm, now, vcm_ok && low_hp);
    if (beat) {
        if (beat == 1)      dualsense_fx_vcm_pulse(0.12f * step_scale, 52.0f, 34.0f);
        else if (beat == 2) dualsense_fx_vcm_pulse(0.09f * step_scale, 68.0f, 28.0f);
    }

    // Exhausted Stamina: unmistakable 3 Hz panting pulse synced to the 3 Hz Amber-Gold #FFB800 lightbar blink
    if (ds_exhausted_vcm_step(&g_exh_vcm, now, vcm_ok && exhausted))
        dualsense_fx_vcm_pulse((low_hp ? .12f : .25f) * step_scale, 85.0f, 44.0f);

    // Stamina recovery complete (exhausted: true -> false, >= 95%): ONE crisp VCM-only refill snap (ZERO speaker!)
    if (vcm_ok && stamina_refilled)
        dualsense_fx_stamina_refill();
}

#ifdef SW_RUNTIME
static bool live_bool_flag(uint32_t *hash_cache, const char *name) {
    uint32_t h = *hash_cache;
    if (!h) h = *hash_cache = ach_crc32(name);
    uint64_t obj = 0;
    bool s32 = false;
    if (!ach_live_flag(h, &obj, &s32) || s32) return false;
    return (*(const volatile uint8_t *)(uintptr_t)(obj + 0xb) & 1u) != 0;
}
#endif

static void poll_player_state(uint64_t now, DsSessionMode mode, PlayerLedState *out) {
    memset(out, 0, sizeof *out);
    bool play = (mode == DS_MODE_PLAY);
    bool read_state = (mode != DS_MODE_PAUSED);
    uint64_t exh = atomic_load_explicit(&g_exhausted_ns, memory_order_relaxed);
    bool latched = atomic_load_explicit(&g_stam_exhausted_latch, memory_order_relaxed);
#ifdef SW_RUNTIME
    uint64_t pinfo = g_site.player_info ? *(const volatile uint64_t *)(uintptr_t)g_site.player_info : 0;
    uint64_t heap_top = HEAP_BASE + kernel_heap_size();
    bool pinfo_ok = (pinfo >= HEAP_BASE && pinfo <= heap_top - 0xB0) ||
                    (pinfo >= MAIN_BASE && pinfo <= MODULES_END - 0xB0);
    bool crouched = false;
    guard_raised = false;
    out->pinfo_ok = pinfo_ok;
    if (pinfo_ok) {
        float stam = *(const volatile float *)(uintptr_t)(pinfo + 0xa4);
        out->stamina = stam;

        // Read BotW 1.9.0 Player object via shared ds_eval_player_memory() helper (covered by unit tests!).
        bool game_tired = false;
        uint64_t player = 0;
        DsPlayerMemSnapshot snap = {0};
        if (read_state && g_game_version && strcmp(g_game_version, "1.9.0") == 0) {
            player = *(const volatile uint64_t *)(uintptr_t)(pinfo + 0x60);
            if (player >= HEAP_BASE && player <= heap_top - 0x2004) {
                static uint32_t h_wind, h_fire, h_elec, h_water;
                snap.hero_wind   = g_settings.hero_soul_wind;
                snap.hero_fire   = g_settings.hero_soul_fire;
                snap.hero_elec   = g_settings.hero_soul_electric;
                snap.hero_water  = g_settings.hero_soul_water;
                snap.clear_wind  = live_bool_flag(&h_wind,  "Clear_RemainsWind");
                snap.clear_fire  = live_bool_flag(&h_fire,  "Clear_RemainsFire");
                snap.clear_elec  = live_bool_flag(&h_elec,  "Clear_RemainsElectric");
                snap.clear_water = live_bool_flag(&h_water, "Clear_RemainsWater");
                ds_eval_player_memory((const uint8_t *)(uintptr_t)player, 0x2004, play, &snap);
                guard_raised = snap.guard_raised;
                crouched = snap.crouched;
                game_tired = snap.game_tired;
                if (snap.max_stamina >= 1000.0f) g_stam_tracker.max_stamina_seen = snap.max_stamina;
            }
        }

        bool was_latched = g_stam_tracker.latched;
        if (latched && !g_stam_tracker.latched) {
            g_stam_tracker.latched = true;
            g_stam_tracker.exhausted_ns = exh ? exh : now;
        }
        uint64_t prev_exh_ns = g_stam_tracker.exhausted_ns;
        bool tracker_exh = false, refilled = false;
        ds_stamina_update(&g_stam_tracker, play, stam, now, &tracker_exh, &refilled);
        if (play && game_tired) {
            if (!g_stam_tracker.latched)
                g_stam_tracker.exhausted_ns = prev_exh_ns ? prev_exh_ns : now;
            g_stam_tracker.latched = true;
            tracker_exh = true;
            refilled = false;
        }
        g_max_stamina_seen = g_stam_tracker.max_stamina_seen;
        if (tracker_exh) {
            if (!was_latched && play) dualsense_fx_exhausted();
            atomic_store_explicit(&g_stam_exhausted_latch, true, memory_order_relaxed);
            atomic_store_explicit(&g_exhausted_ns, g_stam_tracker.exhausted_ns, memory_order_relaxed);
            exh = g_stam_tracker.exhausted_ns;
            latched = true;
        } else if (latched) {
            atomic_store_explicit(&g_stam_exhausted_latch, false, memory_order_relaxed);
            atomic_store_explicit(&g_exhausted_ns, 0, memory_order_relaxed);
            atomic_store_explicit(&glow_ns[DS_GLOW_EXHAUSTED], 0, memory_order_release);
            exh = 0;
            latched = false;
        }
        out->stamina_refilled = refilled;
        if (snap.valid) {
            out->unlocked = snap.unlocked;
            out->r_wind   = snap.r_wind;
            out->r_fire   = snap.r_fire;
            out->r_elec   = snap.r_elec;
            out->r_water  = snap.r_water;
            if (play && g_champ_prev_valid && player == g_champ_prev_player) {
                if ((snap.unlocked & 1) && (snap.c_wind < g_prev_c_wind || (g_prev_t_wind <= 0.01f && isfinite(snap.t_wind) && snap.t_wind > 0.01f)))
                    dualsense_glow(DS_GLOW_REVALI, 1.0f);
                if ((snap.unlocked & 2) && (snap.c_fire < g_prev_c_fire || (g_prev_t_fire <= 0.01f && isfinite(snap.t_fire) && snap.t_fire > 0.01f)))
                    dualsense_glow(DS_GLOW_DARUK, 1.0f);
                if ((snap.unlocked & 4) && (snap.c_elec < g_prev_c_elec || (g_prev_t_elec <= 0.01f && isfinite(snap.t_elec) && snap.t_elec > 0.01f)))
                    dualsense_glow(DS_GLOW_URBOSA, 1.0f);
                if ((snap.unlocked & 8) && g_prev_t_water <= 0.01f && isfinite(snap.t_water) && snap.t_water > 0.01f)
                    dualsense_glow(DS_GLOW_MIPHA, 1.0f);
            }
            g_champ_prev_player = player;
            g_champ_prev_valid = true;
            g_prev_c_wind = snap.c_wind; g_prev_c_fire = snap.c_fire; g_prev_c_elec = snap.c_elec;
            g_prev_t_wind  = isfinite(snap.t_wind)  ? snap.t_wind  : 0.0f;
            g_prev_t_fire  = isfinite(snap.t_fire)  ? snap.t_fire  : 0.0f;
            g_prev_t_elec  = isfinite(snap.t_elec)  ? snap.t_elec  : 0.0f;
            g_prev_t_water = isfinite(snap.t_water) ? snap.t_water : 0.0f;
        } else {
            g_champ_prev_valid = false;
        }
    }
    out->crouched = play && crouched;
    dualsense_set_crouch(crouched);
#else
    (void)read_state;
#endif
    if (!out->pinfo_ok && latched && !within_ns(now, exh, MS(3000))) {
        atomic_store_explicit(&g_stam_exhausted_latch, false, memory_order_relaxed);
        latched = false;
    }
    out->exhausted = out->pinfo_ok ? latched : (latched || within_ns(now, exh, MS(3000)));
    if (play && out->exhausted) dualsense_glow(DS_GLOW_EXHAUSTED, 1.0f);
}

static void compute_player_leds(uint64_t now, uint64_t slowmo_elapsed, DsSessionMode mode, bool slowmo_active, const PlayerLedState *ps,
                                uint8_t *out_pled, bool *out_fade, uint8_t *out_mute, bool *out_set_pled, bool *out_set_mute) {
    *out_pled = 0;
    *out_fade = false;
    *out_mute = 0;
    *out_set_pled = false;
    *out_set_mute = false;  // Keep mic-mute orange LED strictly untouched / OFF!
    int mode_led = g_settings.dualsense_player_leds;
    if (mode_led == DS_PLED_DEFAULT) return;

    *out_set_pled = true;
    if (mode == DS_MODE_PAUSED) {
        *out_pled = 0x04u;
        return;
    }
    bool play = (mode == DS_MODE_PLAY);
    if (play && slowmo_active) {
        *out_pled = ds_slowmo_player_leds(slowmo_elapsed);
        return;
    }
    if (!ps || !ps->pinfo_ok) {
        *out_pled = 0x04u;
        return;
    }
    if (mode_led == DS_PLED_STAMINA) {
        *out_pled = ds_champions_or_stamina_leds(false, false, false, false, 0, false, false,
                                                 ps->stamina, g_max_stamina_seen, play && ps->exhausted, now);
        return;
    }
    if (mode_led == DS_PLED_CHAMPIONS) {
        if (!play) {
            // Cutscenes & NPC dialogue: hold steady unlocked-ready Champion LEDs with zero blinking/breathing.
            uint8_t leds = 0x04u;
            if ((ps->unlocked & 1) && ps->r_wind)  leds |= 0x01u;
            if ((ps->unlocked & 2) && ps->r_fire)  leds |= 0x02u;
            if ((ps->unlocked & 4) && ps->r_elec)  leds |= 0x08u;
            if ((ps->unlocked & 8) && ps->r_water) leds |= 0x10u;
            *out_pled = leds;
            *out_fade = false;
            return;
        }
        *out_pled = ds_champions_leds_live(ps->r_wind, ps->r_fire, ps->r_elec, ps->r_water,
                                           ps->unlocked, ps->crouched, now, out_fade);
    }
}

// ------------------------------------------------------------------ Single Coalesced Off-Thread HID Worker
static pthread_mutex_t hlock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t hcond = PTHREAD_COND_INITIALIZER, hdone = PTHREAD_COND_INITIALIZER;
static SDL_Gamepad *hreq_pad, *hbusy_pad;
static DsHidPacketSpec hreq_spec;
static bool hreq_pending;
static uint64_t hreq_seq, hdone_seq;
static bool hworker, hexiting;

static _Atomic unsigned lb_log_cnt;
static _Atomic unsigned pled_log_cnt;

static void *hid_worker(void *arg) {
    (void)arg;
    pthread_mutex_lock(&hlock);
    for (;;) {
        while (!hreq_pending) {
            if (hdone_seq != hreq_seq) {
                hdone_seq = hreq_seq;
                pthread_cond_broadcast(&hdone);
            }
            pthread_cond_wait(&hcond, &hlock);
        }
        SDL_Gamepad *p = hreq_pad;
        DsHidPacketSpec local_spec = hreq_spec;
        memset(&hreq_spec, 0, sizeof hreq_spec);
        hreq_pending = false;
        uint64_t seq = hreq_seq;
        hbusy_pad = p;
        pthread_mutex_unlock(&hlock);
        if (p) {
            // On first USB pad open, send Sony's official USB LED-setup reset packet (LIGHT_OUT + RELEASE_LEDS)
            // before custom RGB writes so DualSense fw 0x630 USB exits boot-blue mode cleanly.
            if (local_spec.set_led_setup) {
                uint8_t setup_pkt[47];
                ds_build_led_setup_packet(setup_pkt);
                bool ok = SDL_SendGamepadEffect(p, setup_pkt, (int)sizeof setup_pkt);
                if (ds_log())
                    LOG("[dualsense] USB LED setup reset: ok=%d (p[1]=0x%02x, p[38]=0x%02x, p[41]=0x%02x)\n",
                        ok, setup_pkt[1], setup_pkt[38], setup_pkt[41]);
#ifdef SW_RUNTIME
                SDL_Delay(4);
#endif
            }
            // Send RGB via SDL_SetGamepadLED (keeping SDL ctx->color_set = true) AND ALSO include
            // out[1] |= 0x04; out[44..46] = RGB in the combined 47-byte HID effect packet below
            // while preserving (out[0] & 0x02) == 0 so Ch 3-4 USB VCM audio is NEVER muted!
            if (local_spec.set_lightbar) {
                bool ok = SDL_SetGamepadLED(p, local_spec.rgb[0], local_spec.rgb[1], local_spec.rgb[2]);
                if (ds_log()) {
                    if (!ok) {
                        LOG("[dualsense] SDL_SetGamepadLED(%u,%u,%u) failed: %s\n",
                            local_spec.rgb[0], local_spec.rgb[1], local_spec.rgb[2], SDL_GetError());
                    } else {
                        unsigned n = atomic_fetch_add_explicit(&lb_log_cnt, 1, memory_order_relaxed);
                        if (n < 8)
                            LOG("[dualsense] RGB lightbar #%u -> (%u,%u,%u)\n",
                                n + 1, local_spec.rgb[0], local_spec.rgb[1], local_spec.rgb[2]);
                    }
                }
            }
            if (local_spec.set_triggers || local_spec.set_audio || local_spec.set_lightbar ||
                local_spec.set_player_leds || local_spec.set_mute_led) {
                uint8_t pkt[47];
                ds_build_hid_packet(pkt, &local_spec);
                if (pkt[0] & 0x02u) pkt[0] &= (uint8_t)~0x02u;
                if (!SDL_SendGamepadEffect(p, pkt, (int)sizeof pkt) && ds_log())
                    LOG("[dualsense] HID effect report not sent: %s\n", SDL_GetError());
            }
        }
        pthread_mutex_lock(&hlock);
        hbusy_pad = NULL;
        if (seq > hdone_seq) hdone_seq = seq;
        pthread_cond_broadcast(&hdone);
    }
    return NULL;
}

static void hid_submit(SDL_Gamepad *pad, const DsHidPacketSpec *spec) {
    if (!pad || !spec) return;
    pthread_mutex_lock(&hlock);
    if (!hworker) {
        pthread_t th;
        if (pthread_create(&th, NULL, hid_worker, NULL) == 0) {
            pthread_detach(th);
            hworker = true;
        }
    }
    if (hworker && !hexiting) {
        if (hreq_pending && hreq_pad == pad) {
            ds_hid_spec_merge(&hreq_spec, spec);
        } else {
            hreq_pad = pad;
            hreq_spec = *spec;
            hreq_pending = true;
        }
        hreq_seq++;
        pthread_cond_signal(&hcond);
    }
    pthread_mutex_unlock(&hlock);
}

static void hid_flush(void) {
    pthread_mutex_lock(&hlock);
    while (hdone_seq != hreq_seq) pthread_cond_wait(&hdone, &hlock);
    pthread_mutex_unlock(&hlock);
}

// Main-thread state tracking for coalesced HID reports
static SDL_Gamepad *tpad;
static Triggers tsent;
static bool tsent_valid, tslack;
static bool spk_sent_valid, spk_sent_on;
static int spk_sent_vol;
static bool led_sent_valid, lb_sent_valid, lb_init_done, pled_sent_valid;
static uint8_t led_sent_rgb[3], led_sent_pled, led_sent_mute;
static uint64_t led_sent_ns, lb_sent_ns;
static DsPlayerLedFilter g_pled_filter;
static uint64_t slowmo_start_ns;

static _Atomic uint64_t play_ns;
static _Atomic int g_frame_mode = DS_MODE_PAUSED;
static _Atomic int g_frame_weather = DS_PAUSED;
static _Atomic bool g_blood_moon_cutscene;

static DsHidPacketSpec release_outputs(void) {
    DsHidPacketSpec off = {.set_triggers = true, .set_audio = spk_sent_on,
                           .set_lightbar = lb_sent_valid, .set_led_setup = pled_sent_valid};
    trig_off(off.right_trig);
    trig_off(off.left_trig);
    return off;
}

static void ds_atexit(void) {
    dualsense_fx_enable(false, false);
    dualsense_fx_set_scene(DS_PAUSED);
    hd_live = false;
    usb_close();
    bt_close();
    pthread_mutex_lock(&hlock);
    hexiting = true;
    while (hdone_seq != hreq_seq) pthread_cond_wait(&hdone, &hlock);
    pthread_mutex_unlock(&hlock);
    if (tpad && (!tslack || spk_sent_on || lb_sent_valid || pled_sent_valid)) {
        DsHidPacketSpec off = release_outputs();
        uint8_t pkt[47];
        if (off.set_led_setup) {
            ds_build_led_setup_packet(pkt);
            SDL_SendGamepadEffect(tpad, pkt, (int)sizeof pkt);
        }
        ds_build_hid_packet(pkt, &off);
        SDL_SendGamepadEffect(tpad, pkt, (int)sizeof pkt);
    }
}

static void hid_state_update(SDL_Gamepad *pad, bool focused, int bow_tension_hint, bool usb_on, uint64_t now) {
    if (pad != tpad) {
        if (tpad && (tsent_valid || spk_sent_on)) {
            DsHidPacketSpec off = release_outputs();
            hid_submit(tpad, &off);
            hid_flush();
        }
        tpad = is_dualsense(pad) ? pad : NULL;
        sky_ns = 0;
        tsent_valid = false;
        spk_sent_valid = false;
        spk_sent_on = false;
        led_sent_valid = false;
        lb_sent_valid = false;
        lb_init_done = false;
        lb_sent_ns = 0;
        pled_sent_valid = false;
        memset(&g_pled_filter, 0, sizeof g_pled_filter);
        atomic_store_explicit(&lb_log_cnt, 0, memory_order_relaxed);
        atomic_store_explicit(&pled_log_cnt, 0, memory_order_relaxed);
    }
    if (!tpad) {
        bump_duck_state(false, false, g_settings.dualsense_speaker_mode);
        return;
    }
    uint64_t frame = atomic_load_explicit(&play_ns, memory_order_relaxed);
    bool movie_now = framepace_movie_playing();
    bool live_frame = movie_now || within_ns(now, frame, MS(500));
#ifdef SW_RUNTIME
    bool ui_cap = menu_input_captured();
#else
    bool ui_cap = false;
#endif
    bool loading = framepace_loading_ui();
    DsSessionMode mode = DS_MODE_PAUSED;
    if (focused && live_frame && !ui_cap && !loading) {
        if (movie_now && !within_ns(now, frame, MS(500)))
            mode = DS_MODE_CUTSCENE;  // WebM movie pauses 3D VFR (>500 ms); stay in cinema mode, never snap to PAUSED!
        else
            mode = (DsSessionMode)atomic_load_explicit(&g_frame_mode, memory_order_relaxed);
    }
    bool play = g_settings.adaptive_triggers && mode == DS_MODE_PLAY;
    bool led_play = (mode == DS_MODE_PLAY);

    // Poll live health, Bullet Time, stamina exhaustion & Champion abilities BEFORE computing triggers/lightbar/LEDs
    int cur_q = -1, max_q = 0;
    bool have_hp = link_health_read(&cur_q, &max_q);
    bool bm = atomic_load_explicit(&g_blood_moon_music, memory_order_relaxed) ||
              atomic_load_explicit(&g_blood_moon_cutscene, memory_order_relaxed);
    bool vfr_slowmo = false;
    {
        bool hurt_now = false;
#ifdef SW_RUNTIME
        extern uint64_t rt_link_damage_ns(void);
        uint64_t dmg_ns = rt_link_damage_ns();
        hurt_now = dmg_ns && dmg_ns != g_prev_dmg_ns;
        g_prev_dmg_ns = dmg_ns;
        if (blood_moon_pending()) bm = true;
        // Gate VFR slow-mo on genuine Bullet Time / Flurry Rush context (bow aim, recent dodge, or ongoing slow-mo)
        // so melee hitstop / enemy kill freezes can never false-trigger Bullet Time cues.
        uint32_t bow_now = atomic_load_explicit(&g_bow_cur_state, memory_order_relaxed);
        bool dodge_recent = within_ns(now, atomic_load_explicit(&g_dodge_ns, memory_order_relaxed), MS(900));
        bool slowmo_ctx = ds_slowmo_context_ok(bow_now, input_aiming(), dodge_recent, slowmo_start_ns != 0);
        vfr_slowmo = led_play && framepace_slowmo() && slowmo_ctx;
        if (vfr_slowmo) dualsense_trigger_event(DS_TE_SLOWMO, 0);
#endif
        if (have_hp) {
            if (g_prev_cur_q > 0 && cur_q >= 0 && cur_q < g_prev_cur_q)
                hurt_now = true;
            g_prev_cur_q = led_play ? cur_q : -1;
        } else {
            g_prev_cur_q = -1;
        }
        if (hurt_now && led_play) {
            atomic_store_explicit(&g_combat_ns, now, memory_order_relaxed);
            dualsense_glow(DS_GLOW_HURT, 1.0f);
        }
    }
    bool fx_slowmo = led_play && dualsense_fx_slowmo_active();
    if (fx_slowmo) dualsense_glow(DS_GLOW_SLOWMO, 1.0f);
    bool slowmo_active = led_play && (vfr_slowmo || fx_slowmo || since(DS_TE_SLOWMO, now) < MS(350));
    if (slowmo_active && !slowmo_start_ns) {
        slowmo_start_ns = now;
        dualsense_slowmo_enter();
    }
    if (!slowmo_active) slowmo_start_ns = 0;

    PlayerLedState pstate;
    poll_player_state(now, mode, &pstate);

    // Synced Low HP lub-dub VCM, Exhausted 3 Hz panting VCM, and VCM-only Stamina refill snap
    bool vcm_ok = led_play && g_settings.dualsense_ambient_haptics && g_settings.dualsense_haptics && g_settings.rumble;
    bool low_hp = ds_is_low_hp(led_play, cur_q, max_q);
    update_vital_vcm(now, vcm_ok, low_hp, pstate.exhausted, pstate.stamina_refilled);

    // 1. Adaptive Triggers
    Triggers trig;
    trig_choose(&trig, play, bow_tension_hint, slowmo_active, now);
    bool trig_changed = !tsent_valid || memcmp(&trig, &tsent, sizeof trig) != 0;

    // 2. Built-in Speaker Hardware Routing + Headphone Safety Guard
    bool headset = usb_on ? check_headset_fallback(now) : false;
    bool want_spk = usb_on && focused && !headset && g_settings.dualsense_speaker_mode != DS_SPEAKER_OFF;
    int spk_vol = g_settings.dualsense_speaker_volume;
    bump_duck_state(want_spk && led_play, headset, g_settings.dualsense_speaker_mode);
    bool spk_changed = !spk_sent_valid || (want_spk != spk_sent_on) || (want_spk && spk_vol != spk_sent_vol);

    // 3. RGB Lightbar + 5 White Player LEDs (Mic Mute LED untouched)
    bool want_lb = g_settings.dualsense_lightbar != DS_LIGHTBAR_OFF && focused && live_frame;
    bool release_lb = lb_sent_valid && !want_lb;
    uint8_t cur_rgb[3] = {0, 0, 0};
    if (want_lb) {
        uint64_t gts[DS_GLOW_COUNT];
        float gstr[DS_GLOW_COUNT];
        for (int i = 0; i < DS_GLOW_COUNT; i++) {
            gts[i] = atomic_load_explicit(&glow_ns[i], memory_order_acquire);
            gstr[i] = atomic_load_explicit(&glow_amp[i], memory_order_relaxed);
        }
        uint8_t ambient[3];
        DsWeather rgb_weather = led_play ? dualsense_fx_weather(now)
                                         : (DsWeather)atomic_load_explicit(&g_frame_weather, memory_order_relaxed);
        weather_color(ambient, rgb_weather, now);
        uint64_t cbt = atomic_load_explicit(&g_combat_ns, memory_order_relaxed);
        bool in_combat = rt_in_combat() || within_ns(now, cbt, MS(4000));
        ds_lightbar_compute_mode(cur_rgb, g_settings.dualsense_lightbar, mode, ambient, in_combat, bm,
                                 cur_q, max_q, gts, gstr, now);
        if (g_settings.dualsense_lightbar == DS_LIGHTBAR_DYNAMIC && mode != DS_MODE_PAUSED && !bm) {
            uint8_t crgb[3];
            float calpha = 0.0f;
            if (cere_lightbar_sample(now, crgb, &calpha)) {
                if (mode == DS_MODE_CUTSCENE) {
                    memcpy(cur_rgb, crgb, 3);
                } else {
                    for (int i = 0; i < 3; i++) {
                        int v = (int)lroundf((float)cur_rgb[i] * (1.0f - calpha) + (float)crgb[i]);
                        cur_rgb[i] = (uint8_t)(v > 255 ? 255 : v);
                    }
                }
            }
        }
    }
    bool in_menu = (mode == DS_MODE_PAUSED);
    uint8_t raw_pled = 0, cur_pled = 0, cur_mute = 0;
    bool set_pled = false, set_mute = false, pled_fade = false;
    if (focused && live_frame) {
        compute_player_leds(now, now - slowmo_start_ns, mode, slowmo_active, &pstate,
                            &raw_pled, &pled_fade, &cur_mute, &set_pled, &set_mute);
        if (set_pled)
            cur_pled = ds_player_led_filter(&g_pled_filter, raw_pled, loading, in_menu, slowmo_active || pled_fade, now);
    }
    bool release_pled = pled_sent_valid && !set_pled;

    bool wireless = SDL_GetGamepadConnectionState(tpad) == SDL_JOYSTICK_CONNECTION_WIRELESS;
    bool need_lb_setup = want_lb && !wireless && !lb_init_done;
    // USB-only 500 ms gentle periodic RGB + 5 white player LEDs keepalive so external apps (e.g. Steam Player 4 = 0x1B)
    // cannot hijack either group while idle. Bluetooth stays strictly dirty-checked at <=20 Hz.
    bool usb_led_keepalive = (want_lb || set_pled) && !wireless &&
                             ((want_lb && lb_sent_valid) || (set_pled && pled_sent_valid)) &&
                             !within_ns(now, lb_sent_ns, MS(500));

    bool any_led = want_lb || set_pled || set_mute;
    bool force_led_init = need_lb_setup || (want_lb && !lb_sent_valid) || (set_pled && !pled_sent_valid) || usb_led_keepalive;
    bool led_changed = release_lb || release_pled || (any_led && (force_led_init || ds_should_send_led(cur_rgb, cur_pled, cur_mute,
                                                                        led_sent_rgb, led_sent_pled, led_sent_mute,
                                                                        now, led_sent_ns, led_sent_valid)));

    // Trigger or speaker audio-routing changes send IMMEDIATELY (bypassing 50 ms LED throttle)
    if (!trig_changed && !spk_changed && !led_changed) return;

    static bool registered;
    if (!registered) {
        registered = true;
        atexit(ds_atexit);
    }

    DsHidPacketSpec spec;
    memset(&spec, 0, sizeof spec);
    if (trig_changed) {
        spec.set_triggers = true;
        memcpy(spec.right_trig, trig.r, 11);
        memcpy(spec.left_trig, trig.l, 11);
        if (ds_log() && (!tsent_valid || tslack == play))
            LOG("[dualsense] adaptive triggers: %s\n", play ? "active" : "slack");
        tsent = trig;
        tsent_valid = true;
        tslack = !play;
    }
    if (spk_changed) {
        spec.set_audio = true;
        spec.speaker_enable = want_spk;
        spec.speaker_volume = spk_vol;
        if (ds_log())
            LOG("[dualsense] speaker HID 0x02: %s (vol=%d, headset=%d)\n", want_spk ? "on" : "off", spk_vol, headset);
        spk_sent_valid = true;
        spk_sent_on = want_spk;
        spk_sent_vol = spk_vol;
    }
    if (led_changed) {
        // RELEASE_LEDS affects both groups. Reassert the still-owned group in the next report.
        if (need_lb_setup || release_pled) {
            spec.set_led_setup = true;
            lb_init_done = want_lb;
            pled_sent_valid = false;
            if (release_pled) memset(&g_pled_filter, 0, sizeof g_pled_filter);
        }
        int rgb_delta = abs((int)cur_rgb[0] - (int)led_sent_rgb[0]) +
                        abs((int)cur_rgb[1] - (int)led_sent_rgb[1]) +
                        abs((int)cur_rgb[2] - (int)led_sent_rgb[2]);
        bool exact_black = (cur_rgb[0] == 0 && cur_rgb[1] == 0 && cur_rgb[2] == 0) &&
                           (led_sent_rgb[0] != 0 || led_sent_rgb[1] != 0 || led_sent_rgb[2] != 0);
        if (release_lb || (want_lb && (!lb_sent_valid || spec.set_led_setup || usb_led_keepalive || exact_black || rgb_delta >= 6))) {
            spec.set_lightbar = true;
            memcpy(spec.rgb, cur_rgb, 3);
            memcpy(led_sent_rgb, cur_rgb, 3);
            lb_sent_valid = want_lb;
            lb_sent_ns = now;
        }
        if (set_pled && (!pled_sent_valid || spec.set_led_setup || usb_led_keepalive || cur_pled != led_sent_pled)) {
            spec.set_player_leds = true;
            spec.player_leds = cur_pled;
            spec.player_leds_fade = pled_fade;
            if (ds_log() && (!pled_sent_valid || cur_pled != led_sent_pled)) {
                unsigned n = atomic_fetch_add_explicit(&pled_log_cnt, 1, memory_order_relaxed);
                if (n < 16)
                    LOG("[dualsense] player LEDs #%u -> 0x%02x (unlocked=0x%x, stam=%.0f/%.0f)\n",
                        n + 1, cur_pled, pstate.unlocked, pstate.stamina, g_max_stamina_seen);
            }
            led_sent_pled = cur_pled;
            pled_sent_valid = true;
            if (!want_lb) lb_sent_ns = now;
        }
        if (set_mute && (!led_sent_valid || cur_mute != led_sent_mute)) {
            spec.set_mute_led = true;
            spec.mute_led = cur_mute;
            led_sent_mute = cur_mute;
        }
        led_sent_ns = now;
        led_sent_valid = true;
    }
    if (spec.set_led_setup || spec.set_triggers || spec.set_audio || spec.set_lightbar || spec.set_player_leds || spec.set_mute_led)
        hid_submit(tpad, &spec);
}

bool dualsense_trigger_pulled(SDL_Gamepad *pad, int side, int axis, bool *pulled) {
    side = side ? 1 : 0;
    bool old = tpulled[side];
    if (!pad || pad != tpad || !tsent_valid || tslack || !tsent.press[side]) {
        tpulled[side] = axis > 16000;
        trigger_dirty |= old != tpulled[side];
        return false;
    }
    *pulled = tpulled[side] = tpulled[side] ? axis > tsent.hold[side] : axis >= tsent.press[side];
    trigger_dirty |= old != tpulled[side];
    return true;
}

// ------------------------------------------------------------------ Gameplay Events & Lifecycle
void dualsense_hurt(int quarters) {
    atomic_store_explicit(&g_combat_ns, plat_now_ns(), memory_order_relaxed);
    dualsense_trigger_event(DS_TE_HURT, quarters);
    dualsense_glow(DS_GLOW_HURT, 1.0f);
    int q = quarters > 12 ? 12 : quarters;
    dualsense_fx_impact(q >= 8 ? 1.0f : .5f + .06f * q, 0, 45, 60 + 6 * q);
}

void dualsense_hit(uint32_t cost) {
    static _Atomic uint64_t last;
    uint64_t now = plat_now_ns();
    atomic_store_explicit(&g_combat_ns, now, memory_order_relaxed);
    uint64_t prev = atomic_load_explicit(&last, memory_order_relaxed);
    if (within_ns(now, prev, MS(45))) return;
    atomic_store_explicit(&last, now, memory_order_relaxed);
    float a = cost >= 40 ? .85f : .35f + .0125f * (float)cost;
    dualsense_fx_impact(a, 2, 95, 28);
}

void dualsense_exhausted(void) {
    uint64_t now = plat_now_ns();
    atomic_store_explicit(&g_exhausted_ns, now, memory_order_relaxed);
    atomic_store_explicit(&g_stam_exhausted_latch, true, memory_order_relaxed);
    dualsense_glow(DS_GLOW_EXHAUSTED, 1.0f);
    dualsense_fx_exhausted();
}

void dualsense_frame(bool menu) {
    bool loading = framepace_loading_ui();
    bool dialogue = framepace_dialogue_ui();
    bool in_event = framepace_in_event();
    bool movie = framepace_movie_playing();
    bool bm_event = framepace_blood_moon_event();
    bool menu_ui = false, title_ui = false, paused = false;
    DsWeather w = DS_UNKNOWN_WEATHER;
#ifdef SW_RUNTIME
    menu_ui = framepace_menu_ui();
    title_ui = framepace_title_ui();
    // Do NOT use framepace_paused() (PAUSE_STATE != 0) during cutscenes: shrine/story cutscenes such as
    // Demo003_0 (AllPauseAndHide) set non-zero pause bits while playing. Outside events, quick wheel (state 4) pauses.
    paused = ds_frame_real_pause(menu_ui, title_ui, framepace_quick_ui(), in_event, movie);
#else
    paused = framepace_paused();
#endif
    DsSessionMode mode = ds_resolve_session_mode(menu || menu_ui, loading, paused, title_ui, false,
                                                 true, movie, in_event, dialogue);
#ifdef SW_RUNTIME
    if (mode != DS_MODE_PAUSED) w = game_place_interior() ? DS_INDOORS : (DsWeather)weather_current();
    if (ds_log() && mode == DS_MODE_PLAY && w != g_frame_weather)
        LOG("[dualsense] scene: %s\n", w == DS_INDOORS ? "indoors" : w < DS_CLEAR ? "unknown" : g_weather_keys[3 + w]);
#endif
    atomic_store_explicit(&g_frame_mode, (int)mode, memory_order_relaxed);
    atomic_store_explicit(&g_frame_weather, mode == DS_MODE_PAUSED ? DS_PAUSED : w, memory_order_relaxed);
    atomic_store_explicit(&g_blood_moon_cutscene, bm_event, memory_order_relaxed);
    atomic_store_explicit(&play_ns, plat_now_ns(), memory_order_release);
}

static SDL_Gamepad *last_pad;
static uint64_t last_ns, last_shot_clear_ns;
static bool last_focused, last_hd, last_suppress_rumble, last_valid;
static int last_bow_hint;

static void clear_transients(void) {
    for (int i = 0; i < DS_GLOW_COUNT; i++) glow_ns[i] = 0;
    for (int i = 0; i < DS_TE_COUNT; i++) te_ns[i] = 0;
    g_guard_just_ns = 0;
    g_parry_hit_ns = 0;
    g_dodge_ns = 0;
    slowmo_start_ns = 0;
    g_combat_ns = 0;
    sky_ns = 0;
    draw_ns = 0;
}

RT_ON_RESET(dualsense_reset) {
    // Stop FX and both audio/BT threads BEFORE guest memory can be decommitted during an in-place reboot.
    dualsense_fx_enable(false, false);
    dualsense_fx_set_scene(DS_PAUSED);
    g_frame_mode = DS_MODE_PAUSED;
    g_frame_weather = DS_PAUSED;
    g_blood_moon_cutscene = false;
    native_vcm_output = false;
    world_output = false;
    sky_ns = 0;
    hd_live = false;
    usb_close();
    bt_close();
    dualsense_fx_reset();

    bump_duck_state(false, false, g_settings.dualsense_speaker_mode);
    spk_clear_slots();
    cere_clear_slots();
    atomic_store_explicit(&g_cinema_wanted, false, memory_order_relaxed);

    if (tpad) {
        DsHidPacketSpec off = release_outputs();
        off.set_audio = true;
        hid_submit(tpad, &off);
        hid_flush();
    }
    memset(&tsent, 0, sizeof tsent);
    tsent_valid = false;
    tslack = true;
    spk_sent_valid = false;
    spk_sent_on = false;
    spk_sent_vol = 0;
    led_sent_valid = false;
    lb_sent_valid = false;
    lb_init_done = false;
    lb_sent_ns = 0;
    pled_sent_valid = false;
    memset(&g_pled_filter, 0, sizeof g_pled_filter);
    atomic_store_explicit(&lb_log_cnt, 0, memory_order_relaxed);
    atomic_store_explicit(&pled_log_cnt, 0, memory_order_relaxed);

    last_valid = false;
    last_hd = false;
    last_suppress_rumble = false;
    last_shot_clear_ns = 0;
    usb_next_scan_ns = 0;
    draw_ns = 0;
    tpulled[0] = tpulled[1] = false;

    atomic_store_explicit(&play_ns, 0, memory_order_relaxed);
    atomic_store_explicit(&g_frame_mode, DS_MODE_PAUSED, memory_order_relaxed);
    atomic_store_explicit(&g_blood_moon_cutscene, false, memory_order_relaxed);
    g_max_stamina_seen = 1000.0f;
    g_stam_tracker = (DsStaminaTracker){.max_stamina_seen = 1000.0f, .prev_stamina = -1.0f};
    memset(&g_low_hp_vcm, 0, sizeof g_low_hp_vcm);
    memset(&g_exh_vcm, 0, sizeof g_exh_vcm);
    atomic_store_explicit(&g_low_hp_active, false, memory_order_relaxed);
    g_champ_prev_player = 0;
    g_champ_prev_valid = false;
    g_prev_cur_q = -1;
    g_prev_dmg_ns = 0;
    atomic_store_explicit(&g_blood_moon_music, false, memory_order_relaxed);
    atomic_store_explicit(&g_exhausted_ns, 0, memory_order_relaxed);
    atomic_store_explicit(&g_stam_exhausted_latch, false, memory_order_relaxed);
    atomic_store_explicit(&g_guard_just_ns, 0, memory_order_relaxed);
    atomic_store_explicit(&g_dodge_ns, 0, memory_order_relaxed);
    atomic_store_explicit(&g_bow_cur_state, DS_BOW_IDLE, memory_order_relaxed);
    atomic_store_explicit(&g_bow_allow_draw, false, memory_order_relaxed);
    g_bow_axis = 1;
    g_guard_axis = 0;
    action_axes = 3;
    guard_raised = magnet_held = trigger_dirty = false;
    atomic_store_explicit(&g_bow_shot_clear_ns, 0, memory_order_relaxed);
    memset(&g_bow_tracker, 0, sizeof g_bow_tracker);
    clear_transients();
    pthread_mutex_lock(&g_spk_voice_lock);
    g_spk_nvoices = 0;
    pthread_mutex_unlock(&g_spk_voice_lock);
}

bool dualsense_is_hd_active(SDL_Gamepad *pad) {
    return pad && hd_live && ((usb_stream && usb_pad == pad) || bt_is_confirmed(pad));
}

bool dualsense_update(SDL_Gamepad *pad, bool focused, int bow_tension_hint) {
    uint64_t now = plat_now_ns();
    atomic_store_explicit(&alive_ns, now, memory_order_relaxed);
    hd_focus = focused;
    uint64_t shot_clear = atomic_load_explicit(&g_bow_shot_clear_ns, memory_order_relaxed);
    if (last_valid && pad == last_pad && focused == last_focused && bow_tension_hint == last_bow_hint &&
        !trigger_dirty && shot_clear == last_shot_clear_ns && within_ns(now, last_ns, MS(5)))
        return last_suppress_rumble;
    trigger_dirty = false;
    last_valid = true, last_pad = pad, last_focused = focused, last_bow_hint = bow_tension_hint;
    last_shot_clear_ns = shot_clear, last_ns = now;
    bool usb_on = false;
    last_hd = hd_update(pad, now, &usb_on);
    hd_live = last_hd;
    // Suppress SDL legacy rumble ONLY while VCM HD haptics are actually driving Ch 3-4 (USB) or BT 0x32,
    // never in speaker-only USB mode (dualsense_haptics == false).
    last_suppress_rumble = last_hd;
    bool active_session = is_dualsense(pad) && focused &&
                          (last_hd || usb_on || g_settings.adaptive_triggers ||
                           g_settings.dualsense_lightbar != DS_LIGHTBAR_OFF || g_settings.dualsense_player_leds != DS_PLED_DEFAULT ||
                           g_settings.dualsense_speaker_mode != DS_SPEAKER_OFF);
#ifdef SW_RUNTIME
    bool ui_cap = menu_input_captured();
#else
    bool ui_cap = false;
#endif
    bool movie_now = framepace_movie_playing();
    bool loading_now = framepace_loading_ui();
    uint64_t frame_ts = atomic_load_explicit(&play_ns, memory_order_acquire);
    bool live_frame = movie_now || within_ns(now, frame_ts, MS(500));
    DsSessionMode mode = DS_MODE_PAUSED;
    if (active_session && live_frame && !ui_cap && !loading_now) {
        if (movie_now && !within_ns(now, frame_ts, MS(500)))
            mode = DS_MODE_CUTSCENE;
        else
            mode = (DsSessionMode)atomic_load_explicit(&g_frame_mode, memory_order_relaxed);
    }
    DsWeather scene = (active_session && live_frame && !ui_cap && !loading_now)
                          ? (DsWeather)atomic_load_explicit(&g_frame_weather, memory_order_relaxed)
                          : DS_PAUSED;
    bool allow_native = active_session && mode != DS_MODE_PAUSED;
    bool playing = active_session && mode == DS_MODE_PLAY;
    if (native_vcm_output && !allow_native) {
        vibration_clear();
        cere_clear_slots();
        atomic_fetch_add_explicit(&vcm_epoch, 1, memory_order_release);
    }
    if (world_output && !playing) {
        clear_transients();
        spk_clear_slots();
    }
    native_vcm_output = allow_native;
    world_output = playing;
    bool cinema_want = allow_native && mode == DS_MODE_CUTSCENE &&
                       g_settings.dualsense_ambient_haptics &&
                       g_settings.dualsense_haptics && g_settings.rumble;
    bool prev_cinema = atomic_load_explicit(&g_cinema_wanted, memory_order_relaxed);
    if (cinema_want && !prev_cinema) atomic_fetch_add_explicit(&g_cinema_gen, 1, memory_order_release);
    atomic_store_explicit(&g_cinema_wanted, cinema_want, memory_order_relaxed);
    // During DS_MODE_CUTSCENE / DS_MODE_DIALOGUE, keep fx_scene at DS_CUTSCENE so footsteps, rain, snow,
    // thunder, and controller speaker stay 100% silent while explicit interactive mini-events (chest open/kick,
    // cooking pot, Korok, Fairy/Mipha resurrection, heart up, item get, quest clear) still render pure VCM haptics!
    DsWeather fx_sc = playing ? scene : (allow_native ? DS_CUTSCENE : DS_PAUSED);
    dualsense_fx_set_scene(fx_sc);
    dualsense_fx_enable(active_session, active_session && last_hd);
    hid_state_update(pad, focused, bow_tension_hint, usb_on, now);
    return last_suppress_rumble;
}

void dualsense_pad_closed(SDL_Gamepad *gone) {
    if (!gone) return;
    last_valid = false;
    if (tpad == gone) {
        native_vcm_output = false;
        world_output = false;
        atomic_store_explicit(&g_cinema_wanted, false, memory_order_relaxed);
        vibration_clear();
        cere_clear_slots();
        dualsense_fx_enable(false, false);
        dualsense_fx_set_scene(DS_PAUSED);
        tpulled[0] = tpulled[1] = false;
        clear_transients();
        memset(&g_bow_tracker, 0, sizeof g_bow_tracker);
    }
    if (usb_pad == gone) usb_close();
    bt_close_if_pad(gone);
    hd_live = last_hd && ((usb_stream != NULL) || atomic_load_explicit(&bt_confirmed, memory_order_acquire));
    bump_duck_state(false, false, g_settings.dualsense_speaker_mode);
    pthread_mutex_lock(&hlock);
    if (hreq_pad == gone) {
        hreq_pad = NULL;
        hreq_pending = false;
        memset(&hreq_spec, 0, sizeof hreq_spec);
        hdone_seq = hreq_seq;
        pthread_cond_broadcast(&hdone);
    }
    while (hbusy_pad == gone) pthread_cond_wait(&hdone, &hlock);
    pthread_mutex_unlock(&hlock);
    if (tpad == gone) {
        tpad = NULL;
        tsent_valid = false;
        spk_sent_valid = false;
        spk_sent_on = false;
        led_sent_valid = false;
        lb_sent_valid = false;
        lb_init_done = false;
        lb_sent_ns = 0;
        pled_sent_valid = false;
        memset(&g_pled_filter, 0, sizeof g_pled_filter);
        atomic_store_explicit(&lb_log_cnt, 0, memory_order_relaxed);
        atomic_store_explicit(&pled_log_cnt, 0, memory_order_relaxed);
    }
}

#ifdef SW_RUNTIME
__attribute__((constructor)) static void dualsense_register_with_vibration(void) {
    vibration_set_dualsense_hooks(dualsense_update, dualsense_pad_closed);
}
#endif
