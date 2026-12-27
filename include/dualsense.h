// DualSense Immersion Engine: HD haptics (USB 4-ch 48 kHz + Bluetooth 0x32 3 kHz), adaptive triggers (R2/L2),
// built-in speaker (USB Ch 1-2 with 350 Hz HPF + HID 0x02 clean 0 dB preamp + Layered/Focused main-speaker ducking),
// RGB lightbar, 5 white player LEDs (Champions / Stamina), and sound-driven tactile effects.
//
// Core DualSense HD haptics, adaptive triggers, lightbar, and sound-driven FX engine ported from
// Pedro-Cesar-Rocha/rx580-SavageWindRecomp (commit 2f7f29d6ee949e33fff2e53d6dc01cd79840a778, MIT License).
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct SDL_Gamepad SDL_Gamepad;

// Main thread, from vibration_update: the controller in use, focus state, and optional bow-tension hint.
// Returns true while this pad's HD haptics play (USB 4-ch audio or Bluetooth 0x32), keeping SDL's legacy motors at 0.
bool dualsense_update(SDL_Gamepad *pad, bool focused, int bow_tension_hint);
bool dualsense_is_hd_active(SDL_Gamepad *pad);
void dualsense_pad_closed(SDL_Gamepad *pad);

// Game thread, once a frame (runtime/hle/input.c).
void dualsense_frame(bool menu);
// Main thread: actual action bindings, including alternates, before polling the bow.
int dualsense_bind_triggers(int bow, int bow_alt, int guard, int guard_alt, bool holding_magnet);
int dualsense_action_axis(bool bow);  // left 0, right 1, not bound to a trigger -1
void dualsense_bow_state(uint32_t raw_state, uint64_t now_ns);
void dualsense_set_crouch(bool crouched);
void dualsense_set_blood_moon(bool active);

// Wraparound-safe cross-thread age check: if another thread stamped `ts` just after `now` was sampled (`now <= ts`),
// treat it as age 0 (within `max_age`) instead of underflowing `now - ts` to ~UINT64_MAX.
static inline bool within_ns(uint64_t now, uint64_t ts, uint64_t max_age) {
    return ts != 0 && (now <= ts || now - ts < max_age);
}

// Game thread (runtime/assists.c): damage, hits landed, stamina exhaustion, parry/dodge cues.
void dualsense_hurt(int quarters);
void dualsense_hit(uint32_t cost);
void dualsense_exhausted(void);
void dualsense_note_guard_just(void);
void dualsense_note_dodge(void);
void dualsense_parry(bool with_clang);
bool dualsense_recent_parry(uint64_t now);

// Main thread (runtime/hle/input.c): trigger pull threshold with hysteresis aligned to active adaptive trigger effect.
bool dualsense_trigger_pulled(SDL_Gamepad *pad, int side, int axis, bool *pulled);

// Trigger & world events (from dualsense_fx.c / assists.c / input.c, any thread)
enum {
    DS_TE_NONE, DS_TE_SHIELD_UP, DS_TE_SHIELD_DOWN, DS_TE_GUARD, DS_TE_BOW_DRAW, DS_TE_BOW_RELEASE, DS_TE_SURF,
    DS_TE_CLIMB, DS_TE_SWIM, DS_TE_GLIDE_ON, DS_TE_GLIDE_OFF, DS_TE_GROUND, DS_TE_SHOCK, DS_TE_SLOWMO, DS_TE_HURT,
    DS_TE_MAGNE, DS_TE_LOCKON, DS_TE_RECOIL, DS_TE_GALLOP, DS_TE_BLAST, DS_TE_DANGER, DS_TE_TICK,
    DS_TE_COUNT
};
void dualsense_trigger_event(int ev, int arg);

// Lightbar moods (any thread: flash or sustained glow of `kind`, `strength` 0..1)
enum {
    DS_GLOW_NONE, DS_GLOW_HURT, DS_GLOW_LOW_LIFE, DS_GLOW_SHOCK, DS_GLOW_FIRE, DS_GLOW_FROST, DS_GLOW_GUARDIAN,
    DS_GLOW_STASIS, DS_GLOW_MAGNESIS, DS_GLOW_CRYONIS, DS_GLOW_BOMB, DS_GLOW_FLASH, DS_GLOW_HEAL, DS_GLOW_SHRINE,
    DS_GLOW_PARRY, DS_GLOW_SENSOR, DS_GLOW_BLOOD_MOON, DS_GLOW_EXHAUSTED, DS_GLOW_SLOWMO,
    DS_GLOW_REVALI, DS_GLOW_DARUK, DS_GLOW_URBOSA, DS_GLOW_MIPHA,
    DS_GLOW_COUNT
};
void dualsense_glow(int kind, float strength);

// ---- Sound-driven tactile FX (runtime/hle/dualsense_fx.c)
void dualsense_fx_load(const char *romfs_dir);
void dualsense_fx_sounds(uint64_t list);
void dualsense_fx_render(float *l, float *r, int n, double rate, float gain);
void dualsense_fx_enable(bool on, bool hd);
// Non-negative values follow the game's current weather, not the forecast/settings indexes.
typedef enum {
    DS_CUTSCENE = -4, DS_PAUSED = -3, DS_INDOORS, DS_UNKNOWN_WEATHER,
    DS_CLEAR, DS_CLOUDY, DS_RAIN, DS_HEAVY_RAIN, DS_SNOW, DS_HEAVY_SNOW,
    DS_THUNDERSTORM, DS_THUNDER_RAIN, DS_SUN_SHOWER
} DsWeather;

typedef enum {
    DS_MODE_PAUSED   = 0,  // Pause menu, inventory/map, title, loading, F1 overlay, unfocused
    DS_MODE_PLAY     = 1,  // Active gameplay
    DS_MODE_CUTSCENE = 2,  // Real-time in-engine cutscene (EventMgr, !dialogue) or pre-rendered movie
    DS_MODE_DIALOGUE = 3,  // NPC / shop / sign dialogue overlay (!movie)
} DsSessionMode;

DsSessionMode ds_resolve_session_mode(bool menu, bool loading, bool paused, bool title, bool ui_cap,
                                      bool focused, bool movie, bool in_event, bool dialogue);
bool ds_frame_real_pause(bool menu_ui, bool title_ui, bool quick_ui, bool in_event, bool movie);
bool ds_slowmo_context_ok(uint32_t bow_state, bool aiming, bool dodge_recent, bool ongoing);
bool ds_vfr_slot0_is_slow(const uint8_t *vfr_mem, size_t vfr_len, const uint8_t *slots_mem, uint32_t nslots);

typedef struct {
    bool hero_wind, hero_fire, hero_elec, hero_water;
    bool clear_wind, clear_fire, clear_elec, clear_water;
    bool valid;
    bool guard_raised;
    bool crouched;
    bool game_tired;
    float max_stamina;
    int unlocked;
    bool r_wind, r_fire, r_elec, r_water;
    int32_t c_wind, c_fire, c_elec;
    float t_wind, t_fire, t_elec, t_water;
} DsPlayerMemSnapshot;

void ds_eval_player_memory(const uint8_t *player_mem, size_t player_len, bool play, DsPlayerMemSnapshot *io);
void dualsense_fx_set_scene(DsWeather scene);
DsWeather dualsense_fx_weather(uint64_t now);
float ds_snow_gust(DsWeather weather, uint64_t now);
void dualsense_fx_reset(void);
void dualsense_fx_impact(float amp, int side, float tone, float tau_ms);
void dualsense_fx_vcm_pulse(float amp, float freq_hz, float dur_ms);
void dualsense_fx_exhausted(void);
void dualsense_fx_stamina_refill(void);
void dualsense_fx_bow_release(void);
uint64_t dualsense_fx_last_step_ns(void);
void dualsense_fx_note_step(uint64_t now_ns);
bool dualsense_fx_slowmo_active(void);
bool dualsense_low_hp_active(void);
bool dualsense_heart_alert_allowed(void);
float dualsense_thunder_gain(uint64_t now);

// ---- Built-in Speaker Engine (USB Ch 1-2, 48 kHz, 350 Hz Butterworth HPF + soft limiter)
enum { DS_DUCK_NONE = 0, DS_DUCK_CATB = 1, DS_DUCK_SENSOR = 2 };

enum {
    // Category B: Diegetic handheld cues (main speaker ducked in Layered / Focused modes)
    DS_CLIP_SENSOR = 0,
    DS_CLIP_SLATE_OPEN,
    DS_CLIP_SLATE_CLOSE,
    DS_CLIP_CAM_SHUTTER,
    DS_CLIP_CAM_DETECT,
    DS_CLIP_DIVINE_READY,
    DS_CLIP_KAGO_READY,
    DS_CLIP_KOROK_SOLVE,
    DS_CLIP_KOROK_APPEAR,
    DS_CLIP_HEART_L,
    DS_CLIP_HEART_S,
    DS_CLIP_LOCKON,
    DS_CLIP_BOMB,
    DS_CLIP_CRYONIS,
    // Category A: Tactile RomFS clips (main speaker stays 0 dB, crisp HPF controller layer)
    DS_CLIP_BOW_RELEASE,
    DS_CLIP_WEAPON_BREAK,
    DS_CLIP_GLIDER_OPEN,
    DS_CLIP_PARRY,
    DS_CLIP_SOIL,
    DS_CLIP_MUD,
    DS_CLIP_CLOTH,
    DS_CLIP_THUNDER_1,
    DS_CLIP_THUNDER_2,
    DS_CLIP_THUNDER_3,
    DS_CLIP_LIGHTNING_CRACK,
    DS_CLIP_WATER_SHALLOW_1,
    DS_CLIP_WATER_SHALLOW_2,
    DS_CLIP_WATER_DEEP_1,
    DS_CLIP_WATER_DEEP_2,
    DS_CLIP_WATER_SWIM_1,
    DS_CLIP_WATER_SWIM_2,
    DS_CLIP_WATER_IN,
    DS_CLIP_WATER_OUT,
    DS_CLIP_SNOW_SHALLOW_L,
    DS_CLIP_SNOW_SHALLOW_R,
    DS_CLIP_SNOW_L,
    DS_CLIP_SNOW_R,
    DS_CLIP_SNOW_HEAVY_L,
    DS_CLIP_SNOW_HEAVY_R,
    DS_CLIP_ICE_L,
    DS_CLIP_ICE_R,
    DS_CLIP_SAND_L,
    DS_CLIP_SAND_R,
    DS_CLIP_SAND_HEAVY_L,
    DS_CLIP_SAND_HEAVY_R,
    DS_CLIP_GRASS_L,
    DS_CLIP_GRASS_R,
    DS_CLIP_STONE_L,
    DS_CLIP_STONE_R,
    DS_CLIP_WOOD_L,
    DS_CLIP_WOOD_R,
    DS_CLIP_METAL_L,
    DS_CLIP_METAL_R,
    DS_CLIP_BONE_1,
    DS_CLIP_BONE_2,
    DS_CLIP_SLOWMO_ENTER,
    DS_CLIP_COUNT
};

enum {
    DS_CERE_NONE = -1,
    // Shrine Guidance Stone Rune Download (Demo003_0) & Sheikah Towers
    DS_CERE_TERM_SLATE_SET = 0,
    DS_CERE_TERM_TOUCH,
    DS_CERE_TERM_LIGHT,
    DS_CERE_TERM_OPEN,
    DS_CERE_TERM_OPEN_FIRST,
    DS_CERE_TERM_OPEN_LONG,
    DS_CERE_TERM_ACTIVATE,
    DS_CERE_TERM_DRIP,
    DS_CERE_TERM_CLOSE,
    DS_CERE_TERM_CLOSE_FIRST,
    DS_CERE_TERM_CLOSE_END,
    DS_CERE_MAP_PREDOWNLOAD,
    // Shrine Clear Monk & Spirit Orb (Demo033_0)
    DS_CERE_PRIEST_MARK,
    DS_CERE_PRIEST_BREAK,
    DS_CERE_PRIEST_BREAK_LARGE,
    DS_CERE_PRIEST_PROOF,
    DS_CERE_PRIEST_VANISH,
    DS_CERE_PRIEST_VANISH_LARGE,
    // Fast Travel & Shrine Warp (Demo005_0 / Demo005_1 / Demo008_4)
    DS_CERE_WARP_DECIDE,
    DS_CERE_WARP_IN,
    DS_CERE_WARP_OUT,
    DS_CERE_WARP_GODDESS,
    DS_CERE_WARP_IN_TRIAL,
    DS_CERE_WARP_OUT_TRIAL,
    DS_CERE_WARP_BORDER,
    // Goddess Statue / Horned Statue Heart & Stamina Vessel
    DS_CERE_GODDESS_SHINE,
    DS_CERE_VESSEL_FALL,
    DS_CERE_DEMON_AUREOLE,
    // Sheikah Tower Rise & Shrine Emergence
    DS_CERE_TOWER_QUAKE,
    DS_CERE_TOWER_ACTIVATE,
    DS_CERE_TOWER_EMBLEM,
    DS_CERE_TOWER_WING,
    DS_CERE_SHRINE_APPEAR,
    DS_CERE_SHRINE_APPEAR_CHAMP,
    DS_CERE_SHRINE_APPEAR_WATER,
    // Shrine Elevators
    DS_CERE_ELEV_LIGHT,
    DS_CERE_ELEV_MOVE1,
    DS_CERE_ELEV_MOVE2,
    DS_CERE_START_ELEV_ARRIVE,
    DS_CERE_START_ELEV_DOWN,
    DS_CERE_START_ELEV_UP,
    // Master Sword Pull & Resonance
    DS_CERE_MS_ENERGY,
    DS_CERE_MS_EFFECT1,
    DS_CERE_MS_EFFECT3,
    DS_CERE_MS_CANCEL,
    DS_CERE_MS_AURA,
    DS_CERE_MS_GLOW,
    // Great Fairy, Cooking, Hestu Dance & Pouch, Horse God, Vessels, Tower & Dragon
    DS_CERE_FAIRY_OMEN,
    DS_CERE_FAIRY_BUD,
    DS_CERE_FAIRY_APPEAR_BGM,
    DS_CERE_FAIRY_UP2,
    DS_CERE_FAIRY_UP3,
    DS_CERE_FAIRY_UP4,
    DS_CERE_COOK_SUCCESS,
    DS_CERE_COOK_GREAT,
    DS_CERE_COOK_FAIL,
    DS_CERE_HESTU_BGM,
    DS_CERE_HESTU_DANCE,
    DS_CERE_POUCH_EXTEND,
    DS_CERE_HORSE_GOD_DANCE,
    DS_CERE_HORSE_GOD_OMEN,
    DS_CERE_HORSE_REVIVE_OMEN,
    DS_CERE_HORSE_REVIVE_START,
    DS_CERE_HORSE_REVIVE_END,
    DS_CERE_HEART_MAX_UP,
    DS_CERE_STAMINA_MAX_UP,
    DS_CERE_HEART_MAX_DOWN,
    DS_CERE_EXTRA_HEART_UP,
    DS_CERE_EXTRA_STAMINA_UP,
    DS_CERE_TOWER_OPEN_BGM,
    DS_CERE_DRAGON_CLEANSE,
    DS_CERE_MEMORY_START,
    DS_CERE_MEMORY_END,
    DS_CERE_MEMORY_END_LAST,
    DS_CERE_COUNT
};

enum {
    DS_CERE_GLOW_NONE = 0,
    DS_CERE_GLOW_SHEIKAH = 1,  // Guidance Stone rune download (#1EA8FF)
    DS_CERE_GLOW_ORB = 2,      // Shrine Spirit Orb / barrier shatter (#FFD86E)
    DS_CERE_GLOW_WARP = 3,     // Fast travel / shrine warp (#28C8FF)
};

enum {
    DS_SPK_TACTILE_BOW_CREAK = 1,
    DS_SPK_TACTILE_BOW_TWANG,
    DS_SPK_TACTILE_STEP_GRASS,
    DS_SPK_TACTILE_STEP_STONE,
    DS_SPK_TACTILE_STEP_WOOD,
    DS_SPK_TACTILE_STEP_METAL,
    DS_SPK_TACTILE_STEP_WATER,
    DS_SPK_TACTILE_STEP_SAND,
    DS_SPK_TACTILE_STEP_SNOW,
    DS_SPK_TACTILE_STEP_ICE,
    DS_SPK_TACTILE_STEP_BONE,
    DS_SPK_TACTILE_STEP_SOIL,
    DS_SPK_TACTILE_STEP_CLOTH,
    DS_SPK_TACTILE_THUNDER,
    DS_SPK_TACTILE_BLOCK,
    DS_SPK_TACTILE_PROTECTION,
    DS_SPK_TACTILE_PARRY,
    DS_SPK_TACTILE_SLOWMO_ENTER,
    DS_SPK_TACTILE_BREAK,
    DS_SPK_TACTILE_GLIDER,
};

void dualsense_speaker_load_clips(const char *romfs_dir);
void dualsense_speaker_play_clip(int clip_id, float gain);
void dualsense_speaker_raindrop(float amp, float freq_hz);
void dualsense_speaker_set_rain(float light_lvl, float heavy_lvl, bool active);
void dualsense_speaker_set_snow(float gust);
void dualsense_speaker_step(int kind, float gain, int depth);
void dualsense_speaker_tactile(int kind, float amp);
void dualsense_slowmo_enter(void);
void dualsense_speaker_on_voice(uint64_t voice, const int16_t *coefs);
void dualsense_speaker_drop_voice(uint64_t voice);
float dualsense_speaker_voice_duck(uint64_t voice);
uint32_t dualsense_speaker_duck_epoch(void);
float dualsense_speaker_duck_for(int speaker_mode, bool speaker_hw_active, bool headset_fallback, int duck_class);

// ---- Pure DSP, HID packet, bow-safety, and LED helpers (shared with tools/test_dualsense_immersion.c)
typedef struct {
    bool set_led_setup;
    bool set_triggers;
    uint8_t right_trig[11];
    uint8_t left_trig[11];
    bool set_audio;
    bool speaker_enable;
    int speaker_volume;  // 10..100
    bool set_lightbar;
    uint8_t rgb[3];
    bool set_player_leds;
    uint8_t player_leds; // bits 0..4
    bool player_leds_fade; // true: omit 0x20 instant bit so DualSense hardware fades smoothly (cooldown breathing)
    bool set_mute_led;
    uint8_t mute_led;    // 0=off, 1=solid, 2=pulse
} DsHidPacketSpec;

void ds_build_led_setup_packet(uint8_t out[47]);
void ds_build_hid_packet(uint8_t out[47], const DsHidPacketSpec *spec);
void ds_hid_spec_merge(DsHidPacketSpec *dst, const DsHidPacketSpec *src);
uint8_t ds_speaker_hw_volume(int vol_pct);
float ds_speaker_sw_trim(int vol_pct);

typedef struct {
    double b0, b1, b2, a1, a2;
    double z1, z2;
} DsHpf350;

void ds_hpf350_init(DsHpf350 *h, double sample_rate);
float ds_hpf350_process(DsHpf350 *h, float x);

typedef struct {
    uint32_t prev_state;
    uint64_t shot_ns;
    bool shot_fired;
} DsBowTracker;

void ds_bow_transition(DsBowTracker *bt, uint32_t raw_state, uint64_t now_ns, bool *out_released, bool *out_allow_draw);

void ds_vcm_duck_mix(float *l, float *r, const float *native_l, const float *native_r,
                     const float *fx_l, const float *fx_r, int n, double rate, float native_amp, float *duck_gain);

void ds_stamina_leds(float stamina, float max_stamina, bool exhausted, uint8_t *out_pled, uint8_t *out_mute);
uint8_t ds_champions_leds(bool revali_ready, bool daruk_ready, bool urbosa_ready, bool mipha_ready,
                          int unlocked_mask, bool sneaking);
uint8_t ds_champions_leds_live(bool revali_ready, bool daruk_ready, bool urbosa_ready, bool mipha_ready,
                               int unlocked_mask, bool sneaking, uint64_t now_ns, bool *out_breathing);
uint8_t ds_slowmo_player_leds(uint64_t now_ns);
uint8_t ds_champions_or_stamina_leds(bool revali_ready, bool daruk_ready, bool urbosa_ready, bool mipha_ready,
                                     int unlocked_mask, bool sneaking, bool slowmo_active,
                                     float stamina, float max_stamina, bool exhausted, uint64_t now_ns);

typedef struct {
    uint64_t load_end_ns;
    uint64_t cand_since_ns;
    uint8_t stable_pled;
    uint8_t cand_pled;
    bool initialized;
} DsPlayerLedFilter;

uint8_t ds_player_led_filter(DsPlayerLedFilter *f, uint8_t raw_pled, bool loading, bool in_menu,
                             bool slowmo_active, uint64_t now_ns);

bool ds_should_send_led(const uint8_t cur_rgb[3], uint8_t cur_pled, uint8_t cur_mute,
                        const uint8_t last_rgb[3], uint8_t last_pled, uint8_t last_mute,
                        uint64_t now_ns, uint64_t last_sent_ns, bool valid);

void ds_lightbar_compute(uint8_t out_rgb[3], int lightbar_mode, bool play, const uint8_t *ambient, bool in_combat,
                         bool blood_moon, int cur_hearts_q, int max_hearts_q,
                         const uint64_t glow_ts[DS_GLOW_COUNT], const float glow_strength[DS_GLOW_COUNT],
                         uint64_t now_ns);
void ds_lightbar_compute_mode(uint8_t out_rgb[3], int lightbar_mode, DsSessionMode mode, const uint8_t *ambient,
                              bool in_combat, bool blood_moon, int cur_hearts_q, int max_hearts_q,
                              const uint64_t glow_ts[DS_GLOW_COUNT], const float glow_strength[DS_GLOW_COUNT],
                              uint64_t now_ns);

bool ds_is_low_hp(bool play, int cur_hearts_q, int max_hearts_q);
float ds_low_hp_lub_dub_env(uint64_t now_ns);

typedef struct {
    uint64_t cycle;
    bool beat1_fired;
    bool beat2_fired;
    bool active;
} DsLowHpVcmState;

int ds_low_hp_vcm_step(DsLowHpVcmState *st, uint64_t now_ns, bool active);

typedef struct {
    uint64_t cycle;
    bool active;
} DsExhaustedVcmState;

bool ds_exhausted_vcm_step(DsExhaustedVcmState *st, uint64_t now_ns, bool active);

typedef struct {
    float max_stamina_seen;
    float prev_stamina;
    uint64_t exhausted_ns;
    bool latched;
} DsStaminaTracker;

void ds_stamina_update(DsStaminaTracker *st, bool play, float stamina, uint64_t now_ns,
                       bool *out_exhausted, bool *out_refilled);

void ds_speaker_render_bus(float *out_mono, int n, double rate, bool allow_audio, float master_gain);

// ---- Cutscene / Pre-rendered Movie Cinema LFE Haptics (active strictly in DS_MODE_CUTSCENE)
typedef struct {
    double b0, b1, b2, a1, a2;
    double x1, x2, y1, y2;
} DsCinemaBiquad;

typedef struct {
    uint32_t sample_rate;
    DsCinemaBiquad lp[2], hp[2], lfe_lp, lfe_hp;
    float sub_env[2], mid_env[2], lfe_env, gate[2];
    float k_sub_atk, k_sub_rel, k_mid_atk, k_mid_rel, k_gate_atk, k_gate_rel;
    double decim_phase;
    bool active;
} DsCinemaDsp;

void ds_cinema_dsp_init(DsCinemaDsp *d, uint32_t sample_rate);
void ds_cinema_dsp_step(DsCinemaDsp *d, float fl, float fr, float lfe, float *out_l, float *out_r);
bool dualsense_cinema_audio_wanted(void);
void dualsense_cinema_audio(const float *fl, const float *fr, const float *lfe, uint32_t n, uint32_t sample_rate);

#ifdef __cplusplus
}
#endif
