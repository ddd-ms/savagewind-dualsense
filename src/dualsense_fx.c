// Haptic effects made from the game's own sounds (Controls > DualSense ambient haptics), mixed into the DualSense's HD
// haptics (runtime/hle/dualsense.c) beside the game's HD Rumble, plus synchronized DualSense speaker & LED cues.
//
// Ported from Pedro-Cesar-Rocha/rx580-SavageWindRecomp (commit 2f7f29d6ee949e33fff2e53d6dc01cd79840a778, MIT License)
// and upgraded with gamefs/NUP archive support, indoor/menu/pause rain fade-out, bow-release recoil sync, and
// DualSense built-in speaker tactile/diegetic triggers.
//
// SAVAGEWIND_DS_LOG=2 logs each effect started; 3 logs them, made and measured, with no DualSense playing too.
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <dirent.h>

#include "hle.h"
#include "platform.h"
#include "settings.h"
#include "dualsense.h"
#ifdef SW_RUNTIME
#include "gamefs.h"
#endif

#define FX_RATE 8000                 // the effects' own sample rate (what they hold stays under 1.2 kHz)
#define FX_SLOTS 32
#define FX_MAX (FX_RATE * 3)         // 3 s at most
#define TAU 6.283185307179586

static int fx_log(void) {
    const char *v = ENV("SAVAGEWIND_DS_LOG");
    return v ? atoi(v) : 0;
}

static inline uint16_t rd16(const uint8_t *p) { uint16_t v; memcpy(&v, p, 2); return v; }
static inline uint32_t rd32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }
static inline int32_t rd32i(const uint8_t *p) { int32_t v; memcpy(&v, p, 4); return v; }
static inline uint64_t rd64(const uint8_t *p) { uint64_t v; memcpy(&v, p, 8); return v; }
static bool in_guest(uint64_t a, uint64_t n) { return a >= GUEST_LO && a < GUEST_HI && n <= GUEST_HI - a; }

// ------------------------------------------------------------------ grounds
enum { G_NONE, G_GRASS, G_SOIL, G_SAND, G_SNOW, G_STONE, G_METAL, G_WOOD, G_ICE, G_CLOTH, G_BONE, G_WATER, G_COUNT };

static uint8_t ground_of(const char *m, size_t n) {
    static const struct { const char *p; uint8_t g; } t[] = {
        {"GrassWithMud", G_SOIL}, {"Grass", G_GRASS}, {"Soil", G_SOIL}, {"Mud", G_SOIL}, {"Dirt", G_SOIL},
        {"HeavySand", G_SAND}, {"Sand", G_SAND}, {"HeavySnow", G_SNOW}, {"Snow", G_SNOW},
        {"Stone", G_STONE}, {"Rock", G_STONE}, {"Metal", G_METAL}, {"Wood", G_WOOD},
        {"Ice", G_ICE}, {"Cloth", G_CLOTH}, {"Bone", G_BONE}, {"Water", G_WATER},
    };
    for (size_t i = 0; i < sizeof t / sizeof *t; i++)
        if (n >= strlen(t[i].p) && !strncmp(m, t[i].p, strlen(t[i].p))) return t[i].g;
    return G_NONE;
}

// Per-ground step scaling (~30% gentler overall): hard surfaces (Metal, Stone, Wood, Bone, Ice) feel crisp & distinct
// while soft surfaces (Soil/Dirt/Mud, Grass, Sand, Cloth) stay a delicate, non-fatiguing soft-ground touch.
static float ground_step_scale(uint8_t g) {
    switch (g) {
    case G_METAL: return 0.52f;  // ~0.37 on run
    case G_STONE: return 0.44f;  // ~0.32 on run
    case G_WOOD:  return 0.38f;  // ~0.27 on run
    case G_BONE:  return 0.37f;  // ~0.27 on run
    case G_ICE:   return 0.35f;  // ~0.25 on run
    case G_SNOW:  return 0.34f;  // ~0.24 on run
    case G_WATER: return 0.36f;  // ~0.26 on run
    case G_SAND:  return 0.18f;  // ~0.13 on run
    case G_SOIL:  return 0.16f;  // ~0.115 on run
    case G_GRASS: return 0.15f;  // ~0.11 on run
    case G_CLOTH: return 0.15f;  // ~0.11 on run
    default:      return 0.15f;
    }
}

// ------------------------------------------------------------------ timbres
typedef struct {
    float body_hz, body_ms, body_amp, rise_ms, drop;
    float mode_hz[3], mode_ms[3], mode_amp[3];
    float click_amp, click_hz;
    float grain_rate, grain_lo, grain_hi, grain_ms, grain_amp, grain_len;
} Timbre;

enum {  // after the grounds' own (G_*)
    T_STRING = G_COUNT, T_CREAK, T_CLANG, T_KNOCK, T_BLAST, T_THUNDER, T_SPLASH, T_ZAP, T_TICK, T_CLOCK, T_GLASS, T_SOFT,
    T_WHOOSH, T_SCRAPE, T_SPARKLE, T_THUMP, T_CRUNCH, T_HUM, T_PULSE, T_COUNT,
    T_GROUND = 255  // (a recipe's: the sound's ground's)
};

static const Timbre timbres[T_COUNT] = {
    // the grounds under Link's feet, hands and hooves (tuned for DualSense VCM mechanical band ~80-350 Hz)
    [G_NONE]  = {.body_hz = 85, .body_ms = 14, .body_amp = .8f, .rise_ms = 1.5f, .mode_hz = {150}, .mode_ms = {18},
                 .mode_amp = {.45f}, .click_amp = .3f, .click_hz = 540, .grain_rate = 300, .grain_lo = 220,
                 .grain_hi = 420, .grain_ms = 2, .grain_amp = .45f, .grain_len = 50},
    [G_GRASS] = {.body_hz = 60, .body_ms = 12, .body_amp = .65f, .rise_ms = 5.5f,
                 .grain_rate = 750, .grain_lo = 130, .grain_hi = 240, .grain_ms = 3.5f, .grain_amp = .65f, .grain_len = 95},
    [G_SOIL]  = {.body_hz = 64, .body_ms = 13, .body_amp = .65f, .rise_ms = 5.0f,
                 .grain_rate = 420, .grain_lo = 110, .grain_hi = 210, .grain_ms = 3, .grain_amp = .50f, .grain_len = 65},
    [G_SAND]  = {.body_hz = 68, .body_ms = 16, .body_amp = .55f, .rise_ms = 5,
                 .grain_rate = 1800, .grain_lo = 280, .grain_hi = 620, .grain_ms = 1.5f, .grain_amp = 1.15f, .grain_len = 165},
    [G_SNOW]  = {.body_hz = 74, .body_ms = 17, .body_amp = .65f, .rise_ms = 5, .mode_hz = {230}, .mode_ms = {34},
                 .mode_amp = {.45f}, .grain_rate = 750, .grain_lo = 190, .grain_hi = 340, .grain_ms = 4.5f, .grain_amp = .90f,
                 .grain_len = 150},
    [G_STONE] = {.body_hz = 135, .body_ms = 18, .body_amp = 1.0f, .rise_ms = 0.6f, .mode_hz = {310}, .mode_ms = {11},
                 .mode_amp = {.65f}, .click_amp = .35f, .click_hz = 560, .grain_rate = 160, .grain_lo = 320,
                 .grain_hi = 560, .grain_ms = 1.5f, .grain_amp = .22f, .grain_len = 25},
    [G_METAL] = {.body_hz = 190, .body_ms = 42, .body_amp = .90f, .rise_ms = 0.8f, .mode_hz = {510, 780},
                 .mode_ms = {105, 62}, .mode_amp = {.65f, .30f}, .click_amp = .45f, .click_hz = 820},
    [G_WOOD]  = {.body_hz = 95, .body_ms = 18, .body_amp = .85f, .rise_ms = 1.0f, .mode_hz = {160, 285}, .mode_ms = {34, 22},
                 .mode_amp = {.75f, .40f}, .click_amp = .35f, .click_hz = 560, .grain_rate = 100, .grain_lo = 200,
                 .grain_hi = 300, .grain_ms = 2, .grain_amp = .30f, .grain_len = 35},
    [G_ICE]   = {.body_hz = 115, .body_ms = 13, .body_amp = .80f, .rise_ms = 0.9f, .mode_hz = {480, 820}, .mode_ms = {24, 15},
                 .mode_amp = {.55f, .35f}, .click_amp = .55f, .click_hz = 920, .grain_rate = 420, .grain_lo = 520,
                 .grain_hi = 920, .grain_ms = 1.2f, .grain_amp = .65f, .grain_len = 65},
    [G_CLOTH] = {.body_hz = 62, .body_ms = 14, .body_amp = .85f, .rise_ms = 4.5f},
    [G_BONE]  = {.body_hz = 110, .body_ms = 14, .body_amp = .80f, .rise_ms = 1, .mode_hz = {230}, .mode_ms = {20},
                 .mode_amp = {.60f}, .click_amp = .45f, .click_hz = 740, .grain_rate = 500, .grain_lo = 420,
                 .grain_hi = 760, .grain_ms = 1.2f, .grain_amp = .60f, .grain_len = 48},
    [G_WATER] = {.body_hz = 62, .body_ms = 28, .body_amp = .80f, .rise_ms = 10,
                 .grain_rate = 460, .grain_lo = 110, .grain_hi = 250, .grain_ms = 8, .grain_amp = .85f, .grain_len = 220},
    // the rest
    [T_STRING]  = {.body_hz = 110, .body_ms = 60, .body_amp = 1, .rise_ms = 1, .drop = .15f, .mode_hz = {220},
                   .mode_ms = {30}, .mode_amp = {.3f}, .click_amp = .4f, .click_hz = 700},
    [T_CREAK]   = {.grain_rate = 180, .grain_lo = 140, .grain_hi = 260, .grain_ms = 6, .grain_amp = .6f},
    [T_CLANG]   = {.body_hz = 70, .body_ms = 20, .body_amp = .8f, .rise_ms = 1, .mode_hz = {260, 430, 760},
                   .mode_ms = {120, 80, 40}, .mode_amp = {.6f, .4f, .2f}, .click_amp = .6f, .click_hz = 900},
    [T_KNOCK]   = {.body_hz = 85, .body_ms = 16, .body_amp = 1, .rise_ms = 1, .mode_hz = {130, 290}, .mode_ms = {50, 30},
                   .mode_amp = {.7f, .35f}, .click_amp = .45f, .click_hz = 650, .grain_rate = 80, .grain_lo = 180,
                   .grain_hi = 320, .grain_ms = 2, .grain_amp = .2f, .grain_len = 50},
    [T_BLAST]   = {.body_hz = 38, .body_ms = 260, .body_amp = 1, .rise_ms = 8, .drop = .2f, .click_amp = .5f,
                   .click_hz = 400, .grain_rate = 300, .grain_lo = 80, .grain_hi = 200, .grain_ms = 6, .grain_amp = .4f,
                   .grain_len = 600},
    [T_THUNDER] = {.body_hz = 34, .body_ms = 700, .body_amp = 1, .rise_ms = 60, .drop = .1f, .click_amp = .2f,
                   .click_hz = 300, .grain_rate = 80, .grain_lo = 300, .grain_hi = 600, .grain_ms = 2, .grain_amp = .4f,
                   .grain_len = 1500},
    [T_SPLASH]  = {.body_hz = 50, .body_ms = 60, .body_amp = 1, .rise_ms = 12, .click_amp = .1f, .click_hz = 300,
                   .grain_rate = 350, .grain_lo = 120, .grain_hi = 280, .grain_ms = 7, .grain_amp = .45f, .grain_len = 400},
    [T_ZAP]     = {.body_hz = 55, .body_ms = 0, .body_amp = .6f, .rise_ms = 1, .click_amp = .3f, .click_hz = 700,
                   .grain_rate = 1200, .grain_lo = 120, .grain_hi = 200, .grain_ms = 3, .grain_amp = .6f},
    [T_TICK]    = {.body_hz = 170, .body_ms = 6, .body_amp = .6f, .rise_ms = .5f, .click_amp = .5f, .click_hz = 650},
    [T_CLOCK]   = {.mode_hz = {320}, .mode_ms = {10}, .mode_amp = {.6f}, .click_amp = 1, .click_hz = 750},
    [T_GLASS]   = {.body_hz = 80, .body_ms = 10, .body_amp = .5f, .rise_ms = 1, .mode_hz = {560, 940, 1150},
                   .mode_ms = {35, 25, 15}, .mode_amp = {.5f, .3f, .15f}, .click_amp = .8f, .click_hz = 1100,
                   .grain_rate = 500, .grain_lo = 600, .grain_hi = 1100, .grain_ms = 1, .grain_amp = .35f, .grain_len = 200},
    [T_SOFT]    = {.body_hz = 70, .body_ms = 40, .body_amp = 1, .rise_ms = 8, .grain_rate = 80, .grain_lo = 120,
                   .grain_hi = 200, .grain_ms = 5, .grain_amp = .2f, .grain_len = 80},
    [T_WHOOSH]  = {.grain_rate = 700, .grain_lo = 120, .grain_hi = 280, .grain_ms = 4, .grain_amp = .6f},
    [T_SCRAPE]  = {.click_amp = .3f, .click_hz = 900, .grain_rate = 900, .grain_lo = 300, .grain_hi = 600,
                   .grain_ms = 2, .grain_amp = .5f},
    [T_SPARKLE] = {.click_amp = .3f, .click_hz = 800, .grain_rate = 60, .grain_lo = 420, .grain_hi = 750,
                   .grain_ms = 12, .grain_amp = .7f},
    [T_THUMP]   = {.body_hz = 50, .body_ms = 60, .body_amp = 1, .rise_ms = 2, .drop = .1f, .click_amp = .15f,
                   .click_hz = 400},
    [T_CRUNCH]  = {.body_hz = 75, .body_ms = 25, .body_amp = .8f, .rise_ms = 2, .click_amp = .5f, .click_hz = 600,
                   .grain_rate = 900, .grain_lo = 250, .grain_hi = 600, .grain_ms = 1.5f, .grain_amp = .5f, .grain_len = 250},
    [T_HUM]     = {.body_hz = 60, .body_amp = .8f, .rise_ms = 5, .grain_rate = 40, .grain_lo = 110, .grain_hi = 130,
                   .grain_ms = 20, .grain_amp = .3f},
    [T_PULSE]   = {.body_hz = 90, .body_ms = 25, .body_amp = 1, .rise_ms = 3},
};

// ------------------------------------------------------------------ the recipes
enum { K_IMPACT, K_FLOW, K_TICK, K_HEART, K_SUSTAIN };
enum { SIDE_BOTH, SIDE_L, SIDE_R, SIDE_FRONT, SIDE_REAR, SIDE_SWEEP, SIDE_ALT };
enum { SUS_RAIN_LIGHT, SUS_RAIN_HEAVY, SUS_GLIDE, SUS_FALL, SUS_WATERFALL, SUS_GRASS, SUS_UPDRAFT, SUS_SAND, SUS_MAGNE,
       SUS_SLOWMO, SUS_COOK, SUS_COUNT };
enum {
    // moving
    FX_STEP_WALK, FX_STEP_RUN, FX_STEP_DASH, FX_STEP_BARE, FX_LAND_WEAK, FX_LAND, FX_LAND_STRONG, FX_JUMP, FX_CLIMB,
    FX_SLIDE, FX_SURF, FX_HOOF_WALK, FX_HOOF_TROT, FX_HOOF_GALLOP, FX_HORSE_LAND, FX_ROLL, FX_WADE, FX_SWIM, FX_SPLASH_IN,
    FX_SPLASH_OUT, FX_GLIDER_OPEN, FX_GLIDER_CLOSE, FX_BOG, FX_LAVA,
    // fighting
    FX_SWORD_DRAW, FX_SHEATHE, FX_SWING, FX_CRIT, FX_RECOIL, FX_LUMBER, FX_SPIN, FX_CHARGE, FX_BREAK, FX_THROW,
    FX_SHIELD_UP, FX_SHIELD_DOWN, FX_GUARD, FX_NO_DAMAGE, FX_SHOCKWAVE, FX_SWORD_BEAM, FX_BOOMERANG, FX_ENEMY_POOF,
    // the bow
    FX_BOW_DRAW, FX_BOW_RELEASE, FX_ARROW_ELEMENT, FX_ARROW_CHARGED, FX_ARROW_FIRE, FX_ARROW_ICE, FX_ARROW_SHOCK,
    FX_ARROW_ANCIENT, FX_ARROW_HIT,
    // runes, the Sheikah Slate
    FX_BOMB_SPAWN, FX_BOMB_HOLD, FX_BOMB_CANCEL, FX_EXPLODE, FX_MAGNE_ON, FX_MAGNE_GRAB, FX_MAGNE_STOP, FX_STASIS_START,
    FX_STASIS_HIT, FX_STASIS_TICK, FX_STASIS_END, FX_CRYONIS, FX_CRYONIS_BREAK, FX_SENSOR, FX_SLATE, FX_CAMERA,
    // the Champions
    FX_URBOSA, FX_REVALI, FX_MIPHA, FX_DARUK_HIT, FX_CHAMPION_READY,
    // the world
    FX_THUNDER, FX_LIGHTNING_NEAR, FX_LIGHTNING_FAR, FX_GUARDIAN_SEARCH, FX_GUARDIAN_LOCKING, FX_GUARDIAN_LOCKED,
    FX_GUARDIAN_CHARGE, FX_GUARDIAN_BEAM, FX_GUARDIAN_BLAST, FX_SHOCK, FX_IGNITE, FX_FROZEN, FX_THAW, FX_CHEST_OPEN,
    FX_CHEST_KICK, FX_SMASH, FX_COOK_START, FX_COOK_HOP, FX_KOROK, FX_KOROK_SEED, FX_ITEM_GET, FX_EAT, FX_DRINK, FX_FAIRY,
    FX_HEART_UP, FX_HEART, FX_CHALLENGE, FX_RUPEES, FX_HORSE_SOOTHE, FX_SPUR, FX_NEIGH, FX_WHISTLE,
    // menus
    FX_UI_CURSOR, FX_UI_DECIDE, FX_UI_CANCEL, FX_UI_PAGE, FX_UI_OPEN, FX_UI_CLOSE, FX_UI_INVALID, FX_UI_LOCKON,
    FX_UI_TALK, FX_UI_STAMP, FX_UI_EQUIP, FX_UI_SWITCH, FX_UI_DISCARD,
    // loops
    FX_RAIN_LIGHT, FX_RAIN_HEAVY, FX_GLIDE, FX_FALL, FX_WATERFALL, FX_GRASS, FX_UPDRAFT, FX_DESERT_WIND, FX_MAGNE_HOLD,
    FX_SLOWMO, FX_COOKING,
    FX_COUNT
};

typedef struct {
    const char *name;
    float gain;
    uint8_t kind;
    uint8_t timbre;
    float tone;
    float body_ms;
    float max_ms;
    uint8_t side, sus, trig;
    uint8_t relaunch;
} Recipe;

#define I(n, g, tim, tone, ms, mx, side, trig) {n, g, K_IMPACT, tim, tone, ms, mx, side, 0, trig, 0}
#define IL(n, g, tim, tone, ms, mx, side) {n, g, K_IMPACT, tim, tone, ms, mx, side, 0, 0, 1}
#define F(n, g, tim, tone, mx, side, trig) {n, g, K_FLOW, tim, tone, 0, mx, side, 0, trig, 0}
#define TK(n, g, tim, tone, ms, side, trig) {n, g, K_TICK, tim, tone, ms, 0, side, 0, trig, 0}
#define L(n, g, sus, trig) {n, g, K_SUSTAIN, 0, 0, 0, 0, SIDE_BOTH, sus, trig, 0}
static const Recipe recipes[FX_COUNT] = {
    [FX_STEP_WALK]      = I("step, walking",       .55f, T_GROUND,      0,    0, 400, SIDE_BOTH, DS_TE_GROUND),
    [FX_STEP_RUN]       = I("step, running",       .72f, T_GROUND,      0,    0, 400, SIDE_BOTH, DS_TE_GROUND),
    [FX_STEP_DASH]      = I("step, sprinting",     .90f, T_GROUND,      0,    0, 400, SIDE_BOTH, DS_TE_GROUND),
    [FX_STEP_BARE]      = I("step, barefoot",      .62f, T_GROUND,      0,    0, 400, SIDE_BOTH, DS_TE_GROUND),
    [FX_LAND_WEAK]      = I("landing",             .75f, T_GROUND,     58,   45, 600, SIDE_BOTH, DS_TE_GROUND),
    [FX_LAND]           = I("landing, hard",       .90f, T_GROUND,     50,   70, 800, SIDE_BOTH, DS_TE_GROUND),
    [FX_LAND_STRONG]    = I("landing, heavy",      1.0f, T_GROUND,     42,  110, 1000, SIDE_BOTH, DS_TE_GROUND),
    [FX_JUMP]           = I("jump",                .42f, T_GROUND,  -1.2f,    0, 350, SIDE_BOTH, 0),
    [FX_CLIMB]          = I("climbing grip",       .55f, T_GROUND,  -1.3f,    0, 350, SIDE_BOTH, DS_TE_CLIMB),
    [FX_SLIDE]          = F("slide",               .45f, T_GROUND,      0, 1500, SIDE_BOTH, 0),
    [FX_SURF]           = F("shield surf",         .50f, T_GROUND,      0, 1500, SIDE_BOTH, DS_TE_SURF),
    [FX_HOOF_WALK]      = I("hoof, walking",       .48f, T_GROUND,   -.8f,   30, 400, SIDE_BOTH, 0),
    [FX_HOOF_TROT]      = I("hoof, trotting",      .62f, T_GROUND,   -.8f,   30, 400, SIDE_BOTH, 0),
    [FX_HOOF_GALLOP]    = I("hoof, galloping",     .78f, T_GROUND,  -.75f,   35, 400, SIDE_BOTH, 0),
    [FX_HORSE_LAND]     = I("horse landing",       .90f, T_GROUND,     45,   80, 800, SIDE_BOTH, 0),
    [FX_ROLL]           = F("roll",                .45f, T_SOFT,        0,  700, SIDE_BOTH, 0),
    [FX_WADE]           = I("wading",              .42f, T_GROUND,      0,    0, 600, SIDE_BOTH, 0),
    [FX_SWIM]           = F("swimming stroke",     .45f, T_SPLASH,      0,  800, SIDE_BOTH, DS_TE_SWIM),
    [FX_SPLASH_IN]      = F("into the water",      .70f, T_SPLASH,      0,  900, SIDE_BOTH, 0),
    [FX_SPLASH_OUT]     = F("out of the water",    .40f, T_SPLASH,      0,  600, SIDE_BOTH, 0),
    [FX_GLIDER_OPEN]    = F("paraglider open",     .65f, T_WHOOSH,     80,  600, SIDE_BOTH, DS_TE_GLIDE_ON),
    [FX_GLIDER_CLOSE]   = F("paraglider shut",     .35f, T_SOFT,        0,  400, SIDE_BOTH, DS_TE_GLIDE_OFF),
    [FX_BOG]            = F("mud",                 .55f, T_SPLASH,     45, 1000, SIDE_BOTH, 0),
    [FX_LAVA]           = F("lava",                1.0f, T_BLAST,       0, 1500, SIDE_BOTH, DS_TE_SHOCK),
    [FX_SWORD_DRAW]     = F("sword drawn",         .40f, T_SCRAPE,      0,  500, SIDE_R,    0),
    [FX_SHEATHE]        = I("sword sheathed",      .38f, T_CLANG,     110,   12, 350, SIDE_R,    0),
    [FX_SWING]          = F("swing",               .35f, T_WHOOSH,      0,  450, SIDE_SWEEP, 0),
    [FX_CRIT]           = I("critical hit",        1.0f, T_KNOCK,      60,   50, 600, SIDE_BOTH, DS_TE_RECOIL),
    [FX_RECOIL]         = I("weapon recoils",      .85f, T_GROUND,      0,    0, 450, SIDE_R,    DS_TE_RECOIL),
    [FX_LUMBER]         = I("chopping",            .75f, T_GROUND,      0,    0, 450, SIDE_R,    DS_TE_RECOIL),
    [FX_SPIN]           = F("spin attack",         .65f, T_WHOOSH,     90,  900, SIDE_SWEEP, 0),
    [FX_CHARGE]         = F("charging",            .35f, T_HUM,         0, 1500, SIDE_BOTH, 0),
    [FX_BREAK]          = F("breaking",            .90f, T_GLASS,       0,  800, SIDE_BOTH, DS_TE_RECOIL),
    [FX_THROW]          = F("weapon thrown",       .35f, T_WHOOSH,      0,  450, SIDE_SWEEP, 0),
    [FX_SHIELD_UP]      = I("shield raised",       .35f, T_SOFT,      110,   20, 300, SIDE_L,    DS_TE_SHIELD_UP),
    [FX_SHIELD_DOWN]    = TK("shield lowered",     .25f, T_TICK,      110,   12, SIDE_L,    DS_TE_SHIELD_DOWN),
    [FX_GUARD]          = I("shield block",        .95f, T_CLANG,       0,    0, 600, SIDE_L,    DS_TE_GUARD),
    [FX_NO_DAMAGE]      = I("blow, no harm",       .45f, T_THUMP,      85,   25, 350, SIDE_BOTH, 0),
    [FX_SHOCKWAVE]      = F("shockwave",           .80f, T_BLAST,       0,  900, SIDE_BOTH, 0),
    [FX_SWORD_BEAM]     = F("sword beam",          .45f, T_SCRAPE,      0,  600, SIDE_R,    0),
    [FX_BOOMERANG]      = I("boomerang caught",    .50f, T_KNOCK,       0,    0, 350, SIDE_R,    0),
    [FX_ENEMY_POOF]     = F("enemy gone",          .40f, T_SOFT,        0,  600, SIDE_BOTH, 0),
    [FX_BOW_DRAW]       = F("bowstring drawn",     .40f, T_CREAK,       0,  700, SIDE_R,    DS_TE_BOW_DRAW),
    [FX_BOW_RELEASE]    = I("arrow loosed",        .90f, T_STRING,      0,    0, 450, SIDE_R,    DS_TE_BOW_RELEASE),
    [FX_ARROW_ELEMENT]  = I("elemental arrow",     .80f, T_STRING,     90,   80, 550, SIDE_R,    DS_TE_BOW_RELEASE),
    [FX_ARROW_CHARGED]  = TK("arrow charged",      .35f, T_SPARKLE,     0,    0, SIDE_R,    0),
    [FX_ARROW_FIRE]     = F("fire arrow bursts",   .60f, T_BLAST,       0,  800, SIDE_BOTH, 0),
    [FX_ARROW_ICE]      = F("ice arrow bursts",    .55f, T_GLASS,       0,  700, SIDE_BOTH, 0),
    [FX_ARROW_SHOCK]    = F("shock arrow bursts",  .60f, T_ZAP,         0,  900, SIDE_BOTH, 0),
    [FX_ARROW_ANCIENT]  = F("ancient arrow",       .85f, T_BLAST,       0, 1200, SIDE_BOTH, 0),
    [FX_ARROW_HIT]      = I("arrow strikes",       .30f, T_GROUND,      0,    0, 350, SIDE_BOTH, 0),
    [FX_BOMB_SPAWN]     = F("bomb appears",        .40f, T_SPARKLE,   140,  500, SIDE_BOTH, 0),
    [FX_BOMB_HOLD]      = TK("bomb lifted",        .30f, T_TICK,      120,   10, SIDE_BOTH, 0),
    [FX_BOMB_CANCEL]    = TK("bomb gone",          .28f, T_TICK,       90,   10, SIDE_BOTH, 0),
    [FX_EXPLODE]        = F("explosion",           1.0f, T_BLAST,       0, 1400, SIDE_BOTH, 0),
    [FX_MAGNE_ON]       = F("Magnesis",            .40f, T_HUM,       110,  600, SIDE_BOTH, 0),
    [FX_MAGNE_GRAB]     = I("Magnesis grabs",      .65f, T_CLANG,      70,   40, 450, SIDE_BOTH, DS_TE_MAGNE),
    [FX_MAGNE_STOP]     = TK("Magnesis lets go",   .35f, T_TICK,       80,   15, SIDE_BOTH, 0),
    [FX_STASIS_START]   = F("Stasis",              .50f, T_HUM,       160,  700, SIDE_BOTH, 0),
    [FX_STASIS_HIT]     = I("Stasis struck",       .60f, T_KNOCK,       0,    0, 350, SIDE_R,    0),
    [FX_STASIS_TICK]    = IL("Stasis ticking",     .40f, T_CLOCK,       0,    0, 3000, SIDE_ALT),
    [FX_STASIS_END]     = F("Stasis released",     .75f, T_BLAST,      55,  800, SIDE_BOTH, 0),
    [FX_CRYONIS]        = F("Cryonis",             .50f, T_GLASS,       0,  900, SIDE_BOTH, 0),
    [FX_CRYONIS_BREAK]  = F("Cryonis breaks",      .70f, T_GLASS,       0,  800, SIDE_BOTH, 0),
    [FX_SENSOR]         = IL("sensor",             .40f, T_TICK,      230,   10, 3000, SIDE_BOTH),
    [FX_SLATE]          = TK("Sheikah Slate",      .30f, T_TICK,      160,   12, SIDE_BOTH, 0),
    [FX_CAMERA]         = I("camera shutter",      .40f, T_CLOCK,       0,    0, 350, SIDE_BOTH, 0),
    [FX_URBOSA]         = F("Urbosa's Fury",       1.0f, T_ZAP,         0, 1800, SIDE_BOTH, DS_TE_SHOCK),
    [FX_REVALI]         = F("Revali's Gale",       .85f, T_WHOOSH,     45, 1800, SIDE_BOTH, 0),
    [FX_MIPHA]          = F("Mipha's Grace",       .60f, T_SPARKLE,    75, 2000, SIDE_BOTH, 0),
    [FX_DARUK_HIT]      = I("Daruk's Protection",  .70f, T_CLANG,       0,    0, 450, SIDE_L,    DS_TE_GUARD),
    [FX_CHAMPION_READY] = TK("ability ready",      .40f, T_SPARKLE,     0,    0, SIDE_BOTH, 0),
    [FX_THUNDER]        = F("thunder",             .90f, T_THUNDER,     0, 2500, SIDE_BOTH, 0),
    [FX_LIGHTNING_NEAR] = F("lightning strike",    1.0f, T_THUNDER,    45, 2000, SIDE_BOTH, DS_TE_SHOCK),
    [FX_LIGHTNING_FAR]  = F("distant lightning",   .50f, T_THUNDER,     0, 2000, SIDE_BOTH, 0),
    [FX_GUARDIAN_SEARCH]  = IL("Guardian searching", .22f, T_TICK,    120,   10, 3000, SIDE_BOTH),
    [FX_GUARDIAN_LOCKING] = IL("Guardian locking on", .38f, T_TICK,   160,   12, 3000, SIDE_ALT),
    [FX_GUARDIAN_LOCKED]  = IL("Guardian locked on", .58f, T_TICK,    200,   12, 3000, SIDE_BOTH),
    [FX_GUARDIAN_CHARGE]  = F("Guardian charging", .50f, T_HUM,         0, 1500, SIDE_BOTH, 0),
    [FX_GUARDIAN_BEAM]    = F("Guardian beam",     .85f, T_ZAP,         0, 1200, SIDE_BOTH, 0),
    [FX_GUARDIAN_BLAST]   = F("Guardian blast",    1.0f, T_BLAST,       0, 1500, SIDE_BOTH, DS_TE_SHOCK),
    [FX_SHOCK]          = F("electric shock",      .95f, T_ZAP,         0, 1200, SIDE_BOTH, DS_TE_SHOCK),
    [FX_IGNITE]         = F("fire",                .35f, T_CRUNCH,      0,  500, SIDE_BOTH, 0),
    [FX_FROZEN]         = F("frozen",              .65f, T_GLASS,       0, 1000, SIDE_BOTH, 0),
    [FX_THAW]           = F("thawed",              .45f, T_GLASS,       0,  700, SIDE_BOTH, 0),
    [FX_CHEST_OPEN]     = F("chest opens",         .65f, T_KNOCK,      70, 1200, SIDE_BOTH, 0),
    [FX_CHEST_KICK]     = I("chest kicked",        .55f, T_KNOCK,       0,    0, 450, SIDE_BOTH, 0),
    [FX_SMASH]          = F("smashed",             .70f, T_CRUNCH,      0,  700, SIDE_BOTH, 0),
    [FX_COOK_START]     = TK("cooking",            .35f, T_TICK,      140,   12, SIDE_BOTH, 0),
    [FX_COOK_HOP]       = I("ingredients hop",     .35f, T_KNOCK,     110,   15, 450, SIDE_ALT,  0),
    [FX_KOROK]          = F("Korok",               .50f, T_SPARKLE,     0,  900, SIDE_BOTH, 0),
    [FX_KOROK_SEED]     = TK("Korok seed",         .40f, T_SPARKLE,     0,    0, SIDE_BOTH, 0),
    [FX_ITEM_GET]       = I("item get",            .45f, T_SPARKLE,     0,    0, 700, SIDE_BOTH, 0),
    [FX_EAT]            = I("eating",              .40f, T_PULSE,      80,   15, 2000, SIDE_ALT, 0),
    [FX_DRINK]          = I("drinking",            .35f, T_PULSE,      70,   20, 1500, SIDE_BOTH, 0),
    [FX_FAIRY]          = F("fairy",               .55f, T_SPARKLE,     0, 2500, SIDE_BOTH, 0),
    [FX_HEART_UP]       = I("hearts filled",       .35f, T_PULSE,      90,   20, 1500, SIDE_ALT,  0),
    [FX_HEART]          = {"low hearts", .50f, K_HEART, T_PULSE, 55, 45, 420, SIDE_BOTH, 0, 0, 0},
    [FX_CHALLENGE]      = F("quest done",          .50f, T_SPARKLE,   180, 1500, SIDE_BOTH, 0),
    [FX_RUPEES]         = IL("rupees",             .22f, T_TICK,      240,    5, 3000, SIDE_ALT),
    [FX_HORSE_SOOTHE]   = I("horse patted",        .40f, T_SOFT,       80,   20, 900, SIDE_ALT,  0),
    [FX_SPUR]           = I("spurs",               .50f, T_THUMP,      85,   30, 450, SIDE_BOTH, 0),
    [FX_NEIGH]          = F("horse neighs",        .30f, T_HUM,        60, 1200, SIDE_BOTH, 0),
    [FX_WHISTLE]        = F("whistle",             .18f, T_SPARKLE,     0,  800, SIDE_BOTH, 0),
    [FX_UI_CURSOR]      = TK("cursor",             .22f, T_TICK,      220,    4, SIDE_BOTH, 0),
    [FX_UI_DECIDE]      = TK("confirm",            .32f, T_TICK,      170,    7, SIDE_BOTH, 0),
    [FX_UI_CANCEL]      = TK("back",               .26f, T_TICK,      120,    7, SIDE_BOTH, 0),
    [FX_UI_PAGE]        = TK("page",               .30f, T_TICK,      140,   10, SIDE_SWEEP, 0),
    [FX_UI_OPEN]        = TK("window",             .24f, T_TICK,      160,    8, SIDE_BOTH, 0),
    [FX_UI_CLOSE]       = TK("window shut",        .20f, T_TICK,      130,    8, SIDE_BOTH, 0),
    [FX_UI_INVALID]     = I("can't",               .32f, T_THUMP,      70,   15, 450, SIDE_BOTH, 0),
    [FX_UI_LOCKON]      = TK("lock on",            .45f, T_TICK,      150,   10, SIDE_L,    DS_TE_LOCKON),
    [FX_UI_TALK]        = TK("text",               .16f, T_TICK,      200,    5, SIDE_BOTH, 0),
    [FX_UI_STAMP]       = TK("map stamp",          .40f, T_KNOCK,     150,    9, SIDE_BOTH, 0),
    [FX_UI_EQUIP]       = TK("equip",              .26f, T_TICK,      180,    8, SIDE_BOTH, 0),
    [FX_UI_SWITCH]      = TK("switch",             .22f, T_TICK,      200,    6, SIDE_BOTH, 0),
    [FX_UI_DISCARD]     = TK("discard",            .32f, T_THUMP,      90,   12, SIDE_BOTH, 0),
    [FX_RAIN_LIGHT]     = L("rain",                .12f, SUS_RAIN_LIGHT, 0),
    [FX_RAIN_HEAVY]     = L("heavy rain",          .16f, SUS_RAIN_HEAVY, 0),
    [FX_GLIDE]          = L("gliding",             .16f, SUS_GLIDE, DS_TE_GLIDE_ON),
    [FX_FALL]           = L("falling wind",        .22f, SUS_FALL, 0),
    [FX_WATERFALL]      = L("waterfall",           .22f, SUS_WATERFALL, 0),
    [FX_GRASS]          = L("tall grass",          .07f, SUS_GRASS, 0),
    [FX_UPDRAFT]        = L("updraft",             .20f, SUS_UPDRAFT, 0),
    [FX_DESERT_WIND]    = L("sandstorm",           .08f, SUS_SAND, 0),
    [FX_MAGNE_HOLD]     = L("Magnesis' pull",      .18f, SUS_MAGNE, DS_TE_MAGNE),
    [FX_SLOWMO]         = L("slow motion",         .30f, SUS_SLOWMO, DS_TE_SLOWMO),
    [FX_COOKING]        = L("pot bubbling",        .12f, SUS_COOK, 0),
};
#undef I
#undef IL
#undef F
#undef TK
#undef L

// ------------------------------------------------------------------ the catalog
typedef struct {
    uint64_t key;
    uint32_t nsamp;
    uint32_t rate;
    uint32_t name;
    uint16_t fx;
    uint8_t side, ground;
    uint8_t light;
    uint8_t stage;
    uint8_t nch;
    uint8_t depth;  // 1 thin/shallow, 2 normal, 3 thick/deep
    bool muddy;
} Snd;

static Snd *cat;
static int ncat;
static char *names;
static _Atomic bool cat_ready;

static uint64_t coef_key(const uint8_t *coefs) {
    uint64_t h = 0xcbf29ce484222325ull;
    for (int i = 0; i < 32; i++) h = (h ^ coefs[i]) * 0x100000001b3ull;
    return h ? h : 1;
}

static bool pre(const char *s, const char *p) { return !strncmp(s, p, strlen(p)); }

static void foot(const char *rest, Snd *s, bool foot_light) {
    size_t n = strlen(rest);
    s->light = pre(rest, "Toe") || strstr(rest, "Accent") || (foot_light && pre(rest, "Foot"));
    if (n && !strstr(rest, "Accent")) s->side = rest[n - 1] == 'L' ? SIDE_L : rest[n - 1] == 'R' ? SIDE_R : SIDE_BOTH;
}

static bool classify(const char *name, Snd *s) {
    s->side = SIDE_BOTH, s->ground = G_NONE, s->light = 0;
    s->muddy = false;
    s->depth = 2;
    const char *a = name;
    if (pre(name, "Mt_")) {  // Mt_<ground>_<who>_<action>
        const char *m = name + 3, *u = strchr(m, '_');
        if (!u) return false;
        s->ground = ground_of(m, (size_t)(u - m));
        s->muddy = pre(m, "GrassWithMud") || pre(m, "Mud") || pre(m, "SoilSoft");
        if (pre(m, "HeavySand_") || pre(m, "HeavySnow_")) s->depth = 3;
        if (pre(m, "SandShallow_") || pre(m, "SnowShallow_") || pre(m, "WoodThin_") || pre(m, "MetalLight_")) s->depth = 1;
        a = u + 1;
        // A brush against long grass can play even on top of a barefoot snow contact.
        if (pre(m, "GrassLong_") && !strcmp(a, "Pl_MoveFast_")) { s->fx = FX_GRASS; return true; }
        static const char *const pace[] = {"Pl_MoveSlow_", "Pl_MoveNormal_", "Pl_MoveFast_"};
        static const char *const hoof[] = {"HrsPl_MoveSlow_", "HrsPl_MoveNormal_", "HrsPl_MoveFast_"};
        for (int i = 0; i < 3; i++) {
            if (pre(a, pace[i])) {
                s->fx = FX_STEP_WALK + i;
                foot(a + strlen(pace[i]), s, false);
                return true;
            }
            if (pre(a, hoof[i])) {
                const char *r = a + strlen(hoof[i]);
                s->fx = FX_HOOF_WALK + i;
                s->side = pre(r, "Front") ? SIDE_FRONT : SIDE_REAR;
                s->light = !strstr(r, "Accent");
                return true;
            }
        }
        if (pre(a, "Pl_MoveNaked_")) { s->fx = FX_STEP_BARE; foot(a + 13, s, false); return true; }
        if (pre(a, "Pl_LandWeak")) { s->fx = FX_LAND_WEAK; return true; }
        if (pre(a, "Pl_LandMiddle")) { s->fx = FX_LAND; return true; }
        if (pre(a, "Pl_LandStrong")) { s->fx = FX_LAND_STRONG; return true; }
        if (pre(a, "Pl_Jump") || pre(a, "HrsPl_Jump") || pre(a, "Pl_SurfJump")) { s->fx = FX_JUMP; return true; }
        if (pre(a, "Pl_Climb")) {
            const char *u2 = strchr(a + 8, '_');
            s->fx = FX_CLIMB;
            if (u2) foot(u2 + 1, s, true);
            return true;
        }
        if (pre(a, "Pl_Drag") || pre(a, "HrsPl_Drag")) {
            s->fx = FX_SLIDE;
            if (pre(a, "Pl_DragShuffle_")) foot(a + 15, s, false);
            return true;
        }
        if (pre(a, "Pl_SurfLand")) { s->fx = FX_LAND_WEAK; return true; }
        if (pre(a, "Pl_Surf")) { s->fx = FX_SURF; return true; }
        if (pre(a, "HrsPl_Land")) { s->fx = FX_HORSE_LAND; return true; }
        if (pre(a, "Arrow_Hit")) { s->fx = FX_ARROW_HIT; return true; }
        return false;
    }
    static const struct { const char *p; uint16_t fx; uint8_t exact, ground, side; } rules[] = {
        // moving
        {"Water_Pl_Move", FX_WADE, 0, G_WATER, 0}, {"Water_Pl_Swim", FX_SWIM, 0, 0, 0},
        {"Water_In_Large", FX_SPLASH_IN, 0, 0, 0}, {"Water_In_MdlSize", FX_SPLASH_IN, 0, 0, 0},
        {"Water_Out_Large", FX_SPLASH_OUT, 0, 0, 0}, {"Water_Out_MdlSize", FX_SPLASH_OUT, 0, 0, 0},
        {"Pl_FrontRoll", FX_ROLL, 1}, {"Pl_Parashawl_Equip", FX_GLIDER_OPEN, 1},
        {"Pl_Parashawl_UnEquip", FX_GLIDER_CLOSE, 1}, {"Pl_Parashawl_FlapFast", FX_GLIDE, 1},
        {"Pl_FallFlap_Fast", FX_FALL, 1}, {"Pl_Bog_Down", FX_BOG, 1}, {"Pl_WaterTrackBogGround", FX_BOG, 1},
        {"Pl_IntoLava", FX_LAVA, 1}, {"Pl_HorseRideOnLand", FX_LAND_WEAK, 1}, {"GrassTrackLoop", FX_GRASS, 1},
        {"Pl_InWaterfallLoop", FX_WATERFALL, 1}, {"Pl_WaterFallUp", FX_WATERFALL, 1},
        {"Env_BrownNoise_Ascending", FX_UPDRAFT, 0}, {"Env_BrownNoise_DesertWind", FX_DESERT_WIND, 1},
        // fighting
        {"SE_SW_PULLOUT", FX_SWORD_DRAW, 1}, {"SE_SW_PUTIN", FX_SHEATHE, 1}, {"SE_NSword_SwingPlayer", FX_SWING, 0},
        {"EnemyHit_Critical", FX_CRIT, 1}, {"Pl_WeaponRaiseShock_Metal", FX_RECOIL, 1, G_METAL},
        {"Pl_WeaponRaiseShock_Wood", FX_RECOIL, 1, G_WOOD}, {"Pl_WeaponRaiseShock_Bone", FX_RECOIL, 1, G_BONE},
        {"Pl_Lumber", FX_LUMBER, 1, G_WOOD}, {"SE_SW_KAITENGIRI", FX_SPIN, 1}, {"Pl_SpinAttack", FX_SPIN, 1},
        {"NSword_Charge", FX_CHARGE, 0}, {"ElectricSword_Charge", FX_CHARGE, 1}, {"Weapon_Broken", FX_BREAK, 1},
        {"Pl_KagoShield_Broken", FX_DARUK_HIT, 1}, {"Pl_IceBreaking", FX_BREAK, 1}, {"IceBreak_PlayerHit", FX_BREAK, 1},
        {"SE_Weapon_Thrown", FX_THROW, 1}, {"Shield_Gard_Carriage", FX_SHIELD_UP, 1},
        {"Shield_Gard_UnCarriage", FX_SHIELD_DOWN, 1}, {"Guard_", FX_GUARD, 1, G_METAL},
        {"SE_Cmn_DamageNoDamage", FX_NO_DAMAGE, 1}, {"PlayerShockWave_", FX_SHOCKWAVE, 0},
        {"PlayerBeam_Beam", FX_SWORD_BEAM, 1}, {"GameROMPlayer_CatchBoomerang", FX_BOOMERANG, 1},
        {"SE_ENEMY_DEAD_BOMB", FX_ENEMY_POOF, 1},
        // the bow
        {"Bow_Release", FX_BOW_RELEASE, 0}, {"FireArrow_Shoot", FX_ARROW_ELEMENT, 1},
        {"IceArrow_Shoot", FX_ARROW_ELEMENT, 1}, {"ElectricArrow_Shoot", FX_ARROW_ELEMENT, 1},
        {"BombArrow_Shoot", FX_ARROW_ELEMENT, 1}, {"AncientArrow_Shoot", FX_ARROW_ELEMENT, 1},
        {"FireArrow_Charge_Complete", FX_ARROW_CHARGED, 1}, {"IceArrow_Charge_Complete", FX_ARROW_CHARGED, 1},
        {"ElectricArrow_Charge_Complete", FX_ARROW_CHARGED, 1}, {"BombArrow_Charge_Complete", FX_ARROW_CHARGED, 1},
        {"AncientArrow_Charge_Complete", FX_ARROW_CHARGED, 1}, {"BrightArrow_Charge_Complete", FX_ARROW_CHARGED, 1},
        {"FireArrow_Splash", FX_ARROW_FIRE, 0}, {"IceArrow_Splash", FX_ARROW_ICE, 0},
        {"ElectricArrow_Splash", FX_ARROW_SHOCK, 0}, {"AncientArrow_Splash", FX_ARROW_ANCIENT, 0},
        {"Arrow_Hit_DamageAdd", FX_ARROW_HIT, 0},
        // runes, the Sheikah Slate
        {"Bomb_appear", FX_BOMB_SPAWN, 1}, {"RemoteBomb", FX_BOMB_SPAWN, 1}, {"RemoteBomb_hold", FX_BOMB_HOLD, 1},
        {"RemoteBomb_Cancel", FX_BOMB_CANCEL, 1}, {"SE_BM_EXPLODE", FX_EXPLODE, 1},
        {"RemoteBomb_smallExplode", FX_EXPLODE, 1}, {"MagneCatch_Power", FX_MAGNE_ON, 1},
        {"SE_MagneCatch_Shot", FX_MAGNE_ON, 1}, {"SE_MagneCatch_Catch", FX_MAGNE_GRAB, 1},
        {"SE_MagneCatch_Hold", FX_MAGNE_HOLD, 1}, {"SE_MagneCatch_Moving", FX_MAGNE_HOLD, 1},
        {"SE_MagneCatch_Stop", FX_MAGNE_STOP, 1}, {"SE_MagneCatch_Disappear", FX_MAGNE_STOP, 1},
        {"Bitalock_Start_", FX_STASIS_START, 1}, {"Bitalock_Hit_", FX_STASIS_HIT, 1},
        {"BitaLock_Timer", FX_STASIS_TICK, 1}, {"Bitalock_End_", FX_STASIS_END, 1},
        {"Bitalock_Hitend_", FX_STASIS_END, 1}, {"Sys_Item_IceMaker_Making", FX_CRYONIS, 1},
        {"IceMakerBlock_TouchMaking", FX_CRYONIS, 1}, {"IceMakerBlock_Crush", FX_CRYONIS_BREAK, 1},
        {"Sys_Item_SheikSensor", FX_SENSOR, 1}, {"SheikerStoneOpen_", FX_SLATE, 0},
        {"Event_Pl_SheikPadTakeout", FX_SLATE, 1}, {"Sys_Camera_Shutter", FX_CAMERA, 1},
        // the Champions
        {"Pl_Kago_Lightning", FX_URBOSA, 0}, {"Pl_Kago_Uruboza", FX_URBOSA, 0},
        {"Pl_Kago_Wind", FX_REVALI, 0}, {"Pl_KagoHeel", FX_MIPHA, 0},
        {"Pl_Kago_Ready", FX_CHAMPION_READY, 0},
        {"Sys_DivineProtection_Charged", FX_CHAMPION_READY, 1},
        // the world
        {"SE_WeatherThunder", FX_THUNDER, 1}, {"SE_BLasBos_ThunderFallNear", FX_LIGHTNING_NEAR, 1},
        {"SE_BLasBos_ThunderFallFar", FX_LIGHTNING_FAR, 1}, {"guardian_beamsightsearch", FX_GUARDIAN_SEARCH, 1},
        {"guardian_beamsightlocking", FX_GUARDIAN_LOCKING, 1}, {"guardian_beamsightlocked", FX_GUARDIAN_LOCKED, 1},
        {"SE_Guardian_Charge", FX_GUARDIAN_CHARGE, 1}, {"SE_Guardian_Beam", FX_GUARDIAN_BEAM, 1},
        {"SE_Guardian_BeamBomb", FX_GUARDIAN_BLAST, 1}, {"ElectricShock", FX_SHOCK, 1},
        {"Player_ElectricStart", FX_SHOCK, 1}, {"SE_Fire_IGNITION", FX_IGNITE, 1}, {"Chemical_Flint", FX_IGNITE, 1},
        {"Frozen_Start", FX_FROZEN, 1}, {"Player_FrozenStart", FX_FROZEN, 1}, {"Frozen_End", FX_THAW, 1},
        {"TboxFieldWood_Open", FX_CHEST_OPEN, 1}, {"TboxFieldMetal_Open", FX_CHEST_OPEN, 1},
        {"TboxFieldStone_Open", FX_CHEST_OPEN, 1}, {"TboxDungeonStone_Open", FX_CHEST_OPEN, 1},
        {"TboxFieldWood_Kicked", FX_CHEST_KICK, 1}, {"TboxFieldMetal_Kicked", FX_CHEST_KICK, 1},
        {"TboxFieldStone_Kicked", FX_CHEST_KICK, 1}, {"TboxDungeonStone_Kicked", FX_CHEST_KICK, 1},
        {"Pot_BreakNew", FX_SMASH, 1}, {"KorokPot_Break", FX_SMASH, 1}, {"Barrel_Wood_Crush", FX_SMASH, 1},
        {"WoodBoxSmall_Break", FX_SMASH, 1}, {"Obj_BreakBoxIron_Break", FX_SMASH, 1},
        {"BreakableRock_Break", FX_SMASH, 1}, {"SE_Cookset_Start", FX_COOK_START, 1}, {"SE_Pot_Jump", FX_COOK_HOP, 1},
        {"SE_Cooking", FX_COOKING, 0}, {"FindKorog_Solve", FX_KOROK, 1}, {"Obj_Plant_Korok_Appear", FX_KOROK, 1},
        {"Sys_KorogNut_Up", FX_KOROK_SEED, 1}, {"Pl_Get", FX_ITEM_GET, 1}, {"Pl_Eating_", FX_EAT, 0},
        {"Pl_EatEffect_", FX_EAT, 1}, {"Pl_Drink", FX_DRINK, 0}, {"Pl_Swallow", FX_DRINK, 1},
        {"Fairy_Resurrection", FX_FAIRY, 0}, {"Fairy_Flying01_Resurrection", FX_FAIRY, 1},
        {"SE_S_HP_GAUGE_UP", FX_HEART_UP, 1}, {"Sys_HeartAlert_", FX_HEART, 0},
        {"Sys_Challenge_Complete", FX_CHALLENGE, 1}, {"SE_S_RUPEE_COUNT_UP", FX_RUPEES, 1},
        {"SE_S_RUPEE_COUNT_DOWN", FX_RUPEES, 1}, {"Horse_Move_Soothe", FX_HORSE_SOOTHE, 1},
        {"Sys_HorseSoothe", FX_HORSE_SOOTHE, 1}, {"Pl_HorseWhipHard", FX_SPUR, 1}, {"Horse_SpursWeak", FX_SPUR, 1},
        {"Pl_HorseSpurs", FX_SPUR, 1}, {"Pl_HorseWldSpurs", FX_SPUR, 1}, {"Horse_Vo_Cry_Excited", FX_NEIGH, 1},
        {"Horse_Vo_Cry_Light", FX_NEIGH, 0}, {"Player_CallHorseFingerWhistle", FX_WHISTLE, 0},
        // menus
        {"Sys_Pouch_CursolMove_", FX_UI_CURSOR, 1}, {"SYS_CursorMove_Sub", FX_UI_CURSOR, 1},
        {"Sys_SlideSelect", FX_UI_CURSOR, 1}, {"Sys_Cmn_Decide_", FX_UI_DECIDE, 1}, {"SYS_Decide_TV_S", FX_UI_DECIDE, 1},
        {"Sys_ShortCut_EquipDecide", FX_UI_DECIDE, 1}, {"Sys_PauseMenu_RotateDecide", FX_UI_DECIDE, 1},
        {"Sys_SoftwareKeyboard_Decide", FX_UI_DECIDE, 1}, {"Sys_Do_Start", FX_UI_DECIDE, 1},
        {"Sys_Cmn_Cancel_", FX_UI_CANCEL, 1}, {"Sys_PauseMenu_PageSlide", FX_UI_PAGE, 1},
        {"SYS_PauseMenu_ZLZR", FX_UI_PAGE, 1}, {"Sys_AppHome_PageSlide", FX_UI_PAGE, 1},
        {"SYS_AppHome_Slide", FX_UI_PAGE, 1}, {"SYS_Equip_slide", FX_UI_PAGE, 1}, {"Sys_Window_Open_", FX_UI_OPEN, 1},
        {"Sys_Wind_Open_", FX_UI_OPEN, 1}, {"Sys_Item_SubWindowOpen", FX_UI_OPEN, 1},
        {"Sys_EquipShortCut_Open", FX_UI_OPEN, 1}, {"Sys_Pouch_OpenSubWindow_", FX_UI_OPEN, 1},
        {"Sys_Item_HelpWindowOpen", FX_UI_OPEN, 1}, {"Sys_Wind_Close_", FX_UI_CLOSE, 1},
        {"Sys_Do_Invalid", FX_UI_INVALID, 1}, {"Sys_MainScreen_Lockon", FX_UI_LOCKON, 1},
        {"Sys_Talk_Next", FX_UI_TALK, 1}, {"Sys_Talk_End", FX_UI_TALK, 1}, {"Map_Stamp", FX_UI_STAMP, 1},
        {"SE_SYS_MapMarker", FX_UI_STAMP, 1}, {"Sys_EquipShortCut_Change", FX_UI_EQUIP, 1},
        {"Sys_PauseMenu_ChangeEquip", FX_UI_EQUIP, 1}, {"Sys_PauseMenu_UnEquip", FX_UI_EQUIP, 1},
        {"Pl_Item_Equip", FX_UI_EQUIP, 1}, {"Pl_Item_UnEquip", FX_UI_EQUIP, 1}, {"Sys_SlideSwitch_On", FX_UI_SWITCH, 1},
        {"Sys_SlideSwitch_Off", FX_UI_SWITCH, 1}, {"Sys_Discard", FX_UI_DISCARD, 1},
        // the weather & slow motion
        {"EV_LightRain", FX_RAIN_LIGHT, 1}, {"Env_BlueskyRain", FX_RAIN_LIGHT, 1}, {"EV_HeavyRain", FX_RAIN_HEAVY, 1},
        {"SE_Scene_SlowLoop", FX_SLOWMO, 1},
    };
    for (size_t i = 0; i < sizeof rules / sizeof *rules; i++)
        if (rules[i].exact ? !strcmp(a, rules[i].p) : pre(a, rules[i].p)) {
            s->fx = rules[i].fx;
            if (rules[i].ground) s->ground = rules[i].ground;
            if (s->fx == FX_WADE)
                s->depth = pre(a, "Water_Pl_MoveDeep") ? 3 : pre(a, "Water_Pl_MoveMdlDepth") ? 2 : 1;
            if (s->fx == FX_SWIM) s->light = pre(a, "Water_Pl_SwimKick");
            return true;
        }
    return false;
}

typedef struct { Snd *v; int n, cap; char *names; size_t nn, ncap; } Build;

static void note_wave(Build *b, const char *full, const uint8_t *fwav, size_t wsize) {
    char name[96];
    size_t len = strlen(full);
    if (len >= sizeof name) return;
    memcpy(name, full, len + 1);
    uint8_t stage = 0;
    while (len && name[len - 1] >= '0' && name[len - 1] <= '9') stage = (uint8_t)(name[--len] - '0'), name[len] = 0;
    Snd s;
    memset(&s, 0, sizeof s);
    s.stage = stage;
    if (!strcmp(name, "Bow_Draw")) s.fx = FX_BOW_DRAW, s.side = SIDE_R;
    else if (!classify(name, &s)) return;
    if (s.fx == FX_SHOCKWAVE) s.stage = strstr(name, "_XL") ? 3 : strstr(name, "_M") ? 2 : 1;
    if (wsize < 0x2C || memcmp(fwav, "FWAV\xFF\xFE", 6)) return;
    uint16_t nsec = rd16(fwav + 0x10);
    if ((uint64_t)0x14 + (uint64_t)nsec * 12 > wsize) return;
    uint32_t info_off = 0, info_sz = 0;
    for (uint16_t i = 0; i < nsec; i++) {
        const uint8_t *ref = fwav + 0x14 + i * 12;
        uint32_t off = rd32(ref + 4), sz = rd32(ref + 8);
        if ((uint64_t)off + sz > wsize) return;
        if (rd16(ref) == 0x7000) info_off = off, info_sz = sz;
    }
    if (!info_off || info_sz < 0x24) return;
    const uint8_t *info = fwav + info_off;
    if (memcmp(info, "INFO", 4) || info[8] != 2) return;
    uint32_t rate = rd32(info + 0x0C), nsamp = rd32(info + 0x14), nch = rd32(info + 0x1C);
    if (!rate || !nsamp || !nch || nch > 16 || 0x20 + (uint64_t)nch * 8 > info_sz) return;
    int32_t ch_rel = rd32i(info + 0x1C + 4 + 4);
    if (ch_rel < 0 || 0x1C + (size_t)ch_rel + 16 > info_sz) return;
    const uint8_t *ci = info + 0x1C + ch_rel;
    int32_t a_rel = rd32i(ci + 12);
    if (a_rel <= 0 || 0x1C + (size_t)ch_rel + (size_t)a_rel + 32 > info_sz) return;
    s.key = coef_key(ci + a_rel);
    s.nsamp = nsamp, s.rate = rate, s.nch = (uint8_t)nch;
    if (b->n == b->cap) {
        int cap = b->cap ? b->cap * 2 : 1024;
        Snd *v = realloc(b->v, sizeof *v * (size_t)cap);
        if (!v) return;
        b->v = v, b->cap = cap;
    }
    if (b->nn + strlen(full) + 1 > b->ncap) {
        size_t cap = b->ncap ? b->ncap * 2 : 65536;
        char *p = realloc(b->names, cap);
        if (!p) return;
        b->names = p, b->ncap = cap;
    }
    memcpy(b->names + b->nn, full, strlen(full) + 1);
    s.name = (uint32_t)b->nn;
    b->nn += strlen(full) + 1;
    b->v[b->n++] = s;
}

static void note_bars(Build *b, const uint8_t *d, size_t size) {
    if (size < 16 || memcmp(d, "BARS", 4) || memcmp(d + 8, "\xFF\xFE", 2)) return;
    uint32_t cnt = rd32(d + 12);
    if (16 + (uint64_t)cnt * 12 > size) return;
    for (uint32_t i = 0; i < cnt; i++) {
        uint32_t at = rd32(d + 16 + cnt * 4 + i * 8), wave = rd32(d + 20 + cnt * 4 + i * 8);
        if ((uint64_t)at + 0x1C > size || memcmp(d + at, "AMTA\xFF\xFE", 6) || wave >= size) continue;
        uint32_t strg = rd32(d + at + 0x18);
        if ((uint64_t)at + strg + 8 > size || memcmp(d + at + strg, "STRG", 4)) continue;
        size_t name = (size_t)at + strg + 8;
        if (!memchr(d + name, 0, size - name)) continue;
        note_wave(b, (const char *)d + name, d + wave, size - wave);
    }
}

static int snd_cmp(const void *x, const void *y) {
    const Snd *a = x, *b = y;
    return a->key != b->key ? (a->key < b->key ? -1 : 1) : a->nsamp != b->nsamp ? (a->nsamp < b->nsamp ? -1 : 1) : 0;
}

static bool wanted_file(const char *f) {
    static const char *const prefixes[] = {
        "M_Mt_", "Weapon_Shield", "GuardianBeam", "TBox_", "Weapon_Sword_035", "Weapon_Spear_035", "Weapon_Lsword_035",
    };
    static const char *const files[] = {
        "M_SceneStatic.bars", "M_UI.bars", "MainFieldEnv.bars", "ReactionHit.bars", "Item_CookSet.bars", "Pot.bars",
        "KorokPot.bars", "Barrel.bars", "Obj_BreakBoxIron.bars", "Obj_ThunderRock.bars", "PlayerBeam.bars",
        "Horse.bars", "Obj_Plant_Korok_A_01.bars",
    };
    size_t n = strlen(f);
    if (n < 6 || strcmp(f + n - 5, ".bars")) return false;
    for (size_t i = 0; i < sizeof prefixes / sizeof *prefixes; i++) if (pre(f, prefixes[i])) return true;
    for (size_t i = 0; i < sizeof files / sizeof *files; i++) if (!strcmp(f, files[i])) return true;
    return false;
}

#ifdef SW_RUNTIME
typedef struct {
    Build *b;
    const char *dir;
    int files;
} GfDirCtx;

static bool load_bars_gf(void *ctx, const char *name, bool is_dir, uint64_t size) {
    (void)size;
    GfDirCtx *c = ctx;
    if (is_dir || !wanted_file(name)) return true;
    char file[1400];
    snprintf(file, sizeof file, "%s/%s", c->dir, name);
    size_t n = 0;
    uint8_t *d = gf_load(file, 64u << 20, &n);
    if (d) note_bars(c->b, d, n), c->files++;
    free(d);
    return true;
}

static int note_pack_gf(Build *b, const char *path) {
    GfFile *f = gf_open(path);
    if (!f) return 0;
    int found = 0;
    uint8_t head[0x20];
    uint32_t doff = 0;
    if (gf_pread(f, head, sizeof head, 0) == (int64_t)sizeof head && !memcmp(head, "SARC", 4) &&
        (doff = rd32(head + 0xC)) <= (16u << 20) && doff >= 0x20) {
        uint8_t *tab = malloc(doff);
        if (tab && gf_pread(f, tab, doff, 0) == (int64_t)doff) {
            uint32_t cnt = rd16(tab + 0x1A);
            size_t names_at = 0x20 + (size_t)cnt * 16 + 8;
            for (uint32_t i = 0; i < cnt && names_at <= doff; i++) {
                uint32_t attr = rd32(tab + 0x20 + i * 16 + 4), s = rd32(tab + 0x20 + i * 16 + 8), e = rd32(tab + 0x20 + i * 16 + 12);
                size_t at = names_at + (size_t)(attr & 0xFFFFFF) * 4;
                if (!(attr >> 24) || at >= doff || e <= s || !memchr(tab + at, 0, doff - at)) continue;
                const char *nm = (const char *)tab + at;
                size_t nl = strlen(nm);
                if (nl < 5 || strcmp(nm + nl - 5, ".bars") || strncmp(nm, "Sound/Resource/", 15)) continue;
                size_t sz = e - s;
                uint8_t *d = sz < (64u << 20) ? malloc(sz) : NULL;
                if (d && gf_pread(f, d, sz, (uint64_t)doff + s) == (int64_t)sz) note_bars(b, d, sz), found++;
                free(d);
            }
        }
        free(tab);
    }
    gf_close(f);
    return found;
}
#else
static uint8_t *read_range(FILE *f, long at, size_t n) {
    uint8_t *d = n && n < (64u << 20) ? malloc(n) : NULL;
    if (d && (fseek(f, at, SEEK_SET) || fread(d, 1, n, f) != n)) free(d), d = NULL;
    return d;
}

static int note_pack_stdio(Build *b, const char *path) {
    FILE *f = fopen(path, "rb");
    if (!f) return 0;
    int found = 0;
    uint8_t head[0x20];
    uint32_t doff = 0;
    if (fread(head, 1, sizeof head, f) == sizeof head && !memcmp(head, "SARC", 4) && (doff = rd32(head + 0xC)) <= (16u << 20)) {
        uint8_t *tab = read_range(f, 0, doff);
        uint32_t cnt = tab && doff >= 0x20 ? rd16(tab + 0x1A) : 0;
        size_t names_at = 0x20 + (size_t)cnt * 16 + 8;
        for (uint32_t i = 0; i < cnt && names_at <= doff; i++) {
            uint32_t attr = rd32(tab + 0x20 + i * 16 + 4), s = rd32(tab + 0x20 + i * 16 + 8), e = rd32(tab + 0x20 + i * 16 + 12);
            size_t at = names_at + (size_t)(attr & 0xFFFFFF) * 4;
            if (!(attr >> 24) || at >= doff || e <= s || !memchr(tab + at, 0, doff - at)) continue;
            const char *nm = (const char *)tab + at;
            size_t nl = strlen(nm);
            if (nl < 5 || strcmp(nm + nl - 5, ".bars") || strncmp(nm, "Sound/Resource/", 15)) continue;
            uint8_t *d = read_range(f, (long)doff + (long)s, e - s);
            if (d) note_bars(b, d, e - s), found++;
            free(d);
        }
        free(tab);
    }
    fclose(f);
    return found;
}
#endif

static void *load_thread(void *arg) {
    char *dir = arg, path[1200];
    Build b = {0};
    int files = 0;
    snprintf(path, sizeof path, "%s/Sound/Resource", dir);
#ifdef SW_RUNTIME
    GfDirCtx ctx = {&b, path, 0};
    gf_list(path, load_bars_gf, &ctx);
    files += ctx.files;
    static const char *const packs[] = {"Pack/TitleBG.pack", "Pack/Bootup.pack"};
    for (size_t i = 0; i < sizeof packs / sizeof *packs; i++) {
        snprintf(path, sizeof path, "%s/%s", dir, packs[i]);
        files += note_pack_gf(&b, path);
    }
    // Pre-decode DualSense speaker Category A/B clips & register their ADPCM coefs on the same loader thread
    dualsense_speaker_load_clips(dir);
#else
    DIR *dd = opendir(path);
    struct dirent *e;
    while (dd && (e = readdir(dd))) {
        if (!wanted_file(e->d_name)) continue;
        char file[1400];
        snprintf(file, sizeof file, "%s/%s", path, e->d_name);
        FILE *f = fopen(file, "rb");
        if (!f) continue;
        long n = !fseek(f, 0, SEEK_END) ? ftell(f) : -1;
        uint8_t *d = n > 0 ? read_range(f, 0, (size_t)n) : NULL;
        if (d) note_bars(&b, d, (size_t)n), files++;
        free(d);
        fclose(f);
    }
    if (dd) closedir(dd);
    static const char *const packs[] = {"Pack/TitleBG.pack", "Pack/Bootup.pack"};
    for (size_t i = 0; i < sizeof packs / sizeof *packs; i++) {
        snprintf(path, sizeof path, "%s/%s", dir, packs[i]);
        files += note_pack_stdio(&b, path);
    }
#endif
    free(dir);
    if (!b.n) {
        LOG("[dualsense] haptic effects: no sounds found in RomFS: ambient effects off\n");
        free(b.v), free(b.names);
        return NULL;
    }
    qsort(b.v, (size_t)b.n, sizeof *b.v, snd_cmp);
    int out = 0, clash = 0, shared_ground = 0;
    for (int i = 0; i < b.n; i++) {
        if (out && b.v[out - 1].key == b.v[i].key && b.v[out - 1].nsamp == b.v[i].nsamp) {
            Snd *p = &b.v[out - 1];
            // Normal and light metal reuse some recordings. Don't let sort order choose their decay.
            if (p->depth != b.v[i].depth) p->depth = 2;
            if (p->fx != FX_COUNT && (p->fx != b.v[i].fx || p->side != b.v[i].side)) p->fx = FX_COUNT, clash++;
            else if (p->ground && p->ground != b.v[i].ground) {
                // Some shield-surf landings have identical audio on soil and carpet.
                p->ground = G_NONE;
                p->depth = 2;
                p->muddy = false;
                shared_ground++;
            }
            continue;
        }
        b.v[out++] = b.v[i];
    }
    cat = b.v, ncat = out, names = b.names;
    atomic_store_explicit(&cat_ready, true, memory_order_release);
    int kinds[FX_COUNT] = {0}, nk = 0;
    for (int i = 0; i < out; i++) if (cat[i].fx < FX_COUNT && !kinds[cat[i].fx]++) nk++;
    LOG("[dualsense] haptic effects: %d sounds known from %d archives, %d kinds of effect%s\n", out, files, nk,
        clash ? " (a few ambiguous, left out)" : "");
    if (shared_ground && fx_log()) LOG("[dualsense] neutral material for %d shared sound keys\n", shared_ground);
    return NULL;
}

void dualsense_fx_load(const char *romfs_dir) {
    static bool started;
    if (started || !romfs_dir) return;
    started = true;
    char *dir = strdup(romfs_dir);
    pthread_t t;
    if (dir && pthread_create(&t, NULL, load_thread, dir) == 0) pthread_detach(t);
    else free(dir);
}

static const Snd *lookup(const uint8_t *coefs, uint32_t nsamp) {
    uint64_t k = coef_key(coefs);
    int lo = 0, hi = ncat;
    while (lo < hi) {
        int mid = (lo + hi) / 2;
        if (cat[mid].key < k) lo = mid + 1;
        else hi = mid;
    }
    const Snd *only = NULL;
    int same = 0;
    for (int i = lo; i < ncat && cat[i].key == k; i++) {
        if (cat[i].fx == FX_COUNT) continue;
        if (cat[i].nsamp == nsamp) return &cat[i];
        only = &cat[i], same++;
    }
    return same == 1 ? only : NULL;
}

// ------------------------------------------------------------------ the effects playing
typedef struct {
    _Atomic int state;  // 0 free, 1 being made, 2 made (to start), 3 playing
    unsigned epoch;
    int len;
    double pos;
    _Atomic uint64_t wave;
    _Atomic(const Snd *) snd;
    _Atomic float to_l, to_r;
    float gl, gr;
    float buf[2][FX_MAX];
} Slot;
static Slot slots[FX_SLOTS];
static _Atomic uint64_t sus_seen[SUS_COUNT];
static _Atomic float sus_to_l[SUS_COUNT], sus_to_r[SUS_COUNT];
static _Atomic bool fx_on;          // DualSense session active (triggers/lightbar/speaker/events)
static _Atomic bool fx_haptics_on;  // Sound-driven VCM synthesis enabled (dualsense_ambient_haptics)
static _Atomic int fx_scene = DS_PAUSED;
static _Atomic bool fx_crouched;
static _Atomic unsigned fx_epoch;
static _Atomic uint64_t last_bow_recoil_ns;
static _Atomic uint64_t last_exhausted_ns;
static _Atomic uint64_t last_thunder;
static _Atomic uint64_t last_flash_ns;
static _Atomic uint64_t g_last_step_ns;

void dualsense_fx_note_step(uint64_t now_ns) {
    atomic_store_explicit(&g_last_step_ns, now_ns, memory_order_relaxed);
}

uint64_t dualsense_fx_last_step_ns(void) {
    return atomic_load_explicit(&g_last_step_ns, memory_order_relaxed);
}

void dualsense_fx_enable(bool on, bool hd) {
    fx_on = on;
    if (atomic_exchange(&fx_haptics_on, on && hd && g_settings.dualsense_ambient_haptics) && !fx_haptics_on)
        atomic_fetch_add(&fx_epoch, 1);
}

static bool cutscene_mini_event_fx(uint8_t fx) {
    switch (fx) {
    case FX_CHEST_OPEN: case FX_CHEST_KICK:
    case FX_COOK_START: case FX_COOK_HOP: case FX_COOKING:
    case FX_KOROK: case FX_KOROK_SEED:
    case FX_ITEM_GET: case FX_FAIRY: case FX_MIPHA:
    case FX_HEART_UP: case FX_CHALLENGE:
        return true;
    default:
        return false;
    }
}

void dualsense_fx_set_scene(DsWeather scene) {
    DsWeather prev = atomic_exchange(&fx_scene, scene);
    bool entering_paused = (prev != DS_PAUSED && scene == DS_PAUSED);
    bool entering_cutscene = (prev != DS_PAUSED && prev != DS_CUTSCENE && scene == DS_CUTSCENE);
    if (entering_paused || entering_cutscene) {
        atomic_fetch_add(&fx_epoch, 1);
        for (int i = 0; i < SUS_COUNT; i++) sus_seen[i] = 0;
        g_last_step_ns = 0;
        last_thunder = 0;
        last_flash_ns = 0;
    }
}

void dualsense_set_crouch(bool crouched) {
    atomic_store_explicit(&fx_crouched, crouched, memory_order_relaxed);
}

static bool sustain_live(int slot, uint64_t now) {
    return within_ns(now, atomic_load_explicit(&sus_seen[slot], memory_order_relaxed), 120000000ull);
}

DsWeather dualsense_fx_weather(uint64_t now) {
    DsWeather w = atomic_load_explicit(&fx_scene, memory_order_relaxed);
    if (w != DS_UNKNOWN_WEATHER) return w;
    if (sustain_live(SUS_RAIN_HEAVY, now)) return DS_HEAVY_RAIN;
    return sustain_live(SUS_RAIN_LIGHT, now) ? DS_RAIN : DS_CLEAR;
}

// Use the same slowly varying envelope for both grips, the speaker and the light bar.
float ds_snow_gust(DsWeather weather, uint64_t now) {
    if (weather != DS_SNOW && weather != DS_HEAVY_SNOW) return 0;
    float p = (float)((now % 60000000000ull) * (TAU / 60000000000.0));
    float gust = .55f * sinf(9 * p) + .25f * sinf(17 * p) + .20f * sinf(4 * p);
    return weather == DS_SNOW ? .45f * fmaxf(0, gust) : .55f + .45f * gust;
}

bool dualsense_fx_slowmo_active(void) {
    uint64_t seen = atomic_load_explicit(&sus_seen[SUS_SLOWMO], memory_order_relaxed);
    return fx_scene != DS_PAUSED && fx_scene != DS_CUTSCENE && within_ns(plat_now_ns(), seen, 350000000ull);
}

// ---- where a sound is, from the game's own mix
#define MIX_GROUPED 13
#define MIX_GROUPED_SIZE 0x150
#define MIX_REF .12f
#define MIX_REF_LOOP .012f

typedef struct { float l, r; } Mix;

static Mix mix_read(const uint8_t *p) {
    float v[6];
    for (int k = 0; k < 6; k++) {
        float a, b;
        memcpy(&a, p + 0x84 + 4 * k, 4), memcpy(&b, p + 0xE4 + 4 * k, 4);
        a = fabsf(a), b = fabsf(b);
        v[k] = a > b ? a : b;
        if (!(v[k] < 4)) v[k] = 0;
    }
    return (Mix){v[0] + .7f * v[2] + v[4], v[1] + .7f * v[2] + v[5]};
}

static float mix_level(Mix m, int nch, float ref) {
    float g = (nch > 1 ? 1.41f * fmaxf(m.l, m.r) : hypotf(m.l, m.r)) / ref;
    if (g < .03f) return 0;
    return powf(g > 1.2f ? 1.2f : g, .6f);
}

static void mix_sides(Mix m, int nch, float *gl, float *gr) {
    float sum = m.l + m.r;
    if (nch > 1 || sum < 1e-6f) {
        *gl = *gr = 1;
        return;
    }
    float a = m.r / sum * 1.5707963f, l = 1.41421356f * cosf(a), r = 1.41421356f * sinf(a);
    *gl = l > 1 ? 1 : l < .25f ? .25f : l, *gr = r > 1 ? 1 : r < .25f ? .25f : r;
}

static Slot *slot_take(void) {
    for (int i = 0; i < FX_SLOTS; i++) {
        int f = 0;
        if (atomic_compare_exchange_strong(&slots[i].state, &f, 1)) {
            Slot *s = &slots[i];
            s->epoch = atomic_load_explicit(&fx_epoch, memory_order_relaxed);
            memset(s->buf, 0, sizeof s->buf);
            atomic_store_explicit(&s->wave, 0, memory_order_relaxed);
            atomic_store_explicit(&s->snd, NULL, memory_order_relaxed);
            atomic_store_explicit(&s->to_l, 1.0f, memory_order_relaxed);
            atomic_store_explicit(&s->to_r, 1.0f, memory_order_relaxed);
            s->gl = s->gr = 1;
            return s;
        }
    }
    return NULL;
}

static void side_gains(uint8_t side, int nth, float *gl, float *gr) {
    if (side == SIDE_ALT) side = nth & 1 ? SIDE_R : SIDE_L;
    switch (side) {
    case SIDE_L: *gl = 1, *gr = .4f; break;
    case SIDE_R: *gl = .4f, *gr = 1; break;
    case SIDE_FRONT: *gl = .6f, *gr = 1; break;
    case SIDE_REAR: *gl = 1, *gr = .6f; break;
    default: *gl = *gr = 1; break;
    }
}

static int decode(const uint8_t *data, uint64_t size, const int16_t *coefs, const int16_t *ctx, uint32_t start,
                  int n, int16_t *pcm) {
    uint32_t frame = start / 14;
    int16_t h0 = ctx && !frame ? ctx[1] : 0, h1 = ctx && !frame ? ctx[2] : 0;
    int got = 0;
    for (uint32_t s = frame * 14; got < n; s++) {
        uint32_t fr = s / 14, k = s % 14;
        if ((uint64_t)fr * 8 + 8 > size) break;
        uint8_t ps = data[fr * 8];
        int scale = ps & 15, ci = (ps >> 4) & 7;
        uint8_t b = data[fr * 8 + 1 + k / 2];
        int nib = (k & 1) ? (int8_t)(b << 4) >> 4 : (int8_t)b >> 4;
        int64_t pred = (int64_t)coefs[ci * 2] * h0 + (int64_t)coefs[ci * 2 + 1] * h1;
        int64_t v = (((int64_t)nib * ((int64_t)2048 << scale)) + pred + 1024) >> 11;
        int16_t x = v > 32767 ? 32767 : v < -32768 ? -32768 : (int16_t)v;
        h1 = h0, h0 = x;
        if (s >= start) pcm[got++] = x;
    }
    return got;
}

static pthread_mutex_t make_lock = PTHREAD_MUTEX_INITIALIZER;
static int16_t pcm_buf[48000 * 3];
static float env_buf[FX_MAX], act_buf[FX_MAX];
static uint32_t mk_rnd = 0x9e3779b9u;

static float mrand(void) {
    mk_rnd = mk_rnd * 1664525u + 1013904223u;
    return (float)(mk_rnd >> 8) * (1.0f / 16777216.0f);
}

static int analyse(const int16_t *pcm, int n, uint32_t rate, float rel) {
    float ea = expf(-1000.0f / (rel * (float)rate)), aa = expf(-1000.0f / (20.0f * (float)rate));
    float hk = 1 - expf(-(float)TAU * 800.0f / (float)rate);
    float env = 0, act = 0, lp = 0, epk = 0, apk = 0;
    double step = (double)FX_RATE / rate, acc = 0;
    int o = 0;
    for (int i = 0; i < n && o < FX_MAX; i++) {
        float x = pcm[i] * (1.0f / 32768), ax = fabsf(x);
        env = ax > env ? ax : env * ea;
        lp += (x - lp) * hk;
        float h = fabsf(x - lp);
        act = h > act ? h : act * aa;
        acc += step;
        while (acc >= 1 && o < FX_MAX) {
            acc -= 1;
            env_buf[o] = env, act_buf[o] = act;
            epk = fmaxf(epk, env), apk = fmaxf(apk, act);
            o++;
        }
    }
    for (int i = 0; i < o; i++) {
        env_buf[i] = epk > 1e-5f ? env_buf[i] / epk : 0;
        act_buf[i] = apk > 1e-5f ? act_buf[i] / apk : 0;
    }
    return o;
}

static void grain(Slot *s, int at, float amp, float gl, float gr, const Timbre *t) {
    float f = t->grain_lo + (t->grain_hi - t->grain_lo) * mrand();
    int len = (int)(t->grain_ms * FX_RATE / 1000);
    if (len < 3) len = 3;
    if (at + len > FX_MAX) len = FX_MAX - at;
    float wl = gl * (.7f + .6f * mrand()), wr = gr * (.7f + .6f * mrand());
    for (int k = 0; k < len; k++) {
        float w = .5f - .5f * cosf((float)TAU * k / len), v = amp * w * sinf((float)TAU * f * k / FX_RATE);
        s->buf[0][at + k] += v * wl, s->buf[1][at + k] += v * wr;
    }
}

static int impact(Slot *s, int at, float amp, float gl, float gr, const Timbre *t, float body_hz, float body_ms,
                  bool light, const float *act, int nact, float grain_mul) {
    float bamp = t->body_amp * (light ? .78f : 1), camp = t->click_amp * (light ? 1.05f : 1);
    int nb = body_ms > 0 && bamp > 0 ? (int)(body_ms * 6 * FX_RATE / 1000) : 0, n = nb;
    for (int m = 0; m < 3; m++) {
        int nm = t->mode_amp[m] > 0 ? (int)(t->mode_ms[m] * 6 * FX_RATE / 1000) : 0;
        if (nm > n) n = nm;
    }
    if (camp > 0 && n < FX_RATE / 200) n = FX_RATE / 200;
    if (at + n > FX_MAX) n = FX_MAX - at;
    float ph = 0, rise = t->rise_ms > 0 ? t->rise_ms : 1;
    for (int i = 0; i < n; i++) {
        float tt = (float)i / FX_RATE, ms = tt * 1000, v = 0;
        if (i < nb) {
            float decay = expf(-ms / body_ms);
            ph += (float)TAU * body_hz * (1 - t->drop * (1 - decay)) / FX_RATE;
            v += bamp * (1 - expf(-ms / rise)) * decay * sinf(ph);
        }
        for (int m = 0; m < 3; m++)
            if (t->mode_amp[m] > 0) v += t->mode_amp[m] * expf(-ms / t->mode_ms[m]) * sinf((float)TAU * t->mode_hz[m] * tt);
        if (camp > 0 && ms < 4) v += camp * expf(-ms / 1.2f) * sinf((float)TAU * t->click_hz * tt);
        s->buf[0][at + i] += amp * gl * v, s->buf[1][at + i] += amp * gr * v;
    }
    int end = at + n;
    if (t->grain_rate > 0 && t->grain_amp > 0) {
        int glen = t->grain_len > 0 ? (int)(t->grain_len * FX_RATE / 1000) : nact;
        float gamp = t->grain_amp * (light ? .8f : 1);
        for (int i = 0; i < glen && at + i < FX_MAX - 4; i++) {
            float fade = t->grain_len > 0 ? expf(-2.5f * i / glen) : 1;
            float a = act && i < nact ? .3f + .7f * act[i] : 1;
            if (mrand() < t->grain_rate * grain_mul * fade * a / FX_RATE) {
                grain(s, at + i, amp * gamp * fade * a * (.5f + .5f * mrand()), gl, gr, t);
                end = end > at + i + 12 ? end : at + i + 12;
            }
        }
    }
    return end < FX_MAX ? end : FX_MAX;
}

static int onsets(int o, int *at, float *pk, int max) {
    int n = 0, last = -FX_RATE, gap = FX_RATE * 60 / 1000;
    bool armed = true;
    for (int i = 0; i < o && n < max; i++) {
        float e = env_buf[i];
        if (armed && e > .5f && i - last >= gap) {
            float p = e;
            for (int k = i; k < o && k < i + FX_RATE / 40; k++) p = fmaxf(p, env_buf[k]);
            at[n] = i, pk[n] = p, n++;
            last = i, armed = false;
        }
        if (!armed && e < .3f) armed = true;
    }
    return n;
}

static bool is_step(const Snd *s) { return s->fx >= FX_STEP_WALK && s->fx <= FX_STEP_BARE; }
static bool is_landing(const Snd *s) { return s->fx >= FX_LAND_WEAK && s->fx <= FX_LAND_STRONG; }

static uint8_t effect_side(const Recipe *rc, const Snd *snd) {
    if (snd) {
        switch (snd->fx) {
        case FX_BOW_DRAW: case FX_BOW_RELEASE: case FX_ARROW_ELEMENT: case FX_ARROW_CHARGED:
            return dualsense_action_axis(true) == 0 ? SIDE_L : SIDE_R;
        case FX_SHIELD_UP: case FX_SHIELD_DOWN: case FX_GUARD: case FX_DARUK_HIT: case FX_UI_LOCKON:
            return dualsense_action_axis(false) == 1 ? SIDE_R : SIDE_L;
        default: break;
        }
    }
    return snd && snd->side ? snd->side : rc->side;
}

static float recipe_gain(const Recipe *rc, const Snd *snd) {
    float g = rc->gain;
    if (snd && is_step(snd)) {
        g *= ground_step_scale(snd->ground);
        if (fx_crouched) g *= .60f;
    } else if (snd && snd->fx == FX_WADE) {
        g *= snd->depth == 1 ? .62f : snd->depth == 2 ? .80f : 1.0f;
    } else if (snd && snd->fx >= FX_HOOF_WALK && snd->fx <= FX_HOOF_GALLOP) {
        g *= 0.45f + 0.55f * ground_step_scale(snd->ground);
    }
    if (snd && snd->light) {
        bool hard_step = snd->fx >= FX_STEP_WALK && snd->fx <= FX_STEP_BARE &&
                         (snd->ground == G_STONE || snd->ground == G_METAL || snd->ground == G_WOOD ||
                          snd->ground == G_ICE || snd->ground == G_BONE);
        g *= (snd->fx >= FX_HOOF_WALK && snd->fx <= FX_HOOF_GALLOP) ? .75f : hard_step ? .72f : .55f;
    }
    if (snd && snd->fx == FX_GUARD) g *= .6f + .13f * (snd->stage > 3 ? 3 : snd->stage);
    if (snd && snd->fx == FX_SHOCKWAVE) g *= .5f + .17f * snd->stage;
    return g > 1 ? 1 : g;
}

static int finish(Slot *s, int len, float gain, uint8_t side) {
    if (len > FX_MAX) len = FX_MAX;
    float pk = 0;
    for (int c = 0; c < 2; c++)
        for (int i = 0; i < len; i++) pk = fmaxf(pk, fabsf(s->buf[c][i]));
    if (pk < 1e-5f) return 0;
    float k = gain / pk;
    int fade = FX_RATE * 15 / 1000;
    for (int i = 0; i < len; i++) {
        float w = k;
        if (i >= len - fade) w *= (float)(len - i) / fade;
        float gl = 1, gr = 1;
        if (side == SIDE_SWEEP) {
            float x = (float)i / len;
            gl = 1 - .7f * x, gr = .3f + .7f * x;
        }
        s->buf[0][i] *= w * gl, s->buf[1][i] *= w * gr;
    }
    return len;
}

static const Timbre *timbre_of(const Recipe *rc, const Snd *snd, float *body_hz, float *body_ms) {
    const Timbre *t = &timbres[rc->timbre == T_GROUND ? (snd ? snd->ground : G_NONE) : rc->timbre];
    *body_hz = rc->tone > 0 ? rc->tone : rc->tone < 0 ? -rc->tone * t->body_hz : t->body_hz;
    *body_ms = rc->body_ms > 0 ? rc->body_ms : t->body_ms;
    return t;
}

static int make_impacts(const Recipe *rc, const Snd *snd, int o, Slot *s) {
    float body_hz, body_ms;
    const Timbre *t = timbre_of(rc, snd, &body_hz, &body_ms);
    int max = FX_RATE * (int)rc->max_ms / 1000, at[16];
    float pk[16];
    if (o > max) o = max;
    // The footfall event already marks contact. Waiting for half the clip's peak instead
    // synchronizes the grip to a later crunch or a splash tail, after the speaker tap.
    bool contact = snd && (is_step(snd) || snd->fx == FX_WADE || is_landing(snd));
    int n = o && !contact ? onsets(o, at, pk, 16) : 0, end = 0;
    if (!n) at[0] = 0, pk[0] = 1, n = 1;
    uint8_t side = effect_side(rc, snd);
    if (snd && snd->fx == FX_WADE) body_ms *= .50f + .18f * snd->depth;
    Timbre step;
    if (snd && is_step(snd)) {
        float stretch = snd->depth == 3 ? 1.20f : snd->depth == 1 ? .80f : 1;
        if (fx_crouched) stretch *= .75f;
        else if (snd->fx == FX_STEP_DASH) stretch *= .85f;
        step = *t;
        body_ms *= stretch;
        step.grain_len *= stretch;
        for (int i = 0; i < 3; i++) step.mode_ms[i] *= stretch;
        if (snd->fx == FX_STEP_BARE) {
            step.click_amp *= .65f;
            step.rise_ms += 1;
        }
        t = &step;
    }
    for (int k = 0; k < n; k++) {
        float gl, gr;
        side_gains(side, k, &gl, &gr);
        int e = impact(s, at[k], pk[k], gl, gr, t, body_hz, body_ms, snd && snd->light, o ? act_buf + at[k] : NULL,
                       o > at[k] ? o - at[k] : 0, 1);
        end = e > end ? e : end;
    }
    return finish(s, end, recipe_gain(rc, snd), side);
}

static int make_flow(const Recipe *rc, const Snd *snd, int o, Slot *s) {
    float body_hz, body_ms, gl, gr;
    const Timbre *t = timbre_of(rc, snd, &body_hz, &body_ms);
    uint8_t side = effect_side(rc, snd);
    side_gains(side, 0, &gl, &gr);
    int max = FX_RATE * (int)rc->max_ms / 1000;
    if (o > max) o = max;
    if (o < 8) return 0;
    float bamp = t->body_amp > 0 ? t->body_amp : rc->tone > 0 ? .7f : 0, ph = 0;
    float gmul = snd && snd->fx == FX_BOW_DRAW ? 1 + .4f * snd->stage : 1;
    for (int i = 0; i < o && bamp > 0; i++) {
        ph += (float)TAU * body_hz / FX_RATE;
        float v = bamp * env_buf[i] * sinf(ph);
        s->buf[0][i] += v * gl, s->buf[1][i] += v * gr;
    }
    for (int i = 0; i < o - 4 && t->grain_rate > 0; i++)
        if (mrand() < t->grain_rate * gmul * act_buf[i] / FX_RATE) grain(s, i, t->grain_amp * act_buf[i], gl, gr, t);
    Timbre ring = *t;
    ring.body_amp = 0, ring.grain_rate = 0;
    int at[16], end = o;
    float pk[16];
    int n = onsets(o, at, pk, 16);
    for (int k = 0; k < n && (ring.click_amp > 0 || ring.mode_amp[0] > 0); k++) {
        int e = impact(s, at[k], .7f * pk[k], gl, gr, &ring, body_hz, body_ms, false, NULL, 0, 1);
        end = e > end ? e : end;
    }
    return finish(s, end, recipe_gain(rc, snd), side);
}

static int make_heart(const Recipe *rc, Slot *s) {
    const Timbre *t = &timbres[T_PULSE];
    impact(s, 0, 1, 1, 1, t, rc->tone, rc->body_ms, false, NULL, 0, 1);
    impact(s, FX_RATE * 160 / 1000, .7f, 1, 1, t, rc->tone * .9f, rc->body_ms * 1.1f, false, NULL, 0, 1);
    return finish(s, FX_RATE * (int)rc->max_ms / 1000, rc->gain, SIDE_BOTH);
}

static int surf_hz(uint8_t g) {
    switch (g) {
    case G_SAND: case G_SNOW: return 16;
    case G_GRASS: case G_SOIL: case G_CLOTH: return 22;
    case G_WOOD: return 28;
    case G_STONE: case G_BONE: return 34;
    case G_METAL: case G_ICE: return 45;
    default: return 25;
    }
}

static bool spatial(const Snd *snd) { return recipes[snd->fx].side == SIDE_BOTH && !snd->side; }

static int trigger_of(const Snd *snd, float lvl, int *arg) {
    *arg = snd->stage;
    switch (snd->fx) {
    case FX_HOOF_WALK: case FX_HOOF_TROT: case FX_HOOF_GALLOP:
        *arg = snd->fx - FX_HOOF_WALK + 1;
        return lvl > .55f ? DS_TE_GALLOP : 0;
    case FX_EXPLODE: case FX_STASIS_END: case FX_SHOCKWAVE: case FX_ARROW_ANCIENT:
        *arg = 1 + (int)lroundf(7 * (lvl > 1 ? 1 : lvl));
        return lvl > .2f ? DS_TE_BLAST : 0;
    case FX_GUARDIAN_LOCKING: *arg = 1; return lvl > .15f ? DS_TE_DANGER : 0;
    case FX_GUARDIAN_LOCKED: *arg = 2; return lvl > .15f ? DS_TE_DANGER : 0;
    case FX_GUARDIAN_CHARGE: *arg = 3; return lvl > .15f ? DS_TE_DANGER : 0;
    case FX_STASIS_TICK: return DS_TE_TICK;
    default:
        if (recipes[snd->fx].trig == DS_TE_SURF) *arg = surf_hz(snd->ground);
        return recipes[snd->fx].trig;
    }
}

static int glow_of(const Snd *snd) {
    switch (snd->fx) {
    case FX_HEART: return DS_GLOW_LOW_LIFE;
    case FX_SHOCK: case FX_ARROW_SHOCK: return DS_GLOW_SHOCK;
    case FX_THUNDER: return DS_GLOW_FLASH;
    case FX_LIGHTNING_NEAR: case FX_LIGHTNING_FAR: return DS_GLOW_SHOCK;
    case FX_IGNITE: case FX_LAVA: case FX_ARROW_FIRE: return DS_GLOW_FIRE;
    case FX_FROZEN: case FX_ARROW_ICE: return DS_GLOW_FROST;
    case FX_CRYONIS: case FX_CRYONIS_BREAK: return DS_GLOW_CRYONIS;
    case FX_GUARDIAN_LOCKING: case FX_GUARDIAN_LOCKED: case FX_GUARDIAN_CHARGE: case FX_GUARDIAN_BEAM:
        return DS_GLOW_GUARDIAN;
    case FX_STASIS_START: case FX_STASIS_HIT: case FX_STASIS_TICK: case FX_STASIS_END: return DS_GLOW_STASIS;
    case FX_MAGNE_GRAB: return DS_GLOW_MAGNESIS;
    case FX_EXPLODE: case FX_BOMB_SPAWN: return DS_GLOW_BOMB;
    case FX_HEART_UP: return DS_GLOW_HEAL;
    case FX_SENSOR: return DS_GLOW_SENSOR;
    case FX_SLATE: return DS_GLOW_SHRINE;
    case FX_REVALI: return DS_GLOW_REVALI;
    case FX_DARUK_HIT: return DS_GLOW_DARUK;
    case FX_URBOSA: return DS_GLOW_URBOSA;
    case FX_MIPHA: return DS_GLOW_MIPHA;
    default: return DS_GLOW_NONE;
    }
}

static _Atomic unsigned water_alt;
static _Atomic uint64_t last_swim_spk_ns;

// Synchronize Category A tactile & Category B diegetic audio cues to the DualSense built-in speaker.
static void speaker_cue_for(const Snd *snd, float lvl) {
    float g = lvl > 1.0f ? 1.0f : lvl;
    switch (snd->fx) {
    // Category A: tactile controller layer (main speaker stays at 0 dB)
    case FX_BOW_DRAW:
        dualsense_speaker_tactile(DS_SPK_TACTILE_BOW_CREAK, g * (0.20f + 0.05f * (float)snd->stage));
        break;
    // Thunder stays on main speakers + VCM grips + RGB double-flash (never routed to the 20 mm HPF micro-speaker).
    case FX_STEP_WALK: case FX_STEP_RUN: case FX_STEP_DASH: case FX_STEP_BARE:
    case FX_LAND_WEAK: case FX_LAND: case FX_LAND_STRONG:
        if (is_step(snd)) {
            // Skip secondary Toe scuffs on the controller speaker so each footfall emits ONE crisp studio Foley step
            // instead of double-beat "tap-tap" / "shaker" artifacts (subtle VCM grip touch still renders).
            if (snd->light) break;
            if (fx_crouched) g *= .55f;
            else if (snd->fx == FX_STEP_WALK || snd->fx == FX_STEP_BARE) g *= .80f;
        }
        {
            unsigned alt = snd->side == SIDE_R ? 1u : snd->side == SIDE_L ? 0u
                         : (atomic_fetch_add_explicit(&water_alt, 1, memory_order_relaxed) & 1u);
            switch (snd->ground) {
            case G_GRASS: dualsense_speaker_play_clip(DS_CLIP_GRASS_L + (int)alt, g * .18f); break;
            case G_STONE: dualsense_speaker_play_clip(DS_CLIP_STONE_L + (int)alt, g * .22f); break;
            case G_WOOD:  dualsense_speaker_play_clip(DS_CLIP_WOOD_L  + (int)alt, g * .24f); break;
            case G_METAL: dualsense_speaker_play_clip(DS_CLIP_METAL_L + (int)alt, g * .22f); break;
            case G_WATER: dualsense_speaker_play_clip(DS_CLIP_WATER_SHALLOW_1 + (int)alt, g * .30f); break;
            case G_SAND:
                dualsense_speaker_play_clip((snd->depth >= 3 ? DS_CLIP_SAND_HEAVY_L : DS_CLIP_SAND_L) + (int)alt, g * .24f);
                break;
            case G_SNOW: {
                int base = snd->depth <= 1 ? DS_CLIP_SNOW_SHALLOW_L : snd->depth >= 3 ? DS_CLIP_SNOW_HEAVY_L : DS_CLIP_SNOW_L;
                dualsense_speaker_play_clip(base + (int)alt, g * .26f);
                break;
            }
            case G_ICE:   dualsense_speaker_play_clip(DS_CLIP_ICE_L + (int)alt, g * .22f); break;
            case G_BONE:  dualsense_speaker_play_clip(snd->depth >= 3 ? DS_CLIP_BONE_2 : DS_CLIP_BONE_1, g * .24f); break;
            case G_SOIL:  dualsense_speaker_play_clip(snd->muddy ? DS_CLIP_MUD : DS_CLIP_SOIL, g * .14f); break;
            case G_CLOTH: dualsense_speaker_play_clip(DS_CLIP_CLOTH, g * .10f); break;
            default: dualsense_speaker_tactile(DS_SPK_TACTILE_STEP_CLOTH, g * .07f); break;
            }
        }
        break;
    case FX_WADE: {
        unsigned n = atomic_fetch_add_explicit(&water_alt, 1, memory_order_relaxed);
        if (snd->depth <= 1) dualsense_speaker_play_clip(DS_CLIP_WATER_SHALLOW_1 + (int)(n & 1u), g * .28f);
        else if (snd->depth == 2) dualsense_speaker_play_clip(DS_CLIP_WATER_DEEP_1, g * .34f);
        else dualsense_speaker_play_clip(DS_CLIP_WATER_DEEP_2, g * .38f);
        break;
    }
    case FX_SPLASH_IN: dualsense_speaker_play_clip(DS_CLIP_WATER_IN, g * .42f); break;
    case FX_SPLASH_OUT: dualsense_speaker_play_clip(DS_CLIP_WATER_OUT, g * .30f); break;
    case FX_SWIM:
        // Several quiet kicks accompany one stroke, not several new splashes; pace arm strokes so water stays organic.
        if (!snd->light) {
            uint64_t now_s = plat_now_ns();
            uint64_t prev_s = atomic_load_explicit(&last_swim_spk_ns, memory_order_relaxed);
            if (!within_ns(now_s, prev_s, 220000000ull)) {
                atomic_store_explicit(&last_swim_spk_ns, now_s, memory_order_relaxed);
                unsigned n = atomic_fetch_add_explicit(&water_alt, 1, memory_order_relaxed);
                dualsense_speaker_play_clip(DS_CLIP_WATER_SWIM_1 + (int)(n & 1u), g * .30f);
            }
        }
        break;
    case FX_GUARD:
        dualsense_speaker_tactile(DS_SPK_TACTILE_BLOCK, g * .36f);
        break;
    case FX_DARUK_HIT:
        dualsense_speaker_tactile(DS_SPK_TACTILE_PROTECTION, g * .42f);
        break;
    case FX_BREAK:
        dualsense_speaker_play_clip(DS_CLIP_WEAPON_BREAK, g * 0.65f);
        break;
    case FX_GLIDER_OPEN:
        dualsense_speaker_play_clip(DS_CLIP_GLIDER_OPEN, g * 0.52f);
        break;
    // Category B: diegetic handheld cues (deduped with music_voice_set inside dualsense_speaker_play_clip)
    case FX_SENSOR:
        dualsense_speaker_play_clip(DS_CLIP_SENSOR, g * 0.72f);
        break;
    case FX_SLATE:
        dualsense_speaker_play_clip(DS_CLIP_SLATE_OPEN, g * 0.72f);
        break;
    case FX_CAMERA:
        dualsense_speaker_play_clip(DS_CLIP_CAM_SHUTTER, g * 0.72f);
        break;
    case FX_CHAMPION_READY:
        dualsense_speaker_play_clip(pre(names + snd->name, "Pl_Kago_Ready") ? DS_CLIP_KAGO_READY : DS_CLIP_DIVINE_READY,
                                     g * 0.72f);
        break;
    case FX_KOROK:
        dualsense_speaker_play_clip(DS_CLIP_KOROK_SOLVE, g * 0.72f);
        break;
    case FX_HEART: {
        const char *wn = names ? names + snd->name : "";
        int cid = strstr(wn, "_S") ? DS_CLIP_HEART_S : DS_CLIP_HEART_L;
        dualsense_speaker_play_clip(cid, g * 0.68f);
        break;
    }
    case FX_UI_LOCKON:
        dualsense_speaker_play_clip(DS_CLIP_LOCKON, g * 0.62f);
        break;
    case FX_BOMB_SPAWN:
        dualsense_speaker_play_clip(DS_CLIP_BOMB, g * 0.65f);
        break;
    case FX_CRYONIS:
        dualsense_speaker_play_clip(DS_CLIP_CRYONIS, g * 0.68f);
        break;
    default:
        break;
    }
}

static void effect(const Snd *snd, const uint8_t *wb, const int16_t *coefs, Mix m, uint64_t wave) {
    const Recipe *rc = &recipes[snd->fx];
    uint64_t addr = rd64(wb), ctx = rd64(wb + 8);
    uint32_t size = rd32(wb + 0x10), from = rd32(wb + 0x18), to = rd32(wb + 0x1C);
    float lvl = mix_level(m, snd->nch, MIX_REF), sl, sr;
    if (lvl <= 0) return;
    uint64_t now = plat_now_ns();
    DsWeather scene = dualsense_fx_weather(now);
    if (scene == DS_PAUSED && (snd->fx < FX_UI_CURSOR || snd->fx > FX_UI_DISCARD) && fx_on) return;
    bool in_cut = (scene == DS_CUTSCENE);
    if (in_cut && !cutscene_mini_event_fx(snd->fx) && fx_on) return;
    if (snd->fx == FX_HEART && !dualsense_heart_alert_allowed()) return;
    if (snd->fx == FX_THUNDER) {
        if (within_ns(now, last_thunder, 120000000ull)) return;
        last_thunder = now;
        // The normal mix reference saturates on thunder; retain quiet rolls without weakening loud ones.
        lvl *= fminf(1.0f, fmaxf(m.l, m.r) / .40f);
        if (scene == DS_INDOORS) lvl *= .30f;
    }
    mix_sides(m, snd->nch, &sl, &sr);
    if (!spatial(snd)) sl = sr = 1;
    int arg, ev = trigger_of(snd, lvl, &arg), glow = glow_of(snd);
    if ((snd->fx == FX_LIGHTNING_NEAR || snd->fx == FX_LIGHTNING_FAR) &&
        (scene == DS_THUNDERSTORM || scene == DS_THUNDER_RAIN)) {
        // Both near and distant storm bolts use pure cold-white-blue flash (never yellow DS_GLOW_SHOCK).
        glow = DS_GLOW_FLASH;
        if (snd->fx == FX_LIGHTNING_FAR && lvl > 0.45f) lvl = 0.45f;
        if (snd->fx == FX_LIGHTNING_NEAR) last_thunder = now;
    }
    if (!in_cut && ev && fx_on && snd->fx != FX_DARUK_HIT) dualsense_trigger_event(ev, arg);
    if (snd->fx == FX_GUARD && fx_on && dualsense_recent_parry(now)) return;
    if (!in_cut && glow && fx_on) {
        if (glow == DS_GLOW_FLASH) {
            if (!within_ns(now, last_flash_ns, 550000000ull)) {
                last_flash_ns = now;
                dualsense_glow(DS_GLOW_FLASH, lvl > 1 ? 1 : lvl);
            }
        } else {
            dualsense_glow(glow, lvl > 1 ? 1 : lvl);
        }
    }
    if (!in_cut && fx_on && (snd->fx == FX_BOW_RELEASE || snd->fx == FX_ARROW_ELEMENT)) {
        dualsense_fx_bow_release();
        return;
    }
    if (!in_cut && fx_on) speaker_cue_for(snd, lvl);
    if (is_step(snd) || is_landing(snd) || snd->fx == FX_WADE)
        dualsense_fx_note_step(plat_now_ns());
    if (!fx_haptics_on && fx_log() < 3) return;
    // When the lightbar-synchronized 900 ms lub-dub VCM heartbeat is driving Low HP haptics, skip the
    // unaligned K_HEART sound-triggered VCM so beats never collide (speaker & DS_GLOW_LOW_LIFE already fired above).
    if (rc->kind == K_HEART && dualsense_low_hp_active()) return;
    Slot *s = slot_take();
    if (!s) return;
    pthread_mutex_lock(&make_lock);
    int len = 0;
    if (rc->kind == K_HEART) len = make_heart(rc, s);
    else if (rc->kind == K_TICK) {
        float body_hz, body_ms;
        const Timbre *t = timbre_of(rc, snd, &body_hz, &body_ms);
        float gl, gr;
        uint8_t side = effect_side(rc, snd);
        side_gains(side, 0, &gl, &gr);
        len = finish(s, impact(s, 0, 1, gl, gr, t, body_hz, body_ms, false, NULL, 0, 1), recipe_gain(rc, snd), side);
    } else if (addr && in_guest(addr, size) && to > from) {
        uint32_t rate = snd->rate ? snd->rate : 48000;
        int want = (int)((uint64_t)rate * (uint32_t)rc->max_ms / 1000);
        if (want > (int)(sizeof pcm_buf / sizeof *pcm_buf)) want = (int)(sizeof pcm_buf / sizeof *pcm_buf);
        if ((int)(to - from) < want) want = (int)(to - from);
        const int16_t *c = ctx && in_guest(ctx, 6) ? (const int16_t *)(uintptr_t)ctx : NULL;
        int n = decode((const uint8_t *)(uintptr_t)addr, size, coefs, c, from, want, pcm_buf);
        int o = n ? analyse(pcm_buf, n, rate, rc->kind == K_IMPACT ? 20 : 60) : 0;
        len = rc->kind == K_IMPACT ? make_impacts(rc, snd, o, s) : make_flow(rc, snd, o, s);
    } else if (rc->kind == K_IMPACT) {
        len = make_impacts(rc, snd, 0, s);
    }
    float pk = 0;
    if (!fx_haptics_on)
        for (int i = 0; i < len; i++) pk = fmaxf(pk, fmaxf(fabsf(s->buf[0][i]), fabsf(s->buf[1][i])));
    pthread_mutex_unlock(&make_lock);
    if (!fx_haptics_on || len <= 1) {
        if (!fx_haptics_on)
            LOG("[dualsense] effect: %s (%s): %d ms, peak %.2f, mix %.3f/%.3f: level %.2f, sides %.2f/%.2f\n", rc->name,
                names + snd->name, len * 1000 / FX_RATE, pk, m.l, m.r, lvl, sl, sr);
        atomic_store_explicit(&s->state, 0, memory_order_release);
        return;
    }
    atomic_store_explicit(&s->wave, wave, memory_order_relaxed);
    atomic_store_explicit(&s->snd, snd, memory_order_release);
    atomic_store_explicit(&s->to_l, lvl * sl, memory_order_relaxed);
    atomic_store_explicit(&s->to_r, lvl * sr, memory_order_relaxed);
    s->gl = lvl * sl, s->gr = lvl * sr;
    s->len = len;
    atomic_store_explicit(&s->state, 2, memory_order_release);
    if (fx_log() >= 2) LOG("[dualsense] effect: %s (%s)\n", rc->name, names + snd->name);
}

void dualsense_fx_impact(float amp, int side, float tone, float tau_ms) {
    if (!fx_haptics_on) return;
    Slot *s = slot_take();
    if (!s) return;
    float gl, gr;
    side_gains(side == 1 ? SIDE_L : side == 2 ? SIDE_R : SIDE_BOTH, 0, &gl, &gr);
    pthread_mutex_lock(&make_lock);
    int len = impact(s, 0, 1, gl, gr, &timbres[T_THUMP], tone, tau_ms, false, NULL, 0, 1);
    int knock = impact(s, 0, .5f, gl, gr, &timbres[T_KNOCK], tone * 1.6f, tau_ms * .5f, false, NULL, 0, 1);
    if (knock > len) len = knock;
    len = finish(s, len, amp > 1 ? 1 : amp, SIDE_BOTH);
    pthread_mutex_unlock(&make_lock);
    if (len <= 1) {
        atomic_store_explicit(&s->state, 0, memory_order_release);
        return;
    }
    s->len = len;
    atomic_store_explicit(&s->state, 2, memory_order_release);
}

void dualsense_fx_bow_release(void) {
    if (!fx_on || fx_scene == DS_PAUSED || fx_scene == DS_CUTSCENE) return;
    uint64_t now = plat_now_ns();
    uint64_t prev = atomic_load_explicit(&last_bow_recoil_ns, memory_order_relaxed);
    if (within_ns(now, prev, 120000000ull) ||
        !atomic_compare_exchange_strong(&last_bow_recoil_ns, &prev, now)) return;
    dualsense_speaker_play_clip(DS_CLIP_BOW_RELEASE, 0.68f);
    if (!fx_haptics_on) return;
    Slot *s = slot_take();
    if (!s) return;
    float gl, gr;
    uint8_t side = dualsense_action_axis(true) == 0 ? SIDE_L : SIDE_R;
    side_gains(side, 0, &gl, &gr);
    pthread_mutex_lock(&make_lock);
    int len = impact(s, 0, 1.0f, gl, gr, &timbres[T_STRING], timbres[T_STRING].body_hz, timbres[T_STRING].body_ms,
                     false, NULL, 0, 1);
    len = finish(s, len, 0.85f, side);
    pthread_mutex_unlock(&make_lock);
    if (len <= 1) {
        atomic_store_explicit(&s->state, 0, memory_order_release);
        return;
    }
    s->len = len;
    atomic_store_explicit(&s->state, 2, memory_order_release);
}

void dualsense_fx_vcm_pulse(float amp, float freq_hz, float dur_ms) {
    if (!fx_haptics_on || amp <= 1e-4f || freq_hz <= 10.0f || dur_ms <= 2.0f) return;
    Slot *s = slot_take();
    if (!s) return;
    int len = (int)(FX_RATE * dur_ms / 1000.0f);
    if (len < 16) len = 16;
    if (len > FX_MAX) len = FX_MAX;
    float a = amp > 1.0f ? 1.0f : amp;
    for (int i = 0; i < len; i++) {
        float u = (float)i / (float)(len - 1);
        float env = fmaxf(0, sinf(3.14159265358979323846f * u));
        env = sqrtf(env) * env;
        float v = a * env * sinf((float)TAU * freq_hz * ((float)i / (float)FX_RATE));
        s->buf[0][i] = v;
        s->buf[1][i] = v;
    }
    s->len = len;
    atomic_store_explicit(&s->state, 2, memory_order_release);
}

void dualsense_fx_exhausted(void) {
    uint64_t now = plat_now_ns();
    uint64_t prev = atomic_load_explicit(&last_exhausted_ns, memory_order_relaxed);
    if (within_ns(now, prev, 500000000ull)) return;
    atomic_store_explicit(&last_exhausted_ns, now, memory_order_relaxed);
    if (!fx_haptics_on) return;
    Slot *s = slot_take();
    if (!s) return;
    // Crisp 0.55f double-drop exhaustion thump in DualSense's resonant palm band (125 Hz -> 82 Hz)
    pthread_mutex_lock(&make_lock);
    impact(s, 0, 1.0f, 1, 1, &timbres[T_THUMP], 125.0f, 42.0f, false, NULL, 0, 1);
    impact(s, FX_RATE * 110 / 1000, 0.85f, 1, 1, &timbres[T_THUMP], 82.0f, 55.0f, false, NULL, 0, 1);
    int len = finish(s, FX_RATE * 380 / 1000, 0.55f, SIDE_BOTH);
    pthread_mutex_unlock(&make_lock);
    s->len = len;
    atomic_store_explicit(&s->state, len > 1 ? 2 : 0, memory_order_release);
}

void dualsense_fx_stamina_refill(void) {
    if (!fx_haptics_on) return;
    Slot *s = slot_take();
    if (!s) return;
    // Crisp VCM-only refill snap (190 Hz + 310 Hz, amp 0.42, dur 32 ms); ZERO speaker audio!
    int len = (int)(FX_RATE * 32.0f / 1000.0f);
    float pk = 0.0f;
    for (int i = 0; i < len; i++) {
        float t = (float)i / (float)FX_RATE;
        float u = (float)i / (float)(len - 1);
        float rise = 1.0f - expf(-(float)i / (FX_RATE * 0.0018f));
        float fall = expf(-t / 0.0110f) * (1.0f - u * u);
        float w = rise * fall;
        float v = w * (0.78f * sinf((float)TAU * 190.0f * t) + 0.32f * sinf((float)TAU * 310.0f * t));
        s->buf[0][i] = v;
        s->buf[1][i] = v;
        if (fabsf(v) > pk) pk = fabsf(v);
    }
    if (pk > 1e-5f) {
        float scale = 0.42f / pk;
        for (int i = 0; i < len; i++) {
            s->buf[0][i] *= scale;
            s->buf[1][i] *= scale;
        }
    }
    s->len = len;
    atomic_store_explicit(&s->state, 2, memory_order_release);
}

#define ADPCM_SOURCE 6
#define ADPCM_SOURCE_SIZE 0x108
#define PLAYING_MAX 192
typedef struct { uint64_t wave, launched; uint16_t count; } Playing;
static Playing playing[PLAYING_MAX];
static int nplaying;

static const Playing *was_playing(uint64_t wave) {
    for (int i = 0; i < nplaying; i++)
        if (playing[i].wave == wave) return &playing[i];
    return NULL;
}

static bool wave_started(const Playing *p) {
    const Playing *was = was_playing(p->wave);
    return p->count > (was ? was->count : 0);
}

// A landing takes precedence over a step, and either can have a shallow splash on a wet road.
// Only consider newly audible contacts in this update, irrespective of voice order or current rain.
static bool new_land_contact(const Playing now[], const Snd *const what[], const Mix mix[], int n, bool landing_only) {
    for (int i = 0; i < n; i++) {
        const Snd *s = what[i];
        if (s->ground == G_NONE || s->ground == G_WATER) continue;
        if (!is_landing(s) && (landing_only || !is_step(s))) continue;
        if (wave_started(&now[i]) && mix_level(mix[i], s->nch, MIX_REF) > 0) return true;
    }
    return false;
}

static bool wet_step_layer(const char *name, const Playing now[], const Snd *const what[], const Mix mix[], int n) {
    return pre(name, "Water_Pl_MoveShallow") && new_land_contact(now, what, mix, n, false);
}

static void follow(Slot *s, const Snd *snd, Mix m) {
    if (snd->fx == FX_THUNDER) return;  // keep the roll's initial distance and indoor attenuation
    float lvl = mix_level(m, snd->nch, MIX_REF), sl = 1, sr = 1;
    if (spatial(snd)) mix_sides(m, snd->nch, &sl, &sr);
    atomic_store_explicit(&s->to_l, lvl * sl, memory_order_relaxed);
    atomic_store_explicit(&s->to_r, lvl * sr, memory_order_relaxed);
}

void dualsense_fx_sounds(uint64_t list) {
    if (!atomic_load_explicit(&cat_ready, memory_order_acquire) || (!fx_on && fx_log() < 3) || !in_guest(list, 0x20)) {
        nplaying = 0;
        return;
    }
    Playing now[PLAYING_MAX];
    const uint8_t *first[PLAYING_MAX];
    const int16_t *coef[PLAYING_MAX];
    const Snd *what[PLAYING_MAX];
    Mix mix[PLAYING_MAX];
    const Snd *sus_snd[SUS_COUNT] = {0};
    Mix sus_mix[SUS_COUNT];
    int n = 0, cur = -1;
    uint32_t cur_node = 0;
    uint64_t t = plat_now_ns();
    uint32_t count = *(const uint32_t *)(uintptr_t)(list + 4);
    uint64_t cmd = list + 0x20;
    for (uint32_t i = 0; i < count && in_guest(cmd, 0x10); i++) {
        const uint8_t *p = (const uint8_t *)(uintptr_t)cmd;
        int16_t size = *(const int16_t *)(p + 6);
        if (size <= 0 || !in_guest(cmd, (uint64_t)size)) break;
        cmd += (uint64_t)size;
        if (p[5] == MIX_GROUPED && size == MIX_GROUPED_SIZE) {
            if (cur == -1 || rd32(p + 0xC) != cur_node) continue;
            Mix m = mix_read(p), *to = cur >= 0 ? &mix[cur] : &sus_mix[-2 - cur];
            to->l = fmaxf(to->l, m.l), to->r = fmaxf(to->r, m.r);
            cur = -1;
            continue;
        }
        if (p[5] != ADPCM_SOURCE || size != ADPCM_SOURCE_SIZE) continue;
        cur = -1;
        uint64_t coefs = rd64(p + 0x100);
        const uint8_t *wb = rd64(p + 0x38) ? p + 0x38 : p + 0x68;
        uint64_t wave = rd64(wb);
        if (!wave || !in_guest(coefs, 32)) continue;
        const Snd *snd = lookup((const uint8_t *)(uintptr_t)coefs, rd32(wb + 0x1C));
        if (!snd) continue;
        const Recipe *rc = &recipes[snd->fx];
        cur_node = rd32(p + 0xC);
        if (rc->kind == K_SUSTAIN) {
            if (!sus_snd[rc->sus]) sus_snd[rc->sus] = snd, sus_mix[rc->sus] = (Mix){0, 0};
            cur = -2 - rc->sus;
            continue;
        }
        int k = 0;
        while (k < n && now[k].wave != wave) k++;
        if (k == n) {
            if (n == PLAYING_MAX) continue;
            const Playing *was = was_playing(wave);
            now[n] = (Playing){wave, was ? was->launched : 0, 0};
            first[n] = wb, coef[n] = (const int16_t *)(uintptr_t)coefs, what[n] = snd, mix[n] = (Mix){0, 0}, n++;
        }
        now[k].count++;
        cur = k;
    }
    for (int k = 0; k < SUS_COUNT; k++) {
        if (!sus_snd[k]) continue;
        if (fx_on && fx_scene == DS_PAUSED) continue;
        if (fx_on && fx_scene == DS_CUTSCENE && k != SUS_COOK) continue;
        float lvl = mix_level(sus_mix[k], sus_snd[k]->nch, MIX_REF_LOOP), sl, sr;
        if (lvl <= 0) continue;
        mix_sides(sus_mix[k], sus_snd[k]->nch, &sl, &sr);
        atomic_store_explicit(&sus_to_l[k], lvl * sl, memory_order_relaxed);
        atomic_store_explicit(&sus_to_r[k], lvl * sr, memory_order_relaxed);
        const Recipe *rc = &recipes[sus_snd[k]->fx];
        uint64_t prev_seen = atomic_load_explicit(&sus_seen[k], memory_order_relaxed);
        if (fx_log() >= 3 && !within_ns(t, prev_seen, 2000000000ull))
            LOG("[dualsense] loop: %s (%s), mix %.3f/%.3f: level %.2f, sides %.2f/%.2f\n", rc->name,
                names + sus_snd[k]->name, sus_mix[k].l, sus_mix[k].r, lvl, sl, sr);
        atomic_store_explicit(&sus_seen[k], t, memory_order_relaxed);
        if (fx_scene == DS_PAUSED || fx_scene == DS_CUTSCENE) continue;
        if (rc->trig && fx_on) dualsense_trigger_event(rc->trig, 0);
        if (k == SUS_MAGNE && fx_on) dualsense_glow(DS_GLOW_MAGNESIS, .7f);
        if (k == SUS_SLOWMO && fx_on) {
            if (!within_ns(t, prev_seen, 350000000ull))
                dualsense_slowmo_enter();
            dualsense_glow(DS_GLOW_SLOWMO, 1.0f);
        }
    }
    for (int j = 0; j < FX_SLOTS; j++) {
        Slot *s = &slots[j];
        if (atomic_load_explicit(&s->state, memory_order_acquire) != 3) continue;
        uint64_t sw = atomic_load_explicit(&s->wave, memory_order_relaxed);
        const Snd *snd = atomic_load_explicit(&s->snd, memory_order_acquire);
        if (!sw || !snd) continue;
        for (int k = 0; k < n; k++)
            if (now[k].wave == sw) {
                follow(s, snd, mix[k]);
                break;
            }
    }
    for (int k = 0; k < n; k++) {
        const Snd *snd = what[k];
        uint64_t period = snd->rate ? (uint64_t)rd32(first[k] + 0x1C) * 1000000000ull / snd->rate : 0;
        bool again = recipes[snd->fx].relaunch && now[k].launched && period > 20000000ull && !within_ns(t, now[k].launched, period);
        if (wave_started(&now[k]) || again) {
            now[k].launched = t;
            if (is_step(snd) && new_land_contact(now, what, mix, n, true)) continue;
            if (snd->fx == FX_WADE && wet_step_layer(names + snd->name, now, what, mix, n)) {
                if (fx_log() >= 3) LOG("[dualsense] wet footstep: skipped extra splash (%s)\n", names + snd->name);
                continue;
            }
            effect(snd, first[k], coef[k], mix[k], now[k].wave);
        }
    }
    memcpy(playing, now, sizeof *now * (size_t)n);
    nplaying = n;
}

// ------------------------------------------------------------------ the haptics' thread: mixing them in
typedef struct { float amp, freq, decay, phase, env, atk, gl, gr; } Drop;
static Drop drops[16];
static float sus_level[SUS_COUNT], sus_sl[SUS_COUNT], sus_sr[SUS_COUNT];
static float noise_lp[7][2];
static float snow_level;
static uint32_t rnd = 0x2545f491u;
static double sus_t;

static void reset_sustains(void) {
    snow_level = 0;
    sus_t = 0;
    for (int k = 0; k < SUS_COUNT; k++) {
        sus_level[k] = 0;
        sus_sl[k] = sus_sr[k] = 1;
    }
    memset(drops, 0, sizeof drops);
    memset(noise_lp, 0, sizeof noise_lp);
}

static float frand(void) {
    rnd = rnd * 1664525u + 1013904223u;
    return (float)(rnd >> 8) * (1.0f / 16777216.0f);
}

static float noise(int g, int c, float k) {
    float w = frand() * 2 - 1;
    noise_lp[g][c] += (w - noise_lp[g][c]) * k;
    return noise_lp[g][c];
}

static void drop_spawn(float amp, float f0, float f1, double rate, float ms, bool is_rain) {
    for (int d = 0; d < (int)(sizeof drops / sizeof *drops); d++) {
        if (drops[d].env > 1e-3f) continue;
        float side = frand();
        float a = amp * (.55f + .45f * frand());
        drops[d] = (Drop){a, f0 + (f1 - f0) * frand(),
                          expf(-1.0f / (float)(rate * ms / 1000 * (.7 + .6 * frand()))), 0, 1, 0, 1 - side * .85f, .15f + side * .85f};
        if (is_rain) dualsense_speaker_raindrop(fminf(1.0f, a * 1.8f), 900.0f + 900.0f * frand());
        return;
    }
}

void dualsense_fx_render(float *l, float *r, int n, double rate, float gain) {
    static unsigned render_epoch;
    unsigned epoch = atomic_load_explicit(&fx_epoch, memory_order_relaxed);
    if (render_epoch != epoch) {
        reset_sustains();
        render_epoch = epoch;
    }
    uint64_t t = plat_now_ns();
    bool on = fx_haptics_on && gain > 0;
    DsWeather weather = dualsense_fx_weather(t);
    bool allow_rain = fx_on && (weather == DS_RAIN || weather == DS_HEAVY_RAIN ||
                               weather == DS_THUNDER_RAIN || weather == DS_SUN_SHOWER);
    double step = FX_RATE / rate;
    float kg = 1 - expf(-1.0f / (float)(rate * .03));
    for (int k = 0; k < FX_SLOTS; k++) {
        Slot *s = &slots[k];
        int st = atomic_load_explicit(&s->state, memory_order_acquire);
        if (st == 2) {
            s->pos = 0;
            atomic_store_explicit(&s->state, 3, memory_order_release);
            st = 3;
        }
        if (st != 3) continue;
        const Snd *sound = atomic_load_explicit(&s->snd, memory_order_acquire);
        if (!on || s->epoch != fx_epoch ||
            (weather == DS_PAUSED && (!sound || sound->fx < FX_UI_CURSOR || sound->fx > FX_UI_DISCARD)) ||
            (weather == DS_CUTSCENE && (!sound || !cutscene_mini_event_fx(sound->fx)))) {
            atomic_store_explicit(&s->snd, NULL, memory_order_relaxed);
            atomic_store_explicit(&s->wave, 0, memory_order_relaxed);
            atomic_store_explicit(&s->state, 0, memory_order_release);
            continue;
        }
        float tl = atomic_load_explicit(&s->to_l, memory_order_relaxed);
        float tr = atomic_load_explicit(&s->to_r, memory_order_relaxed);
        float slot_gain = gain;
        if (sound && (sound->fx == FX_THUNDER || sound->fx == FX_LIGHTNING_NEAR || sound->fx == FX_LIGHTNING_FAR))
            slot_gain *= dualsense_thunder_gain(t);
        for (int i = 0; i < n; i++) {
            int a = (int)s->pos;
            if (a + 1 >= s->len) {
                atomic_store_explicit(&s->snd, NULL, memory_order_relaxed);
                atomic_store_explicit(&s->wave, 0, memory_order_relaxed);
                atomic_store_explicit(&s->state, 0, memory_order_release);
                break;
            }
            float f = (float)(s->pos - a);
            s->gl += (tl - s->gl) * kg, s->gr += (tr - s->gr) * kg;
            l[i] += slot_gain * s->gl * (s->buf[0][a] + (s->buf[0][a + 1] - s->buf[0][a]) * f);
            r[i] += slot_gain * s->gr * (s->buf[1][a] + (s->buf[1][a + 1] - s->buf[1][a]) * f);
            s->pos += step;
        }
    }
    float kf = 1 - expf(-1.0f / (float)(rate * .08)), dt = (float)(1 / rate);
    float k40 = 1 - expf(-(float)TAU * 40 / (float)rate), k80 = 1 - expf(-(float)TAU * 80 / (float)rate);
    float k150 = 1 - expf(-(float)TAU * 150 / (float)rate), k300 = 1 - expf(-(float)TAU * 300 / (float)rate);
    bool any = false;
    float target[SUS_COUNT], tl[SUS_COUNT], tr[SUS_COUNT];
    for (int k = 0; k < SUS_COUNT; k++) {
        float a = atomic_load_explicit(&sus_to_l[k], memory_order_relaxed);
        float b = atomic_load_explicit(&sus_to_r[k], memory_order_relaxed);
        float m = a > b ? a : b;
        bool rain_slot = (k == SUS_RAIN_LIGHT || k == SUS_RAIN_HEAVY);
        bool slot_on = rain_slot ? allow_rain : (on && weather != DS_PAUSED && (weather != DS_CUTSCENE || k == SUS_COOK));
        target[k] = slot_on && sustain_live(k, t) ? m : 0.0f;
        if (rain_slot && weather == DS_SUN_SHOWER) target[k] *= .60f;
        tl[k] = m > 0 ? a / m : 1, tr[k] = m > 0 ? b / m : 1;
        any |= target[k] > 0 || sus_level[k] > 1e-3f;
    }
    // During a weather crossfade the two game loops describe the same rain, not two showers.
    if (target[SUS_RAIN_HEAVY] >= target[SUS_RAIN_LIGHT]) target[SUS_RAIN_LIGHT] = 0;
    else target[SUS_RAIN_HEAVY] = 0;
    float rain_duck = within_ns(t, last_thunder, 180000000ull) ? .45f : 1.0f;
    dualsense_speaker_set_rain(target[SUS_RAIN_LIGHT] * rain_duck, target[SUS_RAIN_HEAVY] * rain_duck, allow_rain);
    float gust = fx_on ? ds_snow_gust(weather, t) : 0;
    dualsense_speaker_set_snow(gust);
    if (gust > 0 || snow_level > .0001f) {
        for (int i = 0; i < n; i++) {
            snow_level += (gust - snow_level) * kf;
            if (!on || weather == DS_PAUSED || weather == DS_CUTSCENE) continue;
            float pan = .35f * sinf((float)(TAU * .45 * sus_t));
            float wind = .42f * gain * snow_level;
            l[i] += wind * (1 + pan) * noise(6, 0, k80);
            r[i] += wind * (1 - pan) * noise(6, 1, k80);
            if (!any) sus_t += dt;
        }
    }
    if (!any) {
        if (sus_t > 1000) sus_t -= 1000;
        return;
    }
    const float *lv = sus_level;
    float drop_step_duck = within_ns(t, atomic_load_explicit(&g_last_step_ns, memory_order_relaxed), 90000000ull) ? 0.45f : 1.0f;
    for (int i = 0; i < n; i++) {
        for (int k = 0; k < SUS_COUNT; k++) {
            sus_level[k] += (target[k] - sus_level[k]) * kf;
            sus_sl[k] += (tl[k] - sus_sl[k]) * kf, sus_sr[k] += (tr[k] - sus_sr[k]) * kf;
        }
        const float *ls = sus_sl, *rs = sus_sr;
        float vl = 0, vr = 0;
        // Quiet tactile raindrop taps (150..260 Hz, 3.5 ms soft-attack decay) — stays below DualSense shell's
        // audible metallic buzz band (>350 Hz) while remaining delicate & never masking ground footsteps!
        float rain = 10.0f * lv[SUS_RAIN_LIGHT] + 22.0f * lv[SUS_RAIN_HEAVY];
        if (rain > 24.0f) rain = 24.0f;
        if (allow_rain && rain > .1f && frand() < rain * dt) {
            float r_lvl = lv[SUS_RAIN_HEAVY] > lv[SUS_RAIN_LIGHT] ? lv[SUS_RAIN_HEAVY] : lv[SUS_RAIN_LIGHT];
            float r_amp = (lv[SUS_RAIN_HEAVY] > lv[SUS_RAIN_LIGHT] ? recipes[FX_RAIN_HEAVY].gain : recipes[FX_RAIN_LIGHT].gain) *
                          fminf(1.0f, 0.35f + 0.65f * r_lvl);
            drop_spawn(r_amp * rain_duck, 150.0f, 260.0f, rate, 3.5f, true);
        }
        if (lv[SUS_COOK] > .1f && frand() < 7 * lv[SUS_COOK] * dt)
            drop_spawn(recipes[FX_COOKING].gain, 70, 120, rate, 18, false);
        float dl = 0, dr = 0;
        float atk_step = dt / 0.0012f;
        for (int d = 0; d < (int)(sizeof drops / sizeof *drops); d++) {
            Drop *p = &drops[d];
            if (p->env <= 1e-3f) continue;
            if (p->atk < 1.0f) {
                p->atk += atk_step;
                if (p->atk > 1.0f) p->atk = 1.0f;
            }
            float v = p->amp * p->atk * p->env * sinf(p->phase);
            p->phase += (float)TAU * p->freq * dt, p->env *= p->decay;
            dl += v * p->gl, dr += v * p->gr;
        }
        // Soft-cap summed droplet VCM (~0.18 max) & yield gently while a footstep strikes
        dl *= drop_step_duck, dr *= drop_step_duck;
        if (fabsf(dl) > 0.18f) dl = 0.18f * tanhf(dl / 0.18f);
        if (fabsf(dr) > 0.18f) dr = 0.18f * tanhf(dr / 0.18f);
        vl += dl, vr += dr;
        float ph = (float)(TAU * sus_t);
        float flap = .55f + .45f * sinf(10.5f * ph), gust = .7f + .3f * sinf(.7f * ph);
        float g = recipes[FX_GLIDE].gain * lv[SUS_GLIDE] * flap, fw = recipes[FX_FALL].gain * lv[SUS_FALL] * gust;
        float w = recipes[FX_WATERFALL].gain * lv[SUS_WATERFALL], gr = recipes[FX_GRASS].gain * lv[SUS_GRASS];
        float up = recipes[FX_UPDRAFT].gain * lv[SUS_UPDRAFT] * (.75f + .25f * sinf(2.3f * ph));
        float sd = recipes[FX_DESERT_WIND].gain * lv[SUS_SAND];
        if (g > 1e-4f) vl += 3 * g * ls[SUS_GLIDE] * noise(0, 0, k80), vr += 3 * g * rs[SUS_GLIDE] * noise(0, 1, k80);
        if (fw > 1e-4f) vl += 4 * fw * ls[SUS_FALL] * noise(1, 0, k40), vr += 4 * fw * rs[SUS_FALL] * noise(1, 1, k40);
        if (w > 1e-4f) vl += 2.5f * w * ls[SUS_WATERFALL] * noise(2, 0, k150), vr += 2.5f * w * rs[SUS_WATERFALL] * noise(2, 1, k150);
        if (gr > 1e-4f) vl += 2 * gr * ls[SUS_GRASS] * noise(3, 0, k300), vr += 2 * gr * rs[SUS_GRASS] * noise(3, 1, k300);
        if (up > 1e-4f) vl += 4 * up * ls[SUS_UPDRAFT] * noise(4, 0, k40), vr += 4 * up * rs[SUS_UPDRAFT] * noise(4, 1, k40);
        if (sd > 1e-4f) vl += 2 * sd * ls[SUS_SAND] * noise(5, 0, k300), vr += 2 * sd * rs[SUS_SAND] * noise(5, 1, k300);
        float mg = recipes[FX_MAGNE_HOLD].gain * lv[SUS_MAGNE] * (.6f + .4f * sinf(6 * ph));
        if (mg > 1e-4f) {
            float h = mg * sinf(48 * ph);
            vl += h, vr += h;
        }
        float sm = recipes[FX_SLOWMO].gain * lv[SUS_SLOWMO];
        if (sm > 1e-4f) {
            float x = fmodf((float)sus_t * 1.15f, 1.0f), p = x < .12f ? sinf(3.14159265f * x / .12f) : 0;
            float h = sm * p * sinf(40 * ph);
            vl += h, vr += h;
        }
        if (on && weather != DS_PAUSED) l[i] += gain * vl, r[i] += gain * vr;
        sus_t += dt;
    }
    if (sus_t > 1000) sus_t -= 1000;
}

void dualsense_fx_reset(void) {
    fx_on = false;
    fx_haptics_on = false;
    dualsense_fx_set_scene(DS_PAUSED);
    dualsense_set_crouch(false);
    reset_sustains();
    last_thunder = 0;
    last_flash_ns = 0;
    atomic_store_explicit(&last_bow_recoil_ns, 0, memory_order_relaxed);
    atomic_store_explicit(&last_exhausted_ns, 0, memory_order_relaxed);
    atomic_store_explicit(&g_last_step_ns, 0, memory_order_relaxed);
    atomic_store_explicit(&last_swim_spk_ns, 0, memory_order_relaxed);
    for (int i = 0; i < FX_SLOTS; i++) {
        atomic_store_explicit(&slots[i].snd, NULL, memory_order_relaxed);
        atomic_store_explicit(&slots[i].wave, 0, memory_order_relaxed);
        atomic_store_explicit(&slots[i].state, 0, memory_order_release);
    }
    for (int k = 0; k < SUS_COUNT; k++) {
        atomic_store_explicit(&sus_seen[k], 0, memory_order_relaxed);
        atomic_store_explicit(&sus_to_l[k], 0.0f, memory_order_relaxed);
        atomic_store_explicit(&sus_to_r[k], 0.0f, memory_order_relaxed);
    }
    nplaying = 0;
}
