// Synthetic game input -> DualSense HID reports and USB speaker/actuator samples.
// No game files or physical controller needed. make test-dualsense-immersion
// Run the test binary with --matrix to export the terrain/weather cases (CASE lines).
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <wchar.h>

#include "../src/dualsense.c"

// Bound the real command-list parser to the synthetic audio fixture rather than the game's address space.
static _Alignas(8) uint8_t test_audio_ram[8192];
#undef GUEST_LO
#undef GUEST_HI
#define GUEST_LO ((uint64_t)(uintptr_t)test_audio_ram)
#define GUEST_HI (GUEST_LO + sizeof test_audio_ram)
#include "../src/dualsense_fx.c"

static const uint8_t rain_rgb[3] = {20, 125, 195};

Settings g_settings = {
    .volume = 1.0f,
    .rumble = true,
    .rumble_strength = 100,
    .dualsense_haptics = true,
    .adaptive_triggers = true,
    .dualsense_speaker_mode = DS_SPEAKER_LAYERED,
    .dualsense_speaker_volume = DS_SPEAKER_VOL_DEFAULT,
    .dualsense_ambient_haptics = true,
    .dualsense_lightbar = DS_LIGHTBAR_DYNAMIC,
    .dualsense_player_leds = DS_PLED_CHAMPIONS,
};

uint64_t rt_log_bytes;
void rt_log_capped(void) {}

static _Atomic uint64_t g_now_ns = 10000000000ull;  // 10 s
uint64_t plat_now_ns(void) { return atomic_load_explicit(&g_now_ns, memory_order_relaxed); }
void plat_wait_until_ns(uint64_t target_ns) {
    (void)target_ns;
    struct timespec ts = {0, 200000};
    nanosleep(&ts, NULL);
}

static VibrationValue g_vib[2];
void vibration_values(VibrationValue out[2]) { out[0] = g_vib[0]; out[1] = g_vib[1]; }
void vibration_clear(void) { memset(g_vib, 0, sizeof g_vib); }
static bool g_battle;
bool rt_in_combat(void) { return g_battle; }
static int mock_cur_q = -1;
bool link_health_read(int *cur, int *max) {
    if (mock_cur_q < 0) return false;
    *cur = mock_cur_q;
    *max = 12;
    return true;
}

static bool g_loading_ui, g_dialogue_ui, g_in_event, g_paused, g_movie_playing_ui, g_blood_moon_event;
bool framepace_loading_ui(void) { return g_loading_ui; }
bool framepace_dialogue_ui(void) { return g_dialogue_ui; }
bool framepace_in_event(void) { return g_in_event; }
bool framepace_paused(void) { return g_paused; }
bool framepace_movie_playing(void) { return g_movie_playing_ui; }
bool framepace_blood_moon_event(void) { return g_blood_moon_event; }

// ---- Mock SDL3 gamepad & 4-ch USB audio device for end-to-end verification
static SDL_GamepadType mock_pad_type = SDL_GAMEPAD_TYPE_PS5;
static SDL_JoystickConnectionState mock_conn = SDL_JOYSTICK_CONNECTION_WIRED;
static const char *mock_pad_path = NULL;
static const char *mock_pad_serial = NULL;
static int mock_channels = 4;
static uint8_t mock_last_effect[47];
static uint8_t mock_setup_effect[47];
static unsigned mock_effect_count;
static unsigned mock_setup_count;
static uint8_t mock_led_rgb[3];
static unsigned mock_led_count;
static pthread_mutex_t mock_hid_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t mock_hid_cond = PTHREAD_COND_INITIALIZER;
static bool mock_hid_hold, mock_hid_entered;
static SDL_AudioStreamCallback mock_audio_cb;
static void *mock_audio_userdata;
static float mock_audio_capture[4096 * 4];
static int mock_audio_frames;

SDL_GamepadType SDL_GetGamepadType(SDL_Gamepad *pad) { (void)pad; return mock_pad_type; }
SDL_JoystickConnectionState SDL_GetGamepadConnectionState(SDL_Gamepad *pad) { (void)pad; return mock_conn; }
const char *SDL_GetGamepadPath(SDL_Gamepad *pad) { (void)pad; return mock_pad_path; }
const char *SDL_GetGamepadSerial(SDL_Gamepad *pad) { (void)pad; return mock_pad_serial; }
Uint16 SDL_GetGamepadVendor(SDL_Gamepad *pad) { (void)pad; return 0x054c; }
Uint16 SDL_GetGamepadProduct(SDL_Gamepad *pad) { (void)pad; return 0x0ce6; }
bool SDL_SetGamepadLED(SDL_Gamepad *pad, Uint8 red, Uint8 green, Uint8 blue) {
    assert(pad != NULL);
    pthread_mutex_lock(&mock_hid_lock);
    mock_led_rgb[0] = red;
    mock_led_rgb[1] = green;
    mock_led_rgb[2] = blue;
    mock_led_count++;
    pthread_mutex_unlock(&mock_hid_lock);
    return true;
}
bool SDL_SendGamepadEffect(SDL_Gamepad *pad, const void *data, int size) {
    assert(pad && data && size == 47);
    pthread_mutex_lock(&mock_hid_lock);
    if (mock_hid_hold) {
        mock_hid_entered = true;
        pthread_cond_broadcast(&mock_hid_cond);
        while (mock_hid_hold) pthread_cond_wait(&mock_hid_cond, &mock_hid_lock);
    }
    const uint8_t *b = (const uint8_t *)data;
    // CRITICAL INVARIANT checked on EVERY live HID packet emitted by dualsense.c!
    assert((b[0] & 0x02u) == 0);
    assert((b[1] & 0x03u) == 0);  // Neither the microphone LED nor its mute state is game-owned.
    if (b[38] == 0x02u && b[41] == 0x02u && b[1] == 0x08u) {
        memcpy(mock_setup_effect, b, 47);
        mock_setup_count++;
    }
    memcpy(mock_last_effect, b, 47);
    mock_effect_count++;
    pthread_mutex_unlock(&mock_hid_lock);
    return true;
}
const char *SDL_GetError(void) { return "mock"; }
SDL_InitFlags SDL_WasInit(SDL_InitFlags flags) { return flags; }
bool SDL_InitSubSystem(SDL_InitFlags flags) { (void)flags; return true; }
SDL_AudioDeviceID *SDL_GetAudioPlaybackDevices(int *count) {
    SDL_AudioDeviceID *ids = malloc(sizeof(SDL_AudioDeviceID));
    ids[0] = 42;
    if (count) *count = 1;
    return ids;
}
const char *SDL_GetAudioDeviceName(SDL_AudioDeviceID devid) {
    return devid == 42 ? "Speakers (DualSense Wireless Controller)" : "Mock Speakers";
}
bool SDL_GetAudioDeviceFormat(SDL_AudioDeviceID devid, SDL_AudioSpec *spec, int *sample_frames) {
    if (devid != 42 || !spec) return false;
    spec->format = SDL_AUDIO_F32;
    spec->channels = mock_channels;
    spec->freq = 48000;
    if (sample_frames) *sample_frames = 256;
    return true;
}
SDL_AudioStream *SDL_OpenAudioDeviceStream(SDL_AudioDeviceID devid, const SDL_AudioSpec *spec,
                                           SDL_AudioStreamCallback callback, void *userdata) {
    assert(devid == 42 && spec && spec->channels == 4 && spec->freq == 48000);
    mock_audio_cb = callback;
    mock_audio_userdata = userdata;
    return (SDL_AudioStream *)(uintptr_t)0x1234;
}
bool SDL_ResumeAudioStreamDevice(SDL_AudioStream *stream) { (void)stream; return true; }
void SDL_DestroyAudioStream(SDL_AudioStream *stream) { (void)stream; mock_audio_cb = NULL; }
bool SDL_PutAudioStreamData(SDL_AudioStream *stream, const void *buf, int len) {
    (void)stream;
    int frames = len / (int)(4 * sizeof(float));
    int cap = (int)(sizeof mock_audio_capture / (4 * sizeof(float))) - mock_audio_frames;
    int take = frames < cap ? frames : cap;
    if (take > 0) {
        memcpy(mock_audio_capture + mock_audio_frames * 4, buf, (size_t)take * 4 * sizeof(float));
        mock_audio_frames += take;
    }
    return true;
}
const char *SDL_GetHint(const char *name) { (void)name; return NULL; }
bool SDL_SetHint(const char *name, const char *value) { (void)name; (void)value; return true; }
bool SDL_ResetHint(const char *name) { (void)name; return true; }
size_t SDL_strlcpy(char *dst, const char *src, size_t maxlen) {
    if (!maxlen) return strlen(src);
    size_t n = strlen(src);
    size_t c = n < maxlen - 1 ? n : maxlen - 1;
    memcpy(dst, src, c);
    dst[c] = '\0';
    return n;
}
char *SDL_strcasestr(const char *haystack, const char *needle) {
    size_t nl = strlen(needle);
    if (!nl) return (char *)haystack;
    for (const char *p = haystack; *p; p++) {
        size_t i = 0;
        while (i < nl && p[i]) {
            char a = p[i] >= 'A' && p[i] <= 'Z' ? (char)(p[i] + 32) : p[i];
            char b = needle[i] >= 'A' && needle[i] <= 'Z' ? (char)(needle[i] + 32) : needle[i];
            if (a != b) break;
            i++;
        }
        if (i == nl) return (char *)p;
    }
    return NULL;
}
void SDL_free(void *mem) { free(mem); }
static _Atomic bool mock_bt_open_ok = false;
static _Atomic bool mock_bt_direct_path_ok = true;
static _Atomic int mock_bt_opens, mock_bt_closes, mock_bt_write_attempts;
static pthread_mutex_t mock_bt_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t mock_bt_cond = PTHREAD_COND_INITIALIZER;
static int mock_bt_fail_writes;  // guarded by mock_bt_lock: 0 = ok, <0 = always fail, >0 = fail next N writes
static bool mock_bt_block_writes, mock_bt_hold_after_fails, mock_bt_blocked_now;
static char mock_bt_last_path[256];
static pthread_t mock_bt_open_tid;
static bool mock_bt_open_tid_set;

static wchar_t mock_bt_ser_p2[] = L"AA:BB:CC:DD:EE:02";
static wchar_t mock_bt_ser_p1[] = L"D4:2F:4B:26:7F:64";
static char mock_bt_path_p2[] = "/dev/bt-dualsense-p2";
static char mock_bt_path_p1[] = "/dev/bt-dualsense-p1";
static SDL_hid_device_info mock_bt_enum_p1 = {
    .path = mock_bt_path_p1, .vendor_id = 0x054c, .product_id = 0x0ce6,
    .serial_number = mock_bt_ser_p1, .bus_type = SDL_HID_API_BUS_BLUETOOTH, .next = NULL,
};
static SDL_hid_device_info mock_bt_enum_p2 = {
    .path = mock_bt_path_p2, .vendor_id = 0x054c, .product_id = 0x0ce6,
    .serial_number = mock_bt_ser_p2, .bus_type = SDL_HID_API_BUS_BLUETOOTH, .next = &mock_bt_enum_p1,
};

int SDL_hid_init(void) { return 0; }
SDL_hid_device *SDL_hid_open_path(const char *path) {
    pthread_mutex_lock(&mock_bt_lock);
    mock_bt_open_tid = pthread_self();
    mock_bt_open_tid_set = true;
    pthread_mutex_unlock(&mock_bt_lock);
    if (!atomic_load(&mock_bt_open_ok) || !path) return NULL;
    if (!atomic_load(&mock_bt_direct_path_ok) && mock_pad_path && !strcmp(path, mock_pad_path)) return NULL;
    pthread_mutex_lock(&mock_bt_lock);
    snprintf(mock_bt_last_path, sizeof mock_bt_last_path, "%s", path);
    pthread_mutex_unlock(&mock_bt_lock);
    atomic_fetch_add(&mock_bt_opens, 1);
    return (SDL_hid_device *)(uintptr_t)0xB7D3;
}
SDL_hid_device_info *SDL_hid_enumerate(unsigned short vid, unsigned short pid) {
    (void)vid; (void)pid;
    return atomic_load(&mock_bt_open_ok) ? &mock_bt_enum_p2 : NULL;
}
void SDL_hid_free_enumeration(SDL_hid_device_info *devs) { (void)devs; }
static void mock_bt_set_fail(int mode, bool hold_after) {
    pthread_mutex_lock(&mock_bt_lock);
    mock_bt_fail_writes = mode;
    mock_bt_hold_after_fails = hold_after;
    pthread_cond_broadcast(&mock_bt_cond);
    pthread_mutex_unlock(&mock_bt_lock);
}

int SDL_hid_write(SDL_hid_device *dev, const unsigned char *data, size_t len) {
    (void)dev; (void)data;
    atomic_fetch_add(&mock_bt_write_attempts, 1);
    pthread_mutex_lock(&mock_bt_lock);
    if (mock_bt_fail_writes < 0) {
        pthread_mutex_unlock(&mock_bt_lock);
        return -1;
    }
    if (mock_bt_fail_writes > 0) {
        mock_bt_fail_writes--;
        pthread_mutex_unlock(&mock_bt_lock);
        return -1;
    }
    while (mock_bt_block_writes || mock_bt_hold_after_fails) {
        mock_bt_blocked_now = true;
        pthread_cond_broadcast(&mock_bt_cond);
        pthread_cond_wait(&mock_bt_cond, &mock_bt_lock);
    }
    mock_bt_blocked_now = false;
    pthread_mutex_unlock(&mock_bt_lock);
    return (int)len;
}
int SDL_hid_close(SDL_hid_device *dev) {
    if (dev) atomic_fetch_add(&mock_bt_closes, 1);
    return 0;
}

// ---- 1. 47-byte DualSense HID Packet Construction
static void test_hid_packets(void) {
    uint8_t r[47];
    DsHidPacketSpec spec;
    memset(&spec, 0, sizeof spec);
    spec.set_triggers = true;
    static const uint8_t bow_z[10] = {0, 0, 2, 3, 4, 5, 6, 7, 8, 8};
    static const uint8_t shd_z[10] = {0, 0, 0, 1, 2, 2, 3, 3, 4, 4};
    trig_zones(spec.right_trig, bow_z);
    trig_zones(spec.left_trig, shd_z);
    spec.set_audio = true;
    spec.speaker_enable = true;
    spec.speaker_volume = 50;
    spec.set_lightbar = true;
    spec.rgb[0] = 180; spec.rgb[1] = 250; spec.rgb[2] = 255;
    spec.set_player_leds = true;
    spec.player_leds = ds_champions_leds(true, true, false, true, 0x0F, false);
    spec.set_mute_led = true;
    spec.mute_led = 0x02;

    ds_build_hid_packet(r, &spec);
    assert((r[0] & 0x02u) == 0);                      // CRITICAL: UseRumbleNotHaptics NEVER set!
    assert((r[0] & (0x04u | 0x08u)) == (0x04u | 0x08u));
    assert((r[0] & (0x20u | 0x80u)) == (0x20u | 0x80u));
    assert(r[1] == (0x01u | 0x04u | 0x10u | 0x80u));
    assert(r[10] == 0x21 && r[21] == 0x21);           // R2 Bow 0x21, L2 Shield 0x21 (NO gun walls 0x22/0x25!)
    assert(r[5] == 0x39);                             // vol=50 -> 0x24 + (40*48+45)/90 = 57 = 0x39
    assert(r[7] == 0x30);                             // X_X_R: internal speaker reads USB Ch 2!
    assert((r[1] & 0x02u) == 0);                     // Do not apply the power-save/microphone byte.
    assert(r[37] == 0x00);                            // 0 dB preamp (anti-clipping!)
    assert(r[8] == 0x02);                             // pulsing orange Mute LED
    assert(r[43] == ((0x01u | 0x02u | 0x04u | 0x10u) | 0x20u));  // Center + Revali + Daruk + Mipha, instant bit 0x20
    assert(r[44] == 180 && r[45] == 250 && r[46] == 255);
    // Hardware-faded breathing mode clears bit 5 (0x20) so DualSense smoothly fades cooldown LEDs
    spec.player_leds_fade = true;
    ds_build_hid_packet(r, &spec);
    assert(r[43] == (0x01u | 0x02u | 0x04u | 0x10u));
    spec.player_leds_fade = false;

    // Volume endpoints & clamping [0x24, 0x54] + perceptual software trim curve
    spec.speaker_volume = 10;  ds_build_hid_packet(r, &spec); assert(r[5] == 0x24 && (r[0] & 0x02u) == 0);
    spec.speaker_volume = 100; ds_build_hid_packet(r, &spec); assert(r[5] == 0x54 && (r[0] & 0x02u) == 0);
    spec.speaker_volume = 0;   ds_build_hid_packet(r, &spec); assert(r[5] == 0x24 && (r[0] & 0x02u) == 0);
    spec.speaker_volume = 250; ds_build_hid_packet(r, &spec); assert(r[5] == 0x54 && (r[0] & 0x02u) == 0);
    assert(ds_speaker_sw_trim(10) > 0.01f && ds_speaker_sw_trim(10) < 0.02f);
    assert(ds_speaker_sw_trim(50) > 0.13f && ds_speaker_sw_trim(50) < 0.16f);
    assert(fabsf(ds_speaker_sw_trim(100) - 0.42f) < 1e-4f);

    // Speaker Off / safety guard reset packet
    spec.speaker_enable = false;
    ds_build_hid_packet(r, &spec);
    assert((r[0] & 0x02u) == 0);
    assert((r[1] & 0x02u) == 0);
    assert((r[0] & (0x20u | 0x80u)) == (0x20u | 0x80u));
    assert(r[5] == 0x00 && r[7] == 0x00 && r[37] == 0x00);

    // Champions LEDs: center (0x04) solid while standing, slowly breathes when crouching/sneaking;
    // +1 outer LED per unlocked Champion; unlocked Champions on cooldown slowly breathe (1.6 s, hardware fade).
    bool breathing = true;
    assert(ds_champions_leds_live(false, false, false, false, 0x00, false, MS(0),   &breathing) == 0x04u && !breathing);
    assert(ds_champions_leds_live(false, false, false, false, 0x00, true,  MS(0),   &breathing) == 0x04u && breathing);
    assert(ds_champions_leds_live(false, false, false, false, 0x00, true,  MS(800), &breathing) == 0x00u && breathing);
    assert(ds_champions_leds_live(true,  false, false, false, 0x01, false, MS(0),   &breathing) == (0x01u | 0x04u) && !breathing);
    assert(ds_champions_leds_live(true,  false, false, false, 0x01, true,  MS(800), &breathing) == 0x01u && breathing);
    assert(ds_champions_leds_live(true,  true,  true,  true,  0x0F, false, MS(0),   &breathing) == 0x1Fu && !breathing);
    // Unlocked Wind on cooldown: breathes on at 0..799 ms (0x01|0x04), fades off at 800..1599 ms (0x04), breathing=true
    assert(ds_champions_leds_live(false, false, false, false, 0x01, false, MS(0),   &breathing) == (0x01u | 0x04u) && breathing);
    assert(ds_champions_leds_live(false, false, false, false, 0x01, false, MS(800), &breathing) == 0x04u && breathing);
    // 4 unlocked, only Fire on cooldown: Wind/Center/Elec/Water stay solid, Fire breathes (0x1F <-> 0x1D)
    assert(ds_champions_leds_live(true, false, true, true, 0x0F, false, MS(0),   &breathing) == 0x1Fu && breathing);
    assert(ds_champions_leds_live(true, false, true, true, 0x0F, false, MS(800), &breathing) == (0x01u | 0x04u | 0x08u | 0x10u) && breathing);
    assert(ds_champions_leds(true, true, true, true, 0x0F, false) == 0x1Fu);
    assert(ds_champions_leds(true, true, true, true, 0x0F, true)  == (0x01u | 0x02u | 0x08u | 0x10u));
    assert(ds_champions_leds(false, false, false, false, 0x0F, false) == 0x04u);
    assert(ds_champions_leds(false, false, false, false, 0x0F, true)  == 0x00u);
    assert(ds_champions_leds(true, false, false, false, 0x0F, false) == (0x01u | 0x04u));

    // Stamina Player LEDs: Mic Mute LED MUST stay strictly OFF (0x00) even when exhausted,
    // and exhausted recovery refills 1 -> 2 -> 3 -> 4 -> 5 dots as stamina climbs!
    uint8_t pled = 0, mute = 0xFF;
    ds_stamina_leds(1000.0f, 1000.0f, false, &pled, &mute); assert(pled == 0x1F && mute == 0x00);
    ds_stamina_leds(500.0f,  1000.0f, false, &pled, &mute); assert(pled == 0x07 && mute == 0x00);
    ds_stamina_leds(100.0f,  1000.0f, false, &pled, &mute); assert(pled == 0x01 && mute == 0x00);
    ds_stamina_leds(0.5f,    1000.0f, false, &pled, &mute); assert(pled == 0x00 && mute == 0x00);
    ds_stamina_leds(0.5f,    1000.0f, true,  &pled, &mute); assert(pled == 0x00 && mute == 0x00);
    ds_stamina_leds(100.0f,  1000.0f, true,  &pled, &mute); assert(pled == 0x01 && mute == 0x00);
    ds_stamina_leds(300.0f,  1000.0f, true,  &pled, &mute); assert(pled == 0x03 && mute == 0x00);
    ds_stamina_leds(500.0f,  1000.0f, true,  &pled, &mute); assert(pled == 0x07 && mute == 0x00);
    ds_stamina_leds(700.0f,  1000.0f, true,  &pled, &mute); assert(pled == 0x0F && mute == 0x00);
    ds_stamina_leds(900.0f,  1000.0f, true,  &pled, &mute); assert(pled == 0x1F && mute == 0x00);

    // Bullet Time symmetric 5-LED wave: 0x04 -> 0x0E -> 0x1F -> 0x0E every 125 ms
    assert(ds_slowmo_player_leds(MS(0))   == 0x04u);
    assert(ds_slowmo_player_leds(MS(125)) == 0x0Eu);
    assert(ds_slowmo_player_leds(MS(250)) == 0x1Fu);
    assert(ds_slowmo_player_leds(MS(375)) == 0x0Eu);
    assert(ds_slowmo_player_leds(MS(500)) == 0x04u);

    // Champions mode auto-fallback to live Stamina bar when unlocked == 0 (initial save!), plus exhausted blink -> 1..5 dot refill
    assert(ds_champions_or_stamina_leds(false, false, false, false, 0, false, false, 1000.0f, 1000.0f, false, MS(0)) == 0x1Fu);
    assert(ds_champions_or_stamina_leds(false, false, false, false, 0, false, false,  500.0f, 1000.0f, false, MS(0)) == 0x07u);
    assert(ds_champions_or_stamina_leds(false, false, false, false, 0, false, false,  100.0f, 1000.0f, false, MS(0)) == 0x01u);
    assert(ds_champions_or_stamina_leds(false, false, false, false, 0, false, false,    0.0f, 1000.0f, true,  MS(250)) == 0x04u);
    assert(ds_champions_or_stamina_leds(false, false, false, false, 0, false, false,    0.0f, 1000.0f, true,  MS(500)) == 0x00u);
    assert(ds_champions_or_stamina_leds(false, false, false, false, 0, false, false,  100.0f, 1000.0f, true,  MS(250)) == 0x01u);
    assert(ds_champions_or_stamina_leds(false, false, false, false, 0, false, false,  300.0f, 1000.0f, true,  MS(250)) == 0x03u);
    assert(ds_champions_or_stamina_leds(false, false, false, false, 0, false, false,  500.0f, 1000.0f, true,  MS(250)) == 0x07u);
    assert(ds_champions_or_stamina_leds(false, false, false, false, 0, false, false,  700.0f, 1000.0f, true,  MS(250)) == 0x0Fu);
    assert(ds_champions_or_stamina_leds(false, false, false, false, 0, false, false,  900.0f, 1000.0f, true,  MS(250)) == 0x1Fu);
    assert(ds_champions_or_stamina_leds(true,  false, false, true,  0x09, false, false, 100.0f, 1000.0f, false, MS(0)) == (0x01u | 0x04u | 0x10u));
    assert(ds_champions_or_stamina_leds(true,  true,  true,  true,  0x0F, false, true, 1000.0f, 1000.0f, false, MS(250)) == 0x1Fu);

    printf("[PASS] 1. 47-byte HID packet construction, 0 dB preamp, 0x24..0x54 vol, Champions/Stamina/SlowMo LEDs, mute=0, !(r[0]&0x02)\n");
}

// ---- 2. 350 Hz 2nd-Order Butterworth HPF Frequency Response, Stability & Anti-Clipping Headroom
static double measure_hpf_gain(double freq_hz) {
    DsHpf350 h;
    ds_hpf350_init(&h, 48000.0);
    const int settle = 9600, measure = 9600;
    double in_e = 0.0, out_e = 0.0;
    for (int i = 0; i < settle + measure; i++) {
        float x = (float)sin(TAU * freq_hz * (double)i / 48000.0);
        float y = ds_hpf350_process(&h, x);
        assert(isfinite(y));
        if (i >= settle) {
            in_e += (double)x * x;
            out_e += (double)y * y;
        }
    }
    return sqrt(out_e / in_e);
}

static void test_butterworth_hpf(void) {
    double g60   = measure_hpf_gain(60.0);
    double g350  = measure_hpf_gain(350.0);
    double g1500 = measure_hpf_gain(1500.0);
    assert(g60 < 0.04);                 // >28 dB sub-bass rejection (zero shell rattle!)
    assert(g350 > 0.68 && g350 < 0.74); // ~0.707 (-3 dB Butterworth corner at 350 Hz)
    assert(g1500 > 0.97);               // ~0.998 (crisp cue passes cleanly)

    // NaN / Inf / spike resilience
    DsHpf350 h;
    ds_hpf350_init(&h, 48000.0);
    float weird[] = {NAN, INFINITY, -INFINITY, 1e6f, -1e6f, 0.0f, 0.5f};
    for (size_t i = 0; i < sizeof weird / sizeof *weird; i++) {
        float y = ds_hpf350_process(&h, weird[i]);
        assert(isfinite(y));
    }

    // Even 8 simultaneous max-amplitude tactile voices at 100% volume MUST stay strictly below 0.55f (zero clipping!)
    bump_duck_state(true, false, DS_SPEAKER_LAYERED);
    spk_clear_slots();
    for (int i = 0; i < SPK_SLOTS; i++) dualsense_speaker_tactile(DS_SPK_TACTILE_PARRY, 1.0f);
    float spk[2400];
    ds_speaker_render_bus(spk, 2400, 48000.0, true, ds_speaker_sw_trim(100));
    float pk = 0.0f;
    for (int i = 0; i < 2400; i++) {
        assert(isfinite(spk[i]));
        if (fabsf(spk[i]) > pk) pk = fabsf(spk[i]);
    }
    assert(pk > 0.05f && pk < 0.55f);
    bump_duck_state(false, false, DS_SPEAKER_LAYERED);
    printf("[PASS] 2. 350 Hz Butterworth HPF (|H(60)|=%.4f, |H(350)|=%.4f, |H(1500)|=%.4f) & non-clipping 100%% headroom (pk=%.3f < 0.55)\n",
           g60, g350, g1500, pk);
}

// ---- 3. Raindrop Synchronized VCM + Speaker Synthesis & Smooth Fade-Out
static void test_rain_sync_and_fadeout(void) {
    float spk[4800];
    // Verify speaker enqueue gate: while g_spk_hw_active == false, raindrops are ignored (no stale backlog!)
    bump_duck_state(false, false, DS_SPEAKER_LAYERED);
    spk_clear_slots();
    dualsense_speaker_raindrop(0.9f, 1200.0f);
    for (int i = 0; i < SPK_SLOTS; i++) assert(atomic_load(&g_spk_slots[i].state) == 0);

    // Activate speaker hardware & reset speaker state
    bump_duck_state(true, false, DS_SPEAKER_LAYERED);
    dualsense_speaker_set_rain(0.0f, 0.0f, false);
    ds_speaker_render_bus(spk, 4800, 48000.0, false, 1.0f);

    // Spawn synchronized raindrop + active heavy rain whisper
    dualsense_speaker_set_rain(0.5f, 0.9f, true);
    dualsense_speaker_raindrop(0.9f, 1200.0f);
    ds_speaker_render_bus(spk, 4800, 48000.0, true, 1.0f);
    double rms_active = 0.0;
    for (int i = 0; i < 4800; i++) {
        assert(isfinite(spk[i]) && fabsf(spk[i]) < 1.0f);
        rms_active += (double)spk[i] * spk[i];
    }
    rms_active = sqrt(rms_active / 4800.0);
    assert(rms_active > 0.01);

    // Transition indoors / pause: rain_active -> false, smooth fade-out over ~100 ms -> near 0 after 600 ms
    dualsense_speaker_set_rain(0.0f, 0.0f, false);
    for (int blk = 0; blk < 6; blk++)
        ds_speaker_render_bus(spk, 4800, 48000.0, true, 1.0f);
    double rms_faded = 0.0;
    for (int i = 0; i < 4800; i++) {
        assert(isfinite(spk[i]));
        rms_faded += (double)spk[i] * spk[i];
    }
    rms_faded = sqrt(rms_faded / 4800.0);
    assert(rms_faded < rms_active * 0.05);

    // Unfocused / Off: immediate clean silence
    ds_speaker_render_bus(spk, 480, 48000.0, false, 1.0f);
    for (int i = 0; i < 480; i++) assert(spk[i] == 0.0f);
    bump_duck_state(false, false, DS_SPEAKER_LAYERED);

    printf("[PASS] 3. Raindrop speaker + whisper sync (rms=%.4f), hw gate, & smooth indoor/pause/unfocus fade-out (rms=%.6f -> 0)\n",
           rms_active, rms_faded);
}

// ---- 4. Bow State Transitions (#1676 Broken-Bow Safety) + VCM Recoil & Speaker Twang
static void test_bow_release_and_1676(void) {
    DsBowTracker bt;
    memset(&bt, 0, sizeof bt);
    bool rel = false, draw = false;
    uint64_t t = 1000000000ull;

    // IDLE -> NOCK -> DRAW
    ds_bow_transition(&bt, DS_BOW_IDLE, t, &rel, &draw); assert(!rel && !draw);
    ds_bow_transition(&bt, DS_BOW_NOCK, t + MS(20), &rel, &draw); assert(!rel && draw);
    ds_bow_transition(&bt, DS_BOW_DRAW, t + MS(40), &rel, &draw); assert(!rel && draw);

    // DRAW -> SHOT: must release immediately and allow_draw = false!
    ds_bow_transition(&bt, DS_BOW_SHOT, t + MS(200), &rel, &draw); assert(rel && !draw);
    // #1676 broken-bow latch: state stuck at BOW_SHOT for 0.1s, 0.5s, 2.0s -> NEVER re-enables draw or re-fires release!
    ds_bow_transition(&bt, DS_BOW_SHOT, t + MS(300), &rel, &draw); assert(!rel && !draw);
    ds_bow_transition(&bt, DS_BOW_SHOT, t + MS(700), &rel, &draw); assert(!rel && !draw);
    ds_bow_transition(&bt, DS_BOW_SHOT, t + MS(2200), &rel, &draw); assert(!rel && !draw);

    // Cancel path: DRAW -> IDLE
    ds_bow_transition(&bt, DS_BOW_DRAW, t + MS(2300), &rel, &draw); assert(!rel && draw);
    ds_bow_transition(&bt, DS_BOW_IDLE, t + MS(2400), &rel, &draw); assert(!rel && !draw);

    // End-to-end through dualsense_update + usb_feed + SDL_SendGamepadEffect!
    SDL_Gamepad *pad = (SDL_Gamepad *)(uintptr_t)0xCAFE;
    dualsense_reset();
    mock_effect_count = 0;
    mock_audio_frames = 0;
    g_now_ns = 20000000000ull;
    dualsense_frame(false);

    // Idle (not holding bow or shield): BOTH R2 and L2 MUST be 0x05 (completely light/off, no gun walls!)
    dualsense_bow_state(DS_BOW_IDLE, g_now_ns);
    tpulled[0] = tpulled[1] = false;
    bool hd = dualsense_update(pad, true, TENSION_NONE);
    hid_flush();
    assert(hd && mock_audio_cb != NULL && mock_effect_count >= 1);
    assert(mock_last_effect[10] == 0x05 && mock_last_effect[21] == 0x05);
    assert(mock_last_effect[7] == 0x30 && mock_last_effect[37] == 0x00);  // USB speaker unlocked, 0 dB preamp!

    // Trigger hysteresis check: 32% press engages immediately, 25% stays engaged (zero misfire!), 17% releases!
    bool pulled = false;
    assert(dualsense_trigger_pulled(pad, 1, 9000, &pulled) && !pulled);   // 27% < 32% -> not pressed yet
    assert(dualsense_trigger_pulled(pad, 1, 11000, &pulled) && pulled);   // 33.6% >= 32% -> immediately pressed!
    assert(dualsense_trigger_pulled(pad, 1, 8000, &pulled) && pulled);    // 24.4% > 18% -> stays taut, zero misfire!
    assert(dualsense_trigger_pulled(pad, 1, 5500, &pulled) && !pulled);   // 16.8% <= 18% -> clean release!

    // Nocking arrow (BOW_NOCK) with R2 held -> gentle 0x21 take-up
    g_now_ns += MS(20);
    dualsense_bow_state(DS_BOW_NOCK, g_now_ns);
    tpulled[1] = true;
    dualsense_update(pad, true, TENSION_RIGHT);
    hid_flush();
    assert(mock_last_effect[10] == 0x21);  // Continuous 0x21 bowstring take-up (NOT 0x22 gun snap!)
    uint8_t nock_zones[11];
    memcpy(nock_zones, mock_last_effect + 10, 11);

    // Full draw (BOW_DRAW after 500 ms) -> heavier taut 0x21 bowstring staying firm to zone 9!
    g_now_ns += MS(20);
    dualsense_frame(false);
    dualsense_bow_state(DS_BOW_DRAW, g_now_ns);
    dualsense_update(pad, true, TENSION_RIGHT);
    g_now_ns += MS(500);
    dualsense_frame(false);
    dualsense_update(pad, true, TENSION_RIGHT);
    hid_flush();
    assert(mock_last_effect[10] == 0x21);
    assert(memcmp(mock_last_effect + 10, nock_zones, 11) != 0);  // Ramped heavier from nock -> full draw!

    // Shield raise (ZL held) -> smooth continuous 0x21 weight (NOT 0x25 gun click!)
    tpulled[0] = true;
    guard_raised = true;
    g_now_ns += MS(20);
    dualsense_update(pad, true, TENSION_RIGHT);
    hid_flush();
    assert(mock_last_effect[21] == 0x21);
    tpulled[0] = false;

    // Release R2 -> Shoot (or bow breaks at BOW_SHOT!): R2 MUST clear immediately to 0x05 + fire VCM recoil & speaker twang!
    g_now_ns += MS(20);
    tpulled[1] = false;
    dualsense_bow_state(DS_BOW_SHOT, g_now_ns);
    dualsense_update(pad, true, TENSION_NONE);
    hid_flush();
    assert(mock_last_effect[10] == 0x05);  // R2 immediately released (0x05)!
    assert((mock_last_effect[0] & 0x02u) == 0);

    // Pump USB 4-ch callback and verify Ch 0 == Ch 1 (speaker bowstring twang!) and Ch 2-3 (VCM recoil!)
    mock_audio_frames = 0;
    mock_audio_cb(mock_audio_userdata, (SDL_AudioStream *)(uintptr_t)0x1234, 480 * 4 * (int)sizeof(float), 0);
    assert(mock_audio_frames >= 480);
    double spk_e = 0.0, vcm_r = 0.0;
    for (int i = 0; i < 480; i++) {
        float c0 = mock_audio_capture[4 * i + 0], c1 = mock_audio_capture[4 * i + 1];
        float c3 = mock_audio_capture[4 * i + 3];
        assert(c0 == c1);  // Ch 0 and Ch 1 mirrored identically!
        assert(isfinite(c0) && isfinite(c3) && fabsf(c0) < 0.55f);
        spk_e += (double)c0 * c0;
        vcm_r += (double)c3 * c3;
    }
    assert(spk_e > 1e-6 && vcm_r > 1e-4);  // Both non-clipping speaker twang & VCM recoil fired!
    dualsense_pad_closed(pad);

    printf("[PASS] 4. BotW hold-to-draw/release-to-shoot 0x21 bow + 32%%/18%% hysteresis + L2 0x21 shield + #1676 0x05 clear\n");
}

// ---- 5. Material Footstep Speaker Routing & VCM -10 dB Priority Ducking
static void test_footsteps_and_vcm_ducking(void) {
    // Speaker material footsteps: Metal, Water, Ice produce crisp speaker output when USB speaker HW is active
    bump_duck_state(true, false, DS_SPEAKER_LAYERED);
    float spk[2400];
    int kinds[3] = {DS_SPK_TACTILE_STEP_METAL, DS_SPK_TACTILE_STEP_WATER, DS_SPK_TACTILE_STEP_ICE};
    for (int k = 0; k < 3; k++) {
        ds_speaker_render_bus(spk, 2400, 48000.0, false, 1.0f);  // clear slots
        dualsense_speaker_tactile(kinds[k], 0.6f);
        ds_speaker_render_bus(spk, 2400, 48000.0, true, 1.0f);
        double e = 0.0;
        for (int i = 0; i < 2400; i++) {
            assert(isfinite(spk[i]) && fabsf(spk[i]) < 1.0f);
            e += (double)spk[i] * spk[i];
        }
        assert(e > 1e-4);
    }
    bump_duck_state(false, false, DS_SPEAKER_LAYERED);

    // Dynamic VCM priority ducking (-10 dB attack ~15 ms, release ~250 ms when native_amp > 0.25f)
    enum { N = 480 };
    float nl[N], nr[N], fl[N], fr[N], ol[N], or_[N];
    for (int i = 0; i < N; i++) nl[i] = nr[i] = 0.6f, fl[i] = fr[i] = 0.5f;
    float duck = 1.0f;
    // 100 ms of strong native rumble (amp=0.8 > 0.25) -> duck should converge near 0.3162 (-10 dB)
    for (int blk = 0; blk < 10; blk++)
        ds_vcm_duck_mix(ol, or_, nl, nr, fl, fr, N, 48000.0, 0.8f, &duck);
    assert(duck > 0.30f && duck < 0.34f);
    for (int i = 0; i < N; i++) assert(isfinite(ol[i]) && fabsf(ol[i]) <= 1.0f);

    // 1500 ms of quiet native rumble (amp=0.0) -> duck should smoothly recover > 0.98
    memset(nl, 0, sizeof nl); memset(nr, 0, sizeof nr);
    for (int blk = 0; blk < 150; blk++)
        ds_vcm_duck_mix(ol, or_, nl, nr, fl, fr, N, 48000.0, 0.0f, &duck);
    assert(duck > 0.98f && duck <= 1.0f);

    printf("[PASS] 5. Material speaker footsteps (Metal/Water/Ice) & VCM -10 dB priority ducking (duck->0.316->1.0)\n");
}

// ---- 6. Main-Speaker Ducking Factors (Layered / Focused / Headset / Cat A)
static void test_main_speaker_ducking(void) {
    assert(fabsf(dualsense_speaker_duck_for(DS_SPEAKER_OFF,     true,  false, DS_DUCK_CATB)   - 1.00f) < 1e-6f);
    assert(fabsf(dualsense_speaker_duck_for(DS_SPEAKER_OFF,     true,  false, DS_DUCK_SENSOR) - 1.00f) < 1e-6f);
    assert(fabsf(dualsense_speaker_duck_for(DS_SPEAKER_LAYERED, true,  false, DS_DUCK_CATB)   - 0.50f) < 1e-6f);
    assert(fabsf(dualsense_speaker_duck_for(DS_SPEAKER_LAYERED, true,  false, DS_DUCK_SENSOR) - 0.50f) < 1e-6f);
    assert(fabsf(dualsense_speaker_duck_for(DS_SPEAKER_FOCUSED, true,  false, DS_DUCK_CATB)   - 0.25f) < 1e-6f);
    assert(fabsf(dualsense_speaker_duck_for(DS_SPEAKER_FOCUSED, true,  false, DS_DUCK_SENSOR) - 0.12f) < 1e-6f);
    // Cat A (DS_DUCK_NONE) always keeps main speakers at 0 dB (1.0)
    assert(fabsf(dualsense_speaker_duck_for(DS_SPEAKER_LAYERED, true,  false, DS_DUCK_NONE)   - 1.00f) < 1e-6f);
    assert(fabsf(dualsense_speaker_duck_for(DS_SPEAKER_FOCUSED, true,  false, DS_DUCK_NONE)   - 1.00f) < 1e-6f);
    // Headset / default playback safety guard & inactive USB speaker always return 1.0
    assert(fabsf(dualsense_speaker_duck_for(DS_SPEAKER_FOCUSED, true,  true,  DS_DUCK_SENSOR) - 1.00f) < 1e-6f);
    assert(fabsf(dualsense_speaker_duck_for(DS_SPEAKER_FOCUSED, false, false, DS_DUCK_CATB)   - 1.00f) < 1e-6f);
    printf("[PASS] 6. Main-speaker ducking factors (Off=1.0, Layered=0.5, Focused CatB=0.25, Sensor=0.12, CatA/Headset=1.0)\n");
}

// ---- 7. Zelda RGB Lightbar Priority Stack + Exhausted Stamina Flash + Champions + Bullet Time + Health Mode + Throttle
static void test_led_priority_and_ratelimit(void) {
    uint64_t ts[DS_GLOW_COUNT] = {0};
    float str[DS_GLOW_COUNT] = {0};
    uint8_t rgb[3];
    uint64_t now = 5000000000ull;  // 5.0 s

    // 9. Default Ambient: Link Classic Hero Green {20, 215, 55} in play, softly dimmed {8, 70, 20} in pause/menu
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, false, false, false, 40, 40, ts, str, now);
    assert(rgb[0] == 20 && rgb[1] == 215 && rgb[2] == 55);
    // Initial 3-heart save at full HP (12/12) MUST stay Link Classic Hero Green (NOT false Low HP red!)
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, false, false, false, 12, 12, ts, str, now);
    assert(rgb[0] == 20 && rgb[1] == 215 && rgb[2] == 55);
    // Paused / menu: softly dimmed Link Green
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, false, false, false, false, 40, 40, ts, str, now);
    assert(rgb[0] == 8 && rgb[1] == 70 && rgb[2] == 20);

    // 8. Rain Cool Blue-Teal & Combat Warm Amber override Ambient Green
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, rain_rgb, false, false, 40, 40, ts, str, now);
    assert(rgb[0] == 20 && rgb[1] == 125 && rgb[2] == 195);
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, false, true, false, 40, 40, ts, str, now);
    assert(rgb[0] == 195 && rgb[1] == 95 && rgb[2] == 25);

    // 7. Blood Moon Crimson Breath overrides Rain/Combat (peak of 0.45 Hz sine at t = 0.555555s)
    uint64_t bm_peak = 555555555ull;
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, rain_rgb, true, true, 40, 40, ts, str, bm_peak);
    assert(rgb[0] > 195 && rgb[1] < 20 && rgb[2] < 30);

    // 6. Runes (Magnesis magenta, Stasis gold) & Sheikah Sensor blink override Blood Moon
    ts[DS_GLOW_MAGNESIS] = bm_peak; str[DS_GLOW_MAGNESIS] = 1.0f;
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, false, false, true, 40, 40, ts, str, bm_peak);
    assert(rgb[0] > 240 && rgb[1] < 45 && rgb[2] > 135);
    ts[DS_GLOW_SENSOR] = bm_peak; str[DS_GLOW_SENSOR] = 1.0f;
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, false, false, true, 40, 40, ts, str, bm_peak);
    assert(rgb[0] < 15 && rgb[1] > 200 && rgb[2] > 240);

    // 5b. Exhausted Stamina Touchpad RGB Lightbar 3 Hz Vivid Amber-Gold (#FFB800) overrides Ambient/BloodMoon/Runes/Sensor!
    // At 3 Hz: sin(2*pi*3*t) = +1 at t = 83.333333 ms ({255, 184, 0}), sin = -1 at t = 250.000 ms ({70, 42, 0})
    uint64_t exh_t0 = 1000000000ull;  // 1.0 s
    uint64_t exh_hi = exh_t0 + 83333333ull;
    uint64_t exh_lo = exh_t0 + 250000000ull;
    ts[DS_GLOW_EXHAUSTED] = exh_t0; str[DS_GLOW_EXHAUSTED] = 1.0f;
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, false, false, true, 40, 40, ts, str, exh_hi);
    assert(rgb[0] > 220 && rgb[1] >= 150 && rgb[2] == 0);   // Vivid Amber-Gold {255, 184, 0}, ZERO red confusion!
    assert(rgb[0] >= 253 && rgb[1] >= 182 && rgb[1] <= 186 && rgb[2] == 0);
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, false, false, true, 40, 40, ts, str, exh_lo);
    assert(rgb[0] >= 68 && rgb[0] <= 72 && rgb[1] >= 40 && rgb[1] <= 44 && rgb[2] == 0);  // Warm dark amber {70, 42, 0}!

    // 5. Low HP 900 ms Pure Blood-Red (#FF0000) Lub-Dub Heartbeat overrides Exhausted Stamina & Sensor in Dynamic mode!
    uint64_t hp_base = MS(900) * 2ull;  // 1800 ms (phase = 0 ms)
    uint64_t hp_lub  = hp_base + MS(45);   // Beat 1 peak (~45 ms)
    uint64_t hp_gap  = hp_base + MS(155);  // Gap (130..185 ms)
    uint64_t hp_dub  = hp_base + MS(235);  // Beat 2 peak (~235 ms, ~0.78x)
    uint64_t hp_rest = hp_base + MS(550);  // Quiet rest (320..900 ms, ~0.16)
    ts[DS_GLOW_EXHAUSTED] = hp_base; str[DS_GLOW_EXHAUSTED] = 1.0f;
    uint8_t rgb_lub[3], rgb_gap[3], rgb_dub[3], rgb_rest[3];
    ds_lightbar_compute(rgb_lub,  DS_LIGHTBAR_DYNAMIC, true, false, false, false, 12, 40, ts, str, hp_lub);
    ds_lightbar_compute(rgb_gap,  DS_LIGHTBAR_DYNAMIC, true, false, false, false, 12, 40, ts, str, hp_gap);
    ds_lightbar_compute(rgb_dub,  DS_LIGHTBAR_DYNAMIC, true, false, false, false, 12, 40, ts, str, hp_dub);
    ds_lightbar_compute(rgb_rest, DS_LIGHTBAR_DYNAMIC, true, false, false, false, 12, 40, ts, str, hp_rest);
    assert(rgb_lub[0] > 220 && rgb_lub[1] == 0 && rgb_lub[2] == 0);
    assert(rgb_dub[0] > 180 && rgb_dub[0] < rgb_lub[0] && rgb_dub[1] == 0 && rgb_dub[2] == 0);
    assert(rgb_gap[0] < 60  && rgb_gap[1] == 0 && rgb_gap[2] == 0);
    assert(rgb_rest[0] >= 38 && rgb_rest[0] <= 45 && rgb_rest[1] == 0 && rgb_rest[2] == 0);
    // Initial 3-heart save: 12/12, 9/12 (2.25/3), 8/12 (2/3), 6/12 (1.5/3) stay Hero Green!
    // Only <= 4/12 (<= 1.0/3 heart, <= 34%) triggers Low HP pure blood-red!
    uint64_t hp_peak = hp_lub;
    ts[DS_GLOW_EXHAUSTED] = 0;
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, false, false, false, 9, 12, ts, str, hp_peak);
    assert(rgb[0] == 20 && rgb[1] == 215 && rgb[2] == 55);
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, false, false, false, 8, 12, ts, str, hp_peak);
    assert(rgb[0] == 20 && rgb[1] == 215 && rgb[2] == 55);
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, false, false, false, 4, 12, ts, str, hp_peak);
    assert(rgb[0] > 220 && rgb[1] == 0 && rgb[2] == 0);

    // 4. Bullet Time Ice-Cyan {70, 245, 255} overrides Low HP & Exhausted Stamina
    ts[DS_GLOW_SLOWMO] = hp_peak; str[DS_GLOW_SLOWMO] = 1.0f;
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, false, false, false, 4, 40, ts, str, hp_peak);
    assert(rgb[0] == 70 && rgb[1] == 245 && rgb[2] == 255);

    // 3. All 4 Champion Abilities override Bullet Time & Low HP & Exhausted Stamina (most recent wins!)
    ts[DS_GLOW_REVALI] = hp_peak + MS(10); str[DS_GLOW_REVALI] = 1.0f;
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, false, false, false, 4, 40, ts, str, hp_peak + MS(10));
    assert(rgb[0] == 30 && rgb[1] == 250 && rgb[2] == 170);   // Revali: Wind Emerald-Cyan

    ts[DS_GLOW_DARUK] = hp_peak + MS(20); str[DS_GLOW_DARUK] = 1.0f;
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, false, false, false, 4, 40, ts, str, hp_peak + MS(20));
    assert(rgb[0] == 255 && rgb[1] == 80 && rgb[2] == 10);    // Daruk: Fiery Goron Orange-Red

    ts[DS_GLOW_URBOSA] = hp_peak + MS(30); str[DS_GLOW_URBOSA] = 1.0f;
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, false, false, false, 4, 40, ts, str, hp_peak + MS(30));
    assert(rgb[0] == 255 && rgb[1] == 220 && rgb[2] == 15);   // Urbosa: Electric Lightning Gold

    ts[DS_GLOW_MIPHA] = hp_peak + MS(40); str[DS_GLOW_MIPHA] = 1.0f;
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, false, false, false, 4, 40, ts, str, hp_peak + MS(40));
    assert(rgb[0] == 55 && rgb[1] == 225 && rgb[2] == 255);   // Mipha: Healing Aqua Cyan

    // 2. Perfect Parry / Flurry Dodge Cyan-White overrides Champion Abilities
    ts[DS_GLOW_PARRY] = hp_peak + MS(50); str[DS_GLOW_PARRY] = 1.0f;
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, false, false, false, 4, 40, ts, str, hp_peak + MS(50));
    assert(rgb[0] == 180 && rgb[1] == 250 && rgb[2] == 255);

    // 1. Hurt Vivid Red Flash {255, 0, 0} overrides EVERYTHING (holds full red for 220 ms, decays smoothly over 450 ms!)
    uint64_t hurt_t0 = hp_peak + MS(60);
    ts[DS_GLOW_HURT] = hurt_t0; str[DS_GLOW_HURT] = 1.0f;
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, false, false, false, 40, 40, ts, str, hurt_t0);
    assert(rgb[0] == 255 && rgb[1] == 0 && rgb[2] == 0);      // t = 0 ms: FULL bright red
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, false, false, false, 40, 40, ts, str, hurt_t0 + MS(200));
    assert(rgb[0] == 255 && rgb[1] == 0 && rgb[2] == 0);      // t = 200 ms (within 220 ms hold): STILL full bright red!
    memset(ts, 0, sizeof ts);
    ts[DS_GLOW_HURT] = hurt_t0; str[DS_GLOW_HURT] = 1.0f;
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, false, false, false, 40, 40, ts, str, hurt_t0 + MS(445));
    assert(rgb[0] > 60 && rgb[0] < 200 && rgb[1] > 100);      // t = 445 ms: smoothly decaying back toward Hero Green
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, false, false, false, 40, 40, ts, str, hurt_t0 + MS(680));
    assert(rgb[0] == 20 && rgb[1] == 215 && rgb[2] == 55);    // t = 680 ms: completely back to Link Classic Hero Green!

    // Health lightbar mode: green (>60%), yellow (<=60%), 900 ms pure blood-red lub-dub (Low HP), plus Hurt & Amber-Gold Exhausted
    memset(ts, 0, sizeof ts);
    ds_lightbar_compute(rgb, DS_LIGHTBAR_HEALTH, true, false, false, false, 36, 40, ts, str, now);
    assert(rgb[0] == 20 && rgb[1] == 215 && rgb[2] == 55);    // green (>60%)
    ds_lightbar_compute(rgb, DS_LIGHTBAR_HEALTH, true, false, false, false, 12, 12, ts, str, now);
    assert(rgb[0] == 20 && rgb[1] == 215 && rgb[2] == 55);    // initial 3/3 full health stays Link Green!
    ds_lightbar_compute(rgb, DS_LIGHTBAR_HEALTH, true, false, false, false, 18, 40, ts, str, now);
    assert(rgb[0] == 240 && rgb[1] == 185 && rgb[2] == 20);   // yellow (45%)
    ds_lightbar_compute(rgb, DS_LIGHTBAR_HEALTH, true, false, false, false, 8, 12, ts, str, hp_lub);
    assert(rgb[0] == 20 && rgb[1] == 215 && rgb[2] == 55);    // 8/12 (66.7%) stays Link Green, NOT false Low HP!
    ds_lightbar_compute(rgb, DS_LIGHTBAR_HEALTH, true, false, false, false, 4, 12, ts, str, hp_lub);
    assert(rgb[0] > 220 && rgb[1] == 0 && rgb[2] == 0);       // 4/12 (1/3 heart = 33.3%) triggers pure blood-red lub-dub!
    ds_lightbar_compute(rgb, DS_LIGHTBAR_HEALTH, true, false, false, false, 4, 40, ts, str, hp_dub);
    assert(rgb[0] > 180 && rgb[1] == 0 && rgb[2] == 0);       // pure blood-red Beat 2 (10%)
    ts[DS_GLOW_EXHAUSTED] = exh_t0; str[DS_GLOW_EXHAUSTED] = 1.0f;
    ds_lightbar_compute(rgb, DS_LIGHTBAR_HEALTH, true, false, false, false, 36, 40, ts, str, exh_hi);
    assert(rgb[0] > 220 && rgb[1] >= 150 && rgb[2] == 0);     // Vivid Amber-Gold Exhausted flash overlays healthy green in Health mode!

    // 50 ms LED rate-limiting & dirty delta check
    uint8_t base[3] = {10, 50, 150}, tiny[3] = {12, 51, 152}, big[3] = {10, 50, 156};
    assert(ds_should_send_led(base, 0x05, 0, base, 0x05, 0, MS(100), 0, false));        // first send always allowed
    assert(!ds_should_send_led(big, 0x05, 0, base, 0x05, 0, MS(149), MS(100), true));  // < 50 ms blocked!
    assert(!ds_should_send_led(tiny, 0x05, 0, base, 0x05, 0, MS(160), MS(100), true)); // |dR|+|dG|+|dB| = 5 < 6 blocked!
    assert(ds_should_send_led(big, 0x05, 0, base, 0x05, 0, MS(150), MS(100), true));   // >= 50 ms & delta=6 allowed!
    assert(ds_should_send_led(base, 0x07, 0, base, 0x05, 0, MS(150), MS(100), true));  // player LED changed allowed!
    assert(ds_should_send_led(base, 0x05, 2, base, 0x05, 0, MS(150), MS(100), true));  // mute LED changed allowed!

    printf("[PASS] 7. Zelda RGB priority stack (Hurt>Parry>4Champions>BulletTime>LowHP>Exhausted3Hz>Sensor/Runes>BloodMoon>Rain/Combat>HeroGreen)\n");
}

// ---- 8. Audit Regression: hid_submit partial-packet merging (High #3)
static void test_hid_submit_merge(void) {
    SDL_Gamepad *pad = (SDL_Gamepad *)(uintptr_t)0xBEEF;
    dualsense_reset();
    hid_flush();

    // Prime worker with a blocking first packet so two subsequent partial packets coalesce in hreq_spec before dequeue!
    DsHidPacketSpec primer;
    memset(&primer, 0, sizeof primer);
    primer.set_player_leds = true;
    primer.player_leds = 0x04;

    pthread_mutex_lock(&mock_hid_lock);
    mock_hid_hold = true;
    mock_hid_entered = false;
    mock_effect_count = 0;
    mock_led_count = 0;
    memset(mock_led_rgb, 0, sizeof mock_led_rgb);
    pthread_mutex_unlock(&mock_hid_lock);

    hid_submit(pad, &primer);

    pthread_mutex_lock(&mock_hid_lock);
    while (!mock_hid_entered) pthread_cond_wait(&mock_hid_cond, &mock_hid_lock);
    pthread_mutex_unlock(&mock_hid_lock);

    // While hid_worker is blocked in SDL_SendGamepadEffect on `primer`, submit:
    //   1) Trigger release (R2=0x05, L2=0x05) + USB speaker routing (r[7]=0x30, vol=80)
    //   2) Immediately followed by an LED-only update (RGB=(10,200,255), player_leds=0x15)
    DsHidPacketSpec trig_spk;
    memset(&trig_spk, 0, sizeof trig_spk);
    trig_spk.set_triggers = true;
    trig_off(trig_spk.right_trig);
    trig_off(trig_spk.left_trig);
    trig_spk.set_audio = true;
    trig_spk.speaker_enable = true;
    trig_spk.speaker_volume = 80;

    DsHidPacketSpec led_only;
    memset(&led_only, 0, sizeof led_only);
    led_only.set_lightbar = true;
    led_only.rgb[0] = 10; led_only.rgb[1] = 200; led_only.rgb[2] = 255;
    led_only.set_player_leds = true;
    led_only.player_leds = 0x15;

    hid_submit(pad, &trig_spk);
    hid_submit(pad, &led_only);

    // Release the worker and wait for flush:
    //   - RGB MUST go through SDL_SetGamepadLED(pad, 10, 200, 255)
    //   - Effect packet MUST preserve R2=0x05, L2=0x05, speaker r[7]=0x30, player LEDs 0x15|0x20,
    //     and MUST carry the same lightbar color as SDL_SetGamepadLED.
    pthread_mutex_lock(&mock_hid_lock);
    mock_hid_hold = false;
    pthread_cond_broadcast(&mock_hid_cond);
    pthread_mutex_unlock(&mock_hid_lock);
    hid_flush();

    assert(mock_effect_count == 2);                   // primer + ONE merged effect packet!
    assert(mock_led_count == 1);
    assert(mock_led_rgb[0] == 10 && mock_led_rgb[1] == 200 && mock_led_rgb[2] == 255);
    assert((mock_last_effect[0] & 0x02u) == 0);       // UseRumbleNotHaptics still NEVER set!
    assert((mock_last_effect[1] & 0x04u) == 0x04u);   // Combined HID effect packet ALSO carries RGB lightbar!
    assert(mock_last_effect[44] == 10 && mock_last_effect[45] == 200 && mock_last_effect[46] == 255);
    assert((mock_last_effect[0] & (0x04u | 0x08u | 0x20u | 0x80u)) == (0x04u | 0x08u | 0x20u | 0x80u));
    assert(mock_last_effect[10] == 0x05 && mock_last_effect[21] == 0x05);  // triggers 0x05 NOT lost!
    assert(mock_last_effect[7] == 0x30 && mock_last_effect[37] == 0x00);   // speaker routing (0 dB preamp) NOT lost!
    assert(mock_last_effect[43] == (0x15u | 0x20u));

    printf("[PASS] 8. hid_submit merge delivers RGB via SDL_SetGamepadLED + combined HID effect & preserves R2=0x05 + speaker r[7]=0x30 + PLEDs\n");
}

// ---- 9. Audit Regression: within_ns cross-thread timestamp wraparound safety (High #5)
static void test_within_ns_wraparound(void) {
    assert(!within_ns(1000, 0, 500));                    // ts == 0 -> false
    assert(within_ns(1000, 1000, 500));                  // now == ts -> true
    assert(within_ns(1000, 1050, 500));                  // now < ts (other thread stamped slightly later!) -> true!
    assert(within_ns(100, UINT64_MAX, 500));             // extreme now < ts -> never underflows!
    assert(within_ns(1499, 1000, 500));                  // within window -> true
    assert(!within_ns(1500, 1000, 500));                 // at/past boundary -> false
    assert(!within_ns(5000, 1000, 500));                 // expired -> false
    printf("[PASS] 9. within_ns wraparound safety (now < ts returns true, ts == 0 false, exact age boundary)\n");
}

// ---- 10. Audit Regression: single-shot Flurry Rush dodge & Perfect Guard parry consumption (High #6)
static void test_flurry_and_parry_single_shot(void) {
    dualsense_reset();
    g_settings.dualsense_haptics = true;
    g_settings.dualsense_ambient_haptics = true;
    g_now_ns = 30000000000ull;
    dualsense_fx_enable(true, true);
    dualsense_fx_set_scene(DS_CLEAR);

    // Clear any stale speaker/FX slots and simulate a Perfect Dodge followed by 140 ticks of DS_TE_SLOWMO (200 Hz * 700 ms)
    dualsense_note_dodge();
    for (int i = 0; i < 140; i++) {
        g_now_ns += MS(4);
        dualsense_trigger_event(DS_TE_SLOWMO, 0);
    }
    // Check that g_dodge_ns was atomically consumed to 0 after the FIRST cue
    assert(atomic_load(&g_dodge_ns) == 0);
    // Render 480 samples at 48 kHz; single impact should have been queued (NOT 32 saturated slots!).
    // Verify at least 1 slot was rendered AND slots aren't saturated: we can spawn 30 more impacts cleanly!
    float l[64] = {0}, r[64] = {0};
    dualsense_fx_render(l, r, 64, 48000.0, 1.0f);
    double e_first = 0.0;
    for (int i = 0; i < 64; i++) e_first += (double)l[i] * l[i] + (double)r[i] * r[i];
    assert(e_first > 1e-4);
    // Because only 1 slot was used by Flurry Rush (not 32!), 31 slots are still free. Check via second dodge after render:
    // If 32 slots had been saturated, dualsense_fx_impact would fail silently on slot_take(); with single-shot, 30 more fit!
    dualsense_note_guard_just();
    bump_duck_state(true, false, DS_SPEAKER_LAYERED);
    spk_clear_slots();
    for (int i = 0; i < 10; i++) {
        g_now_ns += MS(20);
        dualsense_trigger_event(DS_TE_GUARD, 2);
    }
    assert(atomic_load(&g_guard_just_ns) == 0);
    // Exactly ONE speaker parry slot should have been enqueued out of 10 DS_TE_GUARD events!
    int active_spk = 0;
    for (int i = 0; i < SPK_SLOTS; i++)
        if (atomic_load(&g_spk_slots[i].state) != 0) active_spk++;
    assert(active_spk == 1);
    bump_duck_state(false, false, DS_SPEAKER_LAYERED);
    dualsense_reset();

    printf("[PASS] 10. Single-shot Flurry Rush (140x DS_TE_SLOWMO -> 1 cue) & Perfect Guard (10x DS_TE_GUARD -> 1 clang)\n");
}

// ---- 11. Audit Regression: Left-handed bow (bow_on_left) draw & #1676 release clearing L2 (High #7)
static void test_left_handed_bow_and_1676(void) {
    SDL_Gamepad *pad = (SDL_Gamepad *)(uintptr_t)0xD00D;
    dualsense_reset();
    g_settings.dualsense_haptics = true;
    g_settings.adaptive_triggers = true;
    g_settings.dualsense_speaker_mode = DS_SPEAKER_LAYERED;
    g_now_ns = 40000000000ull;

    dualsense_frame(false);
    dualsense_bind_triggers(PADB_LTRIGGER, ACT_NONE, PADB_RTRIGGER, ACT_NONE, false);
    dualsense_bow_state(DS_BOW_DRAW, g_now_ns);
    tpulled[0] = true;   // Physical L2 pulled (left-handed bow!)
    tpulled[1] = false;  // Physical R2 untouched!

    dualsense_update(pad, true, TENSION_LEFT);
    hid_flush();
    assert(mock_last_effect[21] == 0x21);  // L2 has continuous 0x21 bowstring tension!
    assert(mock_last_effect[10] == 0x05);  // R2 is idle shield (0x05), NOT gun click!
    assert(tsent.press[0] == PULL(TRIG_PRESS_PCT));
    assert(tsent.press[1] == PULL(TRIG_PRESS_PCT));

    // Arrow fires / bow breaks (#1676): bow_tension() passes TENSION_NONE, while bow_on_left stays true!
    g_now_ns += MS(15);
    dualsense_bow_state(DS_BOW_SHOT, g_now_ns);
    dualsense_update(pad, true, TENSION_NONE);
    hid_flush();
    assert(mock_last_effect[21] == 0x05);  // Physical L2 MUST immediately clear to 0x05!
    assert((mock_last_effect[0] & 0x02u) == 0);

    dualsense_pad_closed(pad);
    printf("[PASS] 11. Left-handed bow (bow_on_left=true): L2 draws (0x21) & #1676 release clears L2 (0x05) with TENSION_NONE\n");
}

// ---- 12. Audit Regression: dualsense_reset full teardown (Critical #1) & speaker-only legacy rumble (Critical #2)
static void test_reset_and_speaker_only_rumble(void) {
    SDL_Gamepad *pad = (SDL_Gamepad *)(uintptr_t)0xF00D;
    dualsense_reset();
    g_now_ns = 50000000000ull;

    // Critical #2: Default / speaker-only mode (dualsense_haptics = false, rumble = true, speaker = layered)
    // MUST open USB 4-ch stream for speaker AND return false so SDL_RumbleGamepad legacy rumble is NOT silenced!
    g_settings.rumble = true;
    g_settings.dualsense_haptics = false;
    g_settings.dualsense_speaker_mode = DS_SPEAKER_LAYERED;
    dualsense_frame(false);
    bool suppress = dualsense_update(pad, true, TENSION_NONE);
    hid_flush();
    assert(mock_audio_cb != NULL);          // USB 4-ch stream IS open for speaker
    assert(!suppress);                      // SDL legacy rumble is NOT silenced!
    assert(!dualsense_is_hd_active(pad));   // HD VCM haptics are off
    assert(mock_last_effect[7] == 0x30);    // Built-in speaker IS routed on USB Ch 2

    // Turn HD haptics on, enqueue speaker slot, enable rain, and draw bow -> then trigger dualsense_reset() (in-place reboot)!
    g_settings.dualsense_haptics = true;
    g_now_ns += MS(20);
    dualsense_frame(false);
    dualsense_bow_state(DS_BOW_DRAW, g_now_ns);
    tpulled[1] = true;
    suppress = dualsense_update(pad, true, TENSION_RIGHT);
    hid_flush();
    assert(suppress && dualsense_is_hd_active(pad) && hd_live);
    assert(mock_last_effect[10] == 0x21 && spk_sent_on);
    dualsense_speaker_tactile(DS_SPK_TACTILE_PARRY, 0.8f);
    dualsense_speaker_set_rain(0.5f, 0.8f, true);
    uint32_t epoch_before = dualsense_speaker_duck_epoch();

    // Critical #1: dualsense_reset() MUST stop USB/BT, clear slots & rain, bump duck epoch, and synchronously flush 0x05 + spk off!
    dualsense_reset();
    assert(!hd_live);
    assert(usb_stream == NULL && mock_audio_cb == NULL);
    assert(!bt_is_confirmed(pad) && !atomic_load(&bt_want));
    assert(!atomic_load(&g_spk_hw_active));
    assert(dualsense_speaker_duck_epoch() != epoch_before);
    for (int i = 0; i < SPK_SLOTS; i++) assert(atomic_load(&g_spk_slots[i].state) == 0);
    assert(!atomic_load(&g_spk_rain_active));
    assert(dualsense_fx_weather(g_now_ns) == DS_PAUSED);
    assert(!tsent_valid && !spk_sent_on);
    assert((mock_last_effect[0] & (0x04u | 0x08u | 0x20u | 0x80u)) == (0x04u | 0x08u | 0x20u | 0x80u));
    assert(mock_last_effect[10] == 0x05 && mock_last_effect[21] == 0x05);  // triggers released synchronously!
    assert(mock_last_effect[5] == 0x00 && mock_last_effect[7] == 0x00 && mock_last_effect[37] == 0x00);  // speaker off!
    assert((mock_last_effect[0] & 0x02u) == 0);

    dualsense_pad_closed(pad);
    printf("[PASS] 12. Speaker-only mode preserves SDL rumble (Critical #2) & dualsense_reset tears down cleanly (Critical #1)\n");
}

// ---- 13. Real-Hardware Playtest Fixes: Zero Mechanical Gear Clacking + SDL_SetGamepadLED + SlowMo + Exhausted Flash
static void test_no_trigger_clack_and_live_leds(void) {
    SDL_Gamepad *pad = (SDL_Gamepad *)(uintptr_t)0xA11CE;
    dualsense_reset();
    g_settings.rumble = true;
    g_settings.dualsense_haptics = true;
    g_settings.adaptive_triggers = true;
    g_settings.dualsense_speaker_mode = DS_SPEAKER_LAYERED;
    g_settings.dualsense_lightbar = DS_LIGHTBAR_DYNAMIC;
    g_settings.dualsense_player_leds = DS_PLED_CHAMPIONS;

    // Every rapid/rhythmic event MUST leave unheld triggers strictly 0x05 (ZERO 0x26/0x23/0x27 mechanical clacking!)
    g_now_ns = 60000000000ull;
    tpulled[0] = tpulled[1] = false;
    static const int clack_events[] = {
        DS_TE_CLIMB, DS_TE_SWIM, DS_TE_LOCKON, DS_TE_GALLOP, DS_TE_TICK,
        DS_TE_HURT, DS_TE_BLAST, DS_TE_DANGER, DS_TE_SHOCK, DS_TE_SURF,
    };
    for (size_t i = 0; i < sizeof clack_events / sizeof *clack_events; i++) {
        dualsense_trigger_event(clack_events[i], 3);
        Triggers tr;
        trig_choose(&tr, true, TENSION_NONE, false, g_now_ns);
        assert(tr.l[0] == 0x05 && tr.r[0] == 0x05);
    }

    // Magnesis holding: steady smooth 0x21 low resistance {0,0,1,1,2,2,2,3,3,3} (NO buzzing 0x27!)
    dualsense_trigger_event(DS_TE_MAGNE, 0);
    Triggers mtr;
    trig_choose(&mtr, true, TENSION_NONE, false, g_now_ns);
    assert(mtr.l[0] == 0x05 && mtr.r[0] == 0x05);
    magnet_held = true;
    trig_choose(&mtr, true, TENSION_NONE, false, g_now_ns);
    uint8_t expect_magne[11];
    static const uint8_t k_exp_m[10] = {0, 0, 1, 1, 2, 2, 2, 3, 3, 3};
    trig_zones(expect_magne, k_exp_m);
    assert(mtr.l[0] == 0x21 && mtr.r[0] == 0x21);
    assert(memcmp(mtr.l, expect_magne, 11) == 0 && memcmp(mtr.r, expect_magne, 11) == 0);

    // Shield hold & block hit: smooth 0x21 hold when ZL pressed, firmer 0x21 brace on DS_TE_GUARD, 0x05 on release
    g_now_ns += MS(200);  // expire Magnesis
    magnet_held = false;
    tpulled[0] = true;
    Triggers sh_hold, sh_brace, sh_rel;
    trig_choose(&sh_hold, true, TENSION_NONE, false, g_now_ns);
    assert(sh_hold.l[0] == 0x05);
    guard_raised = true;
    trig_choose(&sh_hold, true, TENSION_NONE, false, g_now_ns);
    assert(sh_hold.l[0] == 0x21 && sh_hold.r[0] == 0x05);
    dualsense_trigger_event(DS_TE_GUARD, 2);
    trig_choose(&sh_brace, true, TENSION_NONE, false, g_now_ns);
    assert(sh_brace.l[0] == 0x21 && memcmp(sh_brace.l, sh_hold.l, 11) != 0);
    tpulled[0] = false;
    trig_choose(&sh_rel, true, TENSION_NONE, false, g_now_ns);
    assert(sh_rel.l[0] == 0x05 && sh_rel.r[0] == 0x05);

    // End-to-end live SDL_SetGamepadLED + 5-LED Bullet Time wave + Exhausted Stamina lightbar flash + Mute LED OFF!
    dualsense_reset();
    g_now_ns = 70000000000ull;  // 70.0 s
    mock_led_count = 0;
    memset(mock_led_rgb, 0, sizeof mock_led_rgb);
    memset(mock_last_effect, 0, sizeof mock_last_effect);
    dualsense_frame(false);
    dualsense_update(pad, true, TENSION_NONE);
    hid_flush();
    // Default exploring color sent via SDL_SetGamepadLED MUST be Link Classic Hero Green {20, 215, 55}!
    assert(mock_led_count >= 1);
    assert(mock_led_rgb[0] == 20 && mock_led_rgb[1] == 215 && mock_led_rgb[2] == 55);
    assert((mock_last_effect[1] & 0x01u) == 0);  // Mic mute LED NOT touched!

    // Exhausted Stamina: flashes touchpad RGB lightbar vivid Amber-Gold (#FFB800) at 3 Hz peak (NO mic mute LED!)
    dualsense_exhausted();
    g_now_ns += 83333333ull;  // 3 Hz peak (+83.3 ms -> > 50 ms throttle!)
    dualsense_frame(false);
    dualsense_update(pad, true, TENSION_NONE);
    hid_flush();
    assert(mock_led_rgb[0] > 220 && mock_led_rgb[1] >= 150 && mock_led_rgb[2] == 0);
    assert((mock_last_effect[1] & 0x01u) == 0);  // Mic mute LED STILL untouched (OFF)!

    // Bullet Time: RGB switches to Ice-Cyan {70, 245, 255} AND 5 white Player LEDs pulse 0x04 -> 0x0E -> 0x1F -> 0x0E!
    g_now_ns = 71000000000ull;  // aligned to 0 ms mod 500 ms -> wave[0] == 0x04
    dualsense_trigger_event(DS_TE_SLOWMO, 0);
    dualsense_frame(false);
    dualsense_update(pad, true, TENSION_NONE);
    hid_flush();
    assert(mock_led_rgb[0] == 70 && mock_led_rgb[1] == 245 && mock_led_rgb[2] == 255);
    // Advance 125 ms -> wave[1] == 0x0E, then +125 ms -> wave[2] == 0x1F
    g_now_ns += MS(125);
    dualsense_trigger_event(DS_TE_SLOWMO, 0);
    dualsense_frame(false);
    dualsense_update(pad, true, TENSION_NONE);
    hid_flush();
    assert(mock_last_effect[43] == (0x0Eu | 0x20u));
    g_now_ns += MS(125);
    dualsense_trigger_event(DS_TE_SLOWMO, 0);
    dualsense_frame(false);
    dualsense_update(pad, true, TENSION_NONE);
    hid_flush();
    assert(mock_last_effect[43] == (0x1Fu | 0x20u));

    // Hurt (even 1 quarter-heart!): overrides Bullet Time with full bright red {255, 0, 0} via SDL_SetGamepadLED!
    g_now_ns += MS(60);
    dualsense_hurt(1);
    dualsense_frame(false);
    dualsense_update(pad, true, TENSION_NONE);
    hid_flush();
    assert(mock_led_rgb[0] == 255 && mock_led_rgb[1] == 0 && mock_led_rgb[2] == 0);

    dualsense_pad_closed(pad);
    printf("[PASS] 13. Zero trigger clacking (climb/swim/lockon/gallop/etc=0x05), smooth Magnesis/Shield 0x21, live SDL_SetGamepadLED + SlowMo wave + Amber-Gold Exhausted flash\n");
}

// ---- 14. Low HP (Pure Blood-Red Lub-Dub + Synced VCM + Speaker HeartAlert) vs Exhausted Stamina (Amber-Gold 3 Hz + Panting VCM + VCM-Only Refill Snap)
static void test_low_hp_vs_exhausted_linkages(void) {
    // 1. Low HP trigger boundary checks (BotW critical rule: cur <= 12 && cur/max <= 0.34f!)
    assert(!ds_is_low_hp(false, 4, 12));   // not in play -> false
    assert(!ds_is_low_hp(true,  0, 12));   // 0 HP -> false
    assert(!ds_is_low_hp(true, 12, 12));   // 3/3 full save -> Link Green!
    assert(!ds_is_low_hp(true,  9, 12));   // 2.25/3 hearts (75%) -> NOT Low HP!
    assert(!ds_is_low_hp(true,  8, 12));   // 2/3 hearts (66.7%) -> NOT Low HP!
    assert(!ds_is_low_hp(true,  6, 12));   // 1.5/3 hearts (50%) -> NOT Low HP!
    assert( ds_is_low_hp(true,  4, 12));   // 1/3 heart (33.3%) -> Low HP!
    assert(!ds_is_low_hp(true,  6, 16));   // 1.5/4 hearts (37.5%) -> NOT Low HP!
    assert( ds_is_low_hp(true,  5, 16));   // 1.25/4 hearts (31.25%) -> Low HP!
    assert( ds_is_low_hp(true, 12, 40));   // 3/10 hearts (30%) -> Low HP!
    assert( ds_is_low_hp(true, 12, 60));   // 3/15 hearts (20%) -> Low HP!
    assert(!ds_is_low_hp(true, 16, 80));   // 4/20 hearts (> 12q) -> NOT Low HP!

    // 2. Low HP 900 ms lub-dub envelope shape: Beat 1 (0..130 ms, peak ~45 ms = 1.0), Gap (130..185 ms = 0),
    //    Beat 2 (185..320 ms, peak ~235 ms ~0.78), Rest (320..900 ms = 0 -> dark crimson 0.16)
    uint64_t t0 = MS(900) * 10ull;
    assert(ds_low_hp_lub_dub_env(t0 + MS(0))   < 0.01f);
    assert(ds_low_hp_lub_dub_env(t0 + MS(45))  > 0.99f);
    assert(ds_low_hp_lub_dub_env(t0 + MS(130)) < 0.01f);
    assert(ds_low_hp_lub_dub_env(t0 + MS(155)) == 0.0f);
    assert(ds_low_hp_lub_dub_env(t0 + MS(235)) > 0.77f && ds_low_hp_lub_dub_env(t0 + MS(235)) < 0.79f);
    assert(ds_low_hp_lub_dub_env(t0 + MS(320)) == 0.0f);
    assert(ds_low_hp_lub_dub_env(t0 + MS(600)) == 0.0f);

    // 3. Edge-triggered Low HP lub-dub VCM double-tap: strictly ONE Beat 1 + ONE Beat 2 per 900 ms cycle!
    DsLowHpVcmState hp_st = {0};
    int b1_cnt = 0, b2_cnt = 0;
    for (int ms = 0; ms < 1800; ms += 10) {
        int b = ds_low_hp_vcm_step(&hp_st, t0 + MS(ms), true);
        if (b == 1) {
            assert(ms % 900 < 130);
            b1_cnt++;
        } else if (b == 2) {
            assert(ms % 900 >= 185 && ms % 900 < 320);
            b2_cnt++;
        }
    }
    assert(b1_cnt == 2 && b2_cnt == 2);  // Exactly 2 cycles -> 2 lubs + 2 dubs!
    // Pausing / menu / unfocused stops & resets tracker
    assert(ds_low_hp_vcm_step(&hp_st, t0 + MS(1810), false) == 0);
    assert(!hp_st.active);

    // 4. Exhausted Stamina 3 Hz VCM panting micro-tap: strictly once per ~333 ms cycle, stops when inactive!
    DsExhaustedVcmState ex_st = {0};
    int pant_cnt = 0;
    for (int ms = 0; ms < 1000; ms += 10) {
        if (ds_exhausted_vcm_step(&ex_st, MS(1000) + MS(ms), true)) pant_cnt++;
    }
    assert(pant_cnt == 3);  // 3 Hz over 1000 ms -> strictly 3 taps!
    assert(!ds_exhausted_vcm_step(&ex_st, MS(2010), false) && !ex_st.active);

    // 5. Stamina exhaustion -> recovery -> refill transition (exhausted: true -> false at >= 95%):
    //    fires ONE crisp VCM-only refill snap and allocates ZERO speaker slots!
    dualsense_reset();
    g_settings.rumble = true;
    g_settings.dualsense_haptics = true;
    g_settings.dualsense_ambient_haptics = true;
    g_settings.dualsense_speaker_mode = DS_SPEAKER_LAYERED;
    dualsense_fx_enable(true, true);
    dualsense_fx_set_scene(DS_CLEAR);
    bump_duck_state(true, false, DS_SPEAKER_LAYERED);
    spk_clear_slots();

    DsStaminaTracker tr = {.max_stamina_seen = 1000.0f, .prev_stamina = -1.0f};
    bool exh = false, refilled = false;
    uint64_t ts_s = MS(5000);
    ds_stamina_update(&tr, true, 1000.0f, ts_s, &exh, &refilled);
    assert(!exh && !refilled);
    // Deplete to 0 -> exhausted latched
    ds_stamina_update(&tr, true, 0.0f, ts_s + MS(100), &exh, &refilled);
    assert(exh && !refilled);
    // Mid-recovery (50%, 90%) -> still exhausted, no refill snap yet
    ds_stamina_update(&tr, true, 500.0f, ts_s + MS(800), &exh, &refilled);
    assert(exh && !refilled);
    ds_stamina_update(&tr, true, 900.0f, ts_s + MS(1400), &exh, &refilled);
    assert(exh && !refilled);
    // Refill hits >= 95% after >= 500 ms -> exhausted: true -> false, refilled == true!
    ds_stamina_update(&tr, true, 955.0f, ts_s + MS(1600), &exh, &refilled);
    assert(!exh && refilled);
    // Trigger vital VCM handler with refilled == true and verify crisp 0.42f VCM snap AND 0 speaker slots!
    update_vital_vcm(ts_s + MS(1600), true, false, exh, refilled);
    float vl[1536] = {0}, vr[1536] = {0};
    dualsense_fx_render(vl, vr, 1536, 48000.0, 1.0f);  // 32 ms at 48 kHz
    double vcm_snap_e = 0.0;
    float vcm_snap_pk = 0.0f;
    for (int i = 0; i < 1536; i++) {
        assert(isfinite(vl[i]) && isfinite(vr[i]));
        vcm_snap_e += (double)vl[i] * vl[i] + (double)vr[i] * vr[i];
        if (fabsf(vl[i]) > vcm_snap_pk) vcm_snap_pk = fabsf(vl[i]);
    }
    assert(vcm_snap_e > 1e-2 && vcm_snap_pk > 0.34f && vcm_snap_pk <= 0.46f);
    // ZERO speaker slots may be allocated on stamina refill!
    for (int i = 0; i < SPK_SLOTS; i++) assert(atomic_load(&g_spk_slots[i].state) == 0);
    // Next frame stays non-exhausted and does NOT re-trigger refill snap
    ds_stamina_update(&tr, true, 1000.0f, ts_s + MS(1620), &exh, &refilled);
    assert(!exh && !refilled);

    // 6. Low HP lub-dub VCM pulse renders cleanly & yields to 0.45x within 220 ms of a footstep!
    dualsense_fx_note_step(0);
    update_vital_vcm(t0 + MS(10), true, true, false, false);  // Beat 1 without step (0.12f, 52 Hz, 34 ms)
    memset(vl, 0, sizeof vl); memset(vr, 0, sizeof vr);
    dualsense_fx_render(vl, vr, 1536, 48000.0, 1.0f);
    float pk_normal = 0.0f;
    for (int i = 0; i < 1536; i++) if (fabsf(vl[i]) > pk_normal) pk_normal = fabsf(vl[i]);
    assert(pk_normal > 0.08f && pk_normal <= 0.14f);
    // Now fire Beat 1 again in next cycle within 100 ms of a footstep -> peak drops to ~0.45x!
    dualsense_fx_note_step(t0 + MS(900));
    update_vital_vcm(t0 + MS(910), true, true, false, false);
    memset(vl, 0, sizeof vl); memset(vr, 0, sizeof vr);
    dualsense_fx_render(vl, vr, 1536, 48000.0, 1.0f);
    float pk_step = 0.0f;
    for (int i = 0; i < 1536; i++) if (fabsf(vl[i]) > pk_step) pk_step = fabsf(vl[i]);
    assert(pk_step > 0.02f && pk_step < pk_normal * 0.55f);

    // 7. dualsense_speaker_on_voice with Sys_HeartAlert_L / Sys_HeartAlert_S Category B keys:
    //    syncs DS_GLOW_LOW_LIFE & reports Layered (0.50) / Focused (0.25) ducking!
    int16_t fake_heart_l[16] = {0x5d0, 0x60, 0xea9, -1956, 0xe45, -1977, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    int16_t fake_heart_s[16] = {0x567, 0x87, 0xe94, -2028, 0xde9, -1930, 1, 2, 3, 4, 5, 6, 7, 8, 9, 11};
    g_spk_coefs[0] = (SpkCoefEntry){spk_coef_hash((const uint8_t *)fake_heart_l), DS_CLIP_HEART_L, DS_DUCK_CATB};
    g_spk_coefs[1] = (SpkCoefEntry){spk_coef_hash((const uint8_t *)fake_heart_s), DS_CLIP_HEART_S, DS_DUCK_CATB};
    atomic_store_explicit(&g_spk_ncoefs, 2, memory_order_release);
    atomic_store_explicit(&glow_ns[DS_GLOW_LOW_LIFE], 0, memory_order_release);
    g_now_ns = MS(9000);
    world_output = true;
    mock_cur_q = 9;
    dualsense_speaker_on_voice(0x1111, fake_heart_l);
    assert(!glow_ns[DS_GLOW_LOW_LIFE] && dualsense_speaker_voice_duck(0x1111) == 1);
    mock_cur_q = 4;
    dualsense_speaker_on_voice(0x1111, fake_heart_l);
    assert(atomic_load_explicit(&glow_ns[DS_GLOW_LOW_LIFE], memory_order_acquire) == g_now_ns);
    assert(fabsf(dualsense_speaker_voice_duck(0x1111) - 0.50f) < 1e-6f);  // Layered -6 dB
    g_settings.dualsense_speaker_mode = DS_SPEAKER_FOCUSED;
    assert(fabsf(dualsense_speaker_voice_duck(0x1111) - 0.25f) < 1e-6f);  // Focused -12 dB
    atomic_store_explicit(&glow_ns[DS_GLOW_LOW_LIFE], 0, memory_order_release);
    g_now_ns = MS(9200);
    dualsense_speaker_on_voice(0x2222, fake_heart_s);
    assert(atomic_load_explicit(&glow_ns[DS_GLOW_LOW_LIFE], memory_order_acquire) == g_now_ns);
    dualsense_speaker_drop_voice(0x1111);
    dualsense_speaker_drop_voice(0x2222);
    mock_cur_q = -1;
    atomic_store_explicit(&g_spk_ncoefs, 0, memory_order_release);
    bump_duck_state(false, false, DS_SPEAKER_LAYERED);
    g_settings.dualsense_speaker_mode = DS_SPEAKER_LAYERED;
    dualsense_reset();

    printf("[PASS] 14. Low HP pure blood-red lub-dub + synced VCM + HeartAlert sync vs Exhausted Amber-Gold 3 Hz + 3 Hz panting + VCM-only refill snap (0 spk slots)\n");
}

// ---- 15. Playtest Round-2 Regressions: USB LED Setup Reset + 500 ms Keepalive + Save-Load 5-LED Filter + Bow vs Bullet Time Curves + Lightning Flash
static void test_playtest_round2_fixes(void) {
    // 1. Sony USB LED-setup reset packet format (torvalds/linux hid-playstation.c:1710)
    uint8_t setup[47];
    ds_build_led_setup_packet(setup);
    assert((setup[0] & 0x02u) == 0);   // NEVER mute Ch 3-4 USB VCM!
    assert(setup[1]  == 0x08u);        // RELEASE_LEDS
    assert(setup[38] == 0x02u);        // LIGHTBAR_SETUP_CONTROL_ENABLE
    assert(setup[41] == 0x02u);        // LIGHTBAR_SETUP_LIGHT_OUT

    // 2. End-to-end USB pad open emits setup packet FIRST, then RGB + 500 ms USB-only keepalive (NOT on Bluetooth!)
    SDL_Gamepad *pad = (SDL_Gamepad *)(uintptr_t)0x5150;
    mock_conn = SDL_JOYSTICK_CONNECTION_WIRED;
    dualsense_reset();
    g_settings.dualsense_lightbar = DS_LIGHTBAR_DYNAMIC;
    g_settings.dualsense_player_leds = DS_PLED_CHAMPIONS;
    mock_setup_count = 0;
    mock_led_count = 0;
    mock_effect_count = 0;
    memset(mock_setup_effect, 0, sizeof mock_setup_effect);
    g_now_ns = MS(10000);
    dualsense_frame(false);
    dualsense_update(pad, true, TENSION_NONE);
    hid_flush();
    assert(mock_setup_count == 1);
    assert(mock_setup_effect[38] == 0x02u && mock_setup_effect[41] == 0x02u && mock_setup_effect[1] == 0x08u);
    assert(mock_led_count == 1 && mock_led_rgb[0] == 20 && mock_led_rgb[1] == 215 && mock_led_rgb[2] == 55);
    assert((mock_last_effect[1] & 0x04u) == 0x04u);
    assert(mock_last_effect[44] == 20 && mock_last_effect[45] == 215 && mock_last_effect[46] == 55);
    // At +300 ms (no color change): USB keepalive does NOT fire yet
    g_now_ns += MS(300);
    dualsense_frame(false);
    dualsense_update(pad, true, TENSION_NONE);
    hid_flush();
    assert(mock_led_count == 1);
    // At +510 ms (no color change): USB 500 ms keepalive refreshes BOTH RGB AND 5 white player LEDs!
    memset(mock_last_effect, 0, sizeof mock_last_effect);
    g_now_ns += MS(210);
    dualsense_frame(false);
    dualsense_update(pad, true, TENSION_NONE);
    hid_flush();
    assert(mock_led_count == 2 && mock_setup_count == 1);  // Setup ran ONLY once; keepalive refreshed RGB!
    assert((mock_last_effect[1] & 0x14u) == 0x14u);        // Both RGB (0x04) and 5 white player LEDs (0x10) refreshed!
    assert(mock_last_effect[43] == (0x04u | 0x20u));
    dualsense_pad_closed(pad);

    // On Bluetooth (WIRELESS): NO USB setup packet and NO 500 ms keepalive spam (dirty-checked only!)
    mock_conn = SDL_JOYSTICK_CONNECTION_WIRELESS;
    dualsense_reset();
    mock_setup_count = 0;
    mock_led_count = 0;
    g_now_ns = MS(20000);
    dualsense_frame(false);
    dualsense_update(pad, true, TENSION_NONE);
    hid_flush();
    assert(mock_setup_count == 0 && mock_led_count == 1);
    g_now_ns += MS(600);
    dualsense_frame(false);
    dualsense_update(pad, true, TENSION_NONE);
    hid_flush();
    assert(mock_led_count == 1);  // Bluetooth strictly dirty-checked!
    dualsense_pad_closed(pad);
    mock_conn = SDL_JOYSTICK_CONNECTION_WIRED;

    // 3. Save-loading 1,200 ms settle window (ONLY after loading, NOT after menu close!) + 120 ms debounce + instant Bullet Time wave!
    DsPlayerLedFilter flt;
    memset(&flt, 0, sizeof flt);
    uint64_t t = MS(1000);
    // During save load: holds steady 0x04
    assert(ds_player_led_filter(&flt, 0x1F, true, true, false, t) == 0x04u);
    assert(ds_player_led_filter(&flt, 0x00, true, true, false, t + MS(200)) == 0x04u);
    // Loading ends at t + 200 ms -> for the next 1,200 ms (up to t + 1400 ms), transient stamina/champion values NEVER flicker!
    assert(ds_player_led_filter(&flt, 0x1F, false, false, false, t + MS(300))  == 0x04u);
    assert(ds_player_led_filter(&flt, 0x00, false, false, false, t + MS(700))  == 0x04u);
    assert(ds_player_led_filter(&flt, 0x07, false, false, false, t + MS(1399)) == 0x04u);
    // Past 1,200 ms settle window: 120 ms debounce prevents brief jitter from flickering LEDs
    assert(ds_player_led_filter(&flt, 0x1F, false, false, false, t + MS(1450)) == 0x04u);  // new candidate started at 1450 ms
    assert(ds_player_led_filter(&flt, 0x1F, false, false, false, t + MS(1550)) == 0x04u);  // only 100 ms (< 120 ms) -> still 0x04
    assert(ds_player_led_filter(&flt, 0x1F, false, false, false, t + MS(1580)) == 0x1Fu);  // 130 ms (>= 120 ms) -> commits 0x1F!
    // Brief 60 ms dip back to 0x0F then back to 0x1F -> ZERO flicker!
    assert(ds_player_led_filter(&flt, 0x0F, false, false, false, t + MS(1600)) == 0x1Fu);
    assert(ds_player_led_filter(&flt, 0x0F, false, false, false, t + MS(1660)) == 0x1Fu);
    assert(ds_player_led_filter(&flt, 0x1F, false, false, false, t + MS(1680)) == 0x1Fu);
    // Opening & closing inventory menu (loading == false, in_menu == true -> false): ZERO 1.2 s lag on menu close!
    assert(ds_player_led_filter(&flt, 0x1F, false, true,  false, t + MS(1700)) == 0x04u);
    assert(ds_player_led_filter(&flt, 0x1F, false, true,  false, t + MS(1850)) == 0x04u);
    assert(ds_player_led_filter(&flt, 0x1F, false, false, false, t + MS(1851)) == 0x1Fu);  // Instant resume 1 ms later!
    // Bullet Time wave bypasses 120 ms debounce instantly!
    assert(ds_player_led_filter(&flt, 0x0Eu, false, false, true, t + MS(1900)) == 0x0Eu);
    assert(ds_player_led_filter(&flt, 0x1Fu, false, false, true, t + MS(1950)) == 0x1Fu);
    assert(ds_player_led_filter(&flt, 0x05u, false, false, false, t + MS(2000)) == 0x05u);

    // 4. Distinct flat-ground bow R2 {0,0,1,2,2,3,4,5,5,6} vs Bullet Time bow R2 {0,1,3,5,6,7,8,8,8,8}!
    dualsense_reset();
    g_now_ns = MS(30000);
    dualsense_bow_state(DS_BOW_DRAW, g_now_ns);
    tpulled[0] = false;
    tpulled[1] = true;
    Triggers bow_flat, bow_bt;
    // Prime draw_ns, then advance 500 ms for full draw
    trig_choose(&bow_flat, true, TENSION_RIGHT, false, g_now_ns);
    trig_choose(&bow_flat, true, TENSION_RIGHT, false, g_now_ns + MS(500));
    trig_choose(&bow_bt,   true, TENSION_RIGHT, true,  g_now_ns + MS(500));
    uint8_t exp_flat[11], exp_bt[11];
    static const uint8_t k_exp_flat[10] = {0, 0, 1, 2, 2, 3, 4, 5, 5, 6};
    static const uint8_t k_exp_bt[10]   = {0, 1, 3, 5, 6, 7, 8, 8, 8, 8};
    trig_zones(exp_flat, k_exp_flat);
    trig_zones(exp_bt,   k_exp_bt);
    assert(memcmp(bow_flat.r, exp_flat, 11) == 0);
    assert(memcmp(bow_bt.r,   exp_bt,   11) == 0);
    assert(memcmp(bow_flat.r, bow_bt.r, 11) != 0);

    // 5. Exhausted stamina 3 Hz panting pulse (0.25f @ 85 Hz / 44 ms) & 0.55f initial depletion thud
    dualsense_reset();
    g_settings.rumble = true;
    g_settings.dualsense_haptics = true;
    g_settings.dualsense_ambient_haptics = true;
    dualsense_fx_enable(true, true);
    dualsense_fx_set_scene(DS_CLEAR);
    g_now_ns = MS(40000);
    dualsense_fx_exhausted();
    float vl[2400] = {0}, vr[2400] = {0};
    dualsense_fx_render(vl, vr, 2400, 48000.0, 1.0f);
    float exh_pk = 0.0f;
    for (int i = 0; i < 2400; i++) if (fabsf(vl[i]) > exh_pk) exh_pk = fabsf(vl[i]);
    assert(exh_pk > 0.40f && exh_pk <= 0.60f);  // unmistakable ~0.55f depletion thump!
    // Clear slots & verify 3 Hz panting pulse peak (~0.25f @ 85 Hz / 44 ms)
    dualsense_fx_reset();
    dualsense_fx_enable(true, true);
    dualsense_fx_set_scene(DS_CLEAR);
    update_vital_vcm(MS(41000), true, false, true, false);
    memset(vl, 0, sizeof vl); memset(vr, 0, sizeof vr);
    dualsense_fx_render(vl, vr, 2400, 48000.0, 1.0f);
    float pant_pk = 0.0f;
    for (int i = 0; i < 2400; i++) if (fabsf(vl[i]) > pant_pk) pant_pk = fabsf(vl[i]);
    assert(pant_pk > 0.20f && pant_pk <= 0.28f);

    // 6. Thunderstorm lightning flash (DS_GLOW_FLASH): electric white-blue {220, 240, 255} double-flicker above Rain/SlowMo/LowHP, below Hurt/Parry!
    uint64_t ts[DS_GLOW_COUNT] = {0};
    float str[DS_GLOW_COUNT] = {0};
    uint8_t rgb[3];
    uint64_t lt0 = MS(50000);
    ts[DS_GLOW_FLASH] = lt0; str[DS_GLOW_FLASH] = 1.0f;
    ts[DS_GLOW_SLOWMO] = lt0; str[DS_GLOW_SLOWMO] = 1.0f;
    // Bolt 1 (0..120 ms): full electric white-blue {220, 240, 255} overrides Rain + SlowMo + Low HP!
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, rain_rgb, false, false, 4, 40, ts, str, lt0 + MS(50));
    assert(rgb[0] == 220 && rgb[1] == 240 && rgb[2] == 255);
    // Dip (120..190 ms): visibly dips before second bolt
    uint8_t rgb_dip[3];
    ts[DS_GLOW_SLOWMO] = 0;
    ds_lightbar_compute(rgb_dip, DS_LIGHTBAR_DYNAMIC, true, rain_rgb, false, false, 40, 40, ts, str, lt0 + MS(150));
    assert(rgb_dip[0] < 100);
    // Bolt 2 (190..310 ms): flashes back bright electric white-blue!
    uint8_t rgb_b2[3];
    ds_lightbar_compute(rgb_b2, DS_LIGHTBAR_DYNAMIC, true, rain_rgb, false, false, 40, 40, ts, str, lt0 + MS(240));
    assert(rgb_b2[0] > 180 && rgb_b2[1] > 210 && rgb_b2[2] > 235);
    // Hurt & Parry STILL override Lightning Flash!
    ts[DS_GLOW_PARRY] = lt0 + MS(50); str[DS_GLOW_PARRY] = 1.0f;
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, rain_rgb, false, false, 40, 40, ts, str, lt0 + MS(50));
    assert(rgb[0] == 180 && rgb[1] == 250 && rgb[2] == 255);
    ts[DS_GLOW_HURT] = lt0 + MS(50); str[DS_GLOW_HURT] = 1.0f;
    ds_lightbar_compute(rgb, DS_LIGHTBAR_DYNAMIC, true, rain_rgb, false, false, 40, 40, ts, str, lt0 + MS(50));
    assert(rgb[0] == 255 && rgb[1] == 0 && rgb[2] == 0);

    dualsense_reset();
    printf("[PASS] 15. Playtest round-2 fixes: USB LED setup+500ms keepalive, save-load 1200ms/0ms-menu filter, flat vs BT bow R2, 0.55f/0.25f exhausted VCM, lightning double-flicker\n");
}

// ---- 16. All 11 Ground Speaker Voices + Perfect Guard Parry Clang (120 ms dedup) + Bullet Time Entry (600 ms single-shot + VCM thump)
static void test_all_grounds_parry_and_slowmo(void) {
    dualsense_reset();
    g_settings.rumble = true;
    g_settings.dualsense_haptics = true;
    g_settings.dualsense_ambient_haptics = true;
    g_settings.dualsense_speaker_mode = DS_SPEAKER_LAYERED;
    dualsense_fx_enable(true, true);
    bump_duck_state(true, false, DS_SPEAKER_LAYERED);
    g_now_ns = MS(60000);
    dualsense_fx_set_scene(DS_CLEAR);

    // Synthesized ground cues. Soil and cloth also have local clip paths.
    static const struct { const char *name; int kind; float gain; int len_samples; double min_rms_100; } k_grounds[] = {
        {"GRASS", DS_SPK_TACTILE_STEP_GRASS, 0.16f, 1728, 0.004},
        {"STONE", DS_SPK_TACTILE_STEP_STONE, 0.22f,  768, 0.006},
        {"WOOD",  DS_SPK_TACTILE_STEP_WOOD,  0.25f, 1344, 0.008},
        {"METAL", DS_SPK_TACTILE_STEP_METAL, 0.24f, 2160, 0.010},
        {"WATER", DS_SPK_TACTILE_STEP_WATER, 0.44f, 4080, 0.015},
        {"SAND",  DS_SPK_TACTILE_STEP_SAND,  0.26f, 2784, 0.006},
        {"SNOW",  DS_SPK_TACTILE_STEP_SNOW,  0.30f, 2592, 0.008},
        {"ICE",   DS_SPK_TACTILE_STEP_ICE,   0.26f, 1728, 0.006},
        {"BONE",  DS_SPK_TACTILE_STEP_BONE,  0.26f, 1248, 0.006},
    };
    float spk[14400];
    double water_rms_50 = 0.0, water_rms_100 = 0.0;
    for (size_t k = 0; k < sizeof k_grounds / sizeof *k_grounds; k++) {
        spk_clear_slots();
        ds_speaker_render_bus(spk, 240, 48000.0, false, 1.0f);
        g_now_ns += MS(100);
        dualsense_speaker_tactile(k_grounds[k].kind, k_grounds[k].gain);
        int n = k_grounds[k].len_samples;
        ds_speaker_render_bus(spk, n, 48000.0, true, ds_speaker_sw_trim(100));
        double sum2 = 0.0;
        float pk = 0.0f;
        for (int i = 0; i < n; i++) {
            assert(isfinite(spk[i]));
            float a = fabsf(spk[i]);
            if (a > pk) pk = a;
            sum2 += (double)spk[i] * spk[i];
        }
        double rms = sqrt(sum2 / (double)n);
        assert(rms > k_grounds[k].min_rms_100);
        assert(pk < 0.55f);  // strictly non-clipping!
        if (k_grounds[k].kind == DS_SPK_TACTILE_STEP_WATER) water_rms_100 = rms;
    }
    // Verify WATER is ALSO clearly audible above noise floor at 50% speaker volume!
    spk_clear_slots();
    ds_speaker_render_bus(spk, 240, 48000.0, false, 1.0f);
    dualsense_speaker_tactile(DS_SPK_TACTILE_STEP_WATER, 0.44f);
    ds_speaker_render_bus(spk, 4080, 48000.0, true, ds_speaker_sw_trim(50));
    double wsum50 = 0.0;
    float wpk50 = 0.0f;
    for (int i = 0; i < 4080; i++) {
        assert(isfinite(spk[i]));
        if (fabsf(spk[i]) > wpk50) wpk50 = fabsf(spk[i]);
        wsum50 += (double)spk[i] * spk[i];
    }
    water_rms_50 = sqrt(wsum50 / 4080.0);
    assert(water_rms_50 > 0.005 && wpk50 < 0.55f);

    // 2. DS_SPK_TACTILE_PARRY: rich, noble, clearly audible RMS, 0 clipping + 120 ms dedup via dualsense_speaker_parry_clang!
    spk_clear_slots();
    ds_speaker_render_bus(spk, 240, 48000.0, false, 1.0f);
    g_now_ns += MS(1000);
    dualsense_speaker_parry_clang(0.65f);
    // Rapid follow-ups within 120 ms MUST NOT double-fire!
    g_now_ns += MS(30);
    dualsense_speaker_parry_clang(0.65f);
    g_now_ns += MS(50);
    dualsense_parry(true);
    int parry_slots = 0;
    for (int i = 0; i < SPK_SLOTS; i++)
        if (atomic_load(&g_spk_slots[i].state) != 0) parry_slots++;
    assert(parry_slots == 1);
    ds_speaker_render_bus(spk, 8160, 48000.0, true, ds_speaker_sw_trim(100));
    double psum = 0.0;
    float ppk = 0.0f;
    for (int i = 0; i < 8160; i++) {
        assert(isfinite(spk[i]));
        if (fabsf(spk[i]) > ppk) ppk = fabsf(spk[i]);
        psum += (double)spk[i] * spk[i];
    }
    double parry_rms = sqrt(psum / 8160.0);
    assert(parry_rms > 0.025 && ppk < 0.55f);
    // Deduplicating the sound must not consume the guard's actual impulse or flash.
    float guard_l[12000] = {0}, guard_r[12000] = {0};
    dualsense_fx_render(guard_l, guard_r, 12000, USB_RATE, 1);
    float guard_peak = 0;
    for (int i = 0; i < 12000; i++) guard_peak = fmaxf(guard_peak, fabsf(guard_l[i]));
    assert(guard_peak > .65f && guard_peak < .80f && glow_ns[DS_GLOW_PARRY] == g_now_ns);
    // After >= 120 ms, a new parry clang DOES fire cleanly
    g_now_ns += MS(130);
    dualsense_speaker_parry_clang(0.65f);
    parry_slots = 0;
    for (int i = 0; i < SPK_SLOTS; i++)
        if (atomic_load(&g_spk_slots[i].state) != 0) parry_slots++;
    assert(parry_slots == 1);

    // 3. DS_SPK_TACTILE_SLOWMO_ENTER: clearly audible 280 ms time-warp cue, 0 clipping, single-shot >= 600 ms rate limit!
    spk_clear_slots();
    ds_speaker_render_bus(spk, 240, 48000.0, false, 1.0f);
    g_now_ns += MS(1000);
    // Ordinary non-perfect side-hop/backflip (dualsense_note_dodge without slowmo) MUST emit ZERO speaker slots!
    dualsense_note_dodge();
    for (int i = 0; i < SPK_SLOTS; i++) assert(atomic_load(&g_spk_slots[i].state) == 0);
    // Real Bullet Time / Flurry Rush entry: 10 rapid calls within 500 ms -> strictly 1 speaker slot + crisp VCM pulse!
    for (int i = 0; i < 10; i++) {
        dualsense_slowmo_enter();
        g_now_ns += MS(50);
    }
    int sm_slots = 0;
    for (int i = 0; i < SPK_SLOTS; i++)
        if (atomic_load(&g_spk_slots[i].state) != 0) sm_slots++;
    assert(sm_slots == 1);
    ds_speaker_render_bus(spk, 13440, 48000.0, true, ds_speaker_sw_trim(100));
    double sm_sum = 0.0;
    float sm_pk = 0.0f;
    for (int i = 0; i < 13440; i++) {
        assert(isfinite(spk[i]));
        if (fabsf(spk[i]) > sm_pk) sm_pk = fabsf(spk[i]);
        sm_sum += (double)spk[i] * spk[i];
    }
    double sm_rms = sqrt(sm_sum / 13440.0);
    assert(sm_rms > 0.015 && sm_pk < 0.55f);
    // Verify ZERO shrill 1560/2340 Hz electronic chime beep in the airy slow-mo whoosh!
    double tone_1560 = 0.0, tone_2340 = 0.0;
    {
        double c1 = 2.0 * cos(TAU * 1560.0 / 48000.0), s1a = 0.0, s1b = 0.0;
        double c2 = 2.0 * cos(TAU * 2340.0 / 48000.0), s2a = 0.0, s2b = 0.0;
        for (int i = 0; i < 4800; i++) {
            double y1 = spk[i] + c1 * s1a - s1b; s1b = s1a; s1a = y1;
            double y2 = spk[i] + c2 * s2a - s2b; s2b = s2a; s2a = y2;
        }
        tone_1560 = sqrt(fmax(0.0, s1a * s1a + s1b * s1b - c1 * s1a * s1b)) / 2400.0;
        tone_2340 = sqrt(fmax(0.0, s2a * s2a + s2b * s2b - c2 * s2a * s2b)) / 2400.0;
    }
    assert(tone_1560 < sm_rms * 0.20 && tone_2340 < sm_rms * 0.20);
    // Verify VCM time-dilation thump (0.38f @ 68 Hz / 85 ms) also fired cleanly!
    float vl[4080] = {0}, vr[4080] = {0};
    dualsense_fx_render(vl, vr, 4080, 48000.0, 1.0f);
    float sm_vcm_pk = 0.0f;
    for (int i = 0; i < 4080; i++) if (fabsf(vl[i]) > sm_vcm_pk) sm_vcm_pk = fabsf(vl[i]);
    assert(sm_vcm_pk > 0.30f && sm_vcm_pk <= 0.42f);
    // Past 600 ms rate limit, next Bullet Time entry enqueues cleanly!
    g_now_ns += MS(200);  // total elapsed since first enter = 10*50 + 200 = 700 ms >= 600 ms
    dualsense_speaker_tactile(DS_SPK_TACTILE_SLOWMO_ENTER, 0.72f);
    sm_slots = 0;
    for (int i = 0; i < SPK_SLOTS; i++)
        if (atomic_load(&g_spk_slots[i].state) != 0) sm_slots++;
    assert(sm_slots == 1);

    bump_duck_state(false, false, DS_SPEAKER_LAYERED);
    dualsense_reset();
    printf("[PASS] 16. Synthesized cues (water rms50=%.4f rms100=%.4f), Parry (rms=%.4f, 120ms dedup), & SlowMo entry (rms=%.4f, 600ms single-shot, vcm=%.2f)\n",
           water_rms_50, water_rms_100, parry_rms, sm_rms, sm_vcm_pk);
}

static SDL_Gamepad *const scene_pad = (SDL_Gamepad *)(uintptr_t)0xDA7A;

static void scene_frame(DsWeather weather) {
    dualsense_frame(false);
    if (g_frame_mode != DS_MODE_PAUSED) g_frame_weather = weather;
    dualsense_update(scene_pad, true, TENSION_NONE);
    hid_flush();
}

static void start_scene(DsWeather weather) {
    dualsense_reset();
    g_settings.rumble = g_settings.dualsense_ambient_haptics = g_settings.dualsense_haptics = true;
    g_settings.adaptive_triggers = true;
    g_settings.dualsense_speaker_mode = DS_SPEAKER_LAYERED;
    g_settings.dualsense_speaker_volume = 50;
    g_settings.dualsense_lightbar = DS_LIGHTBAR_DYNAMIC;
    g_settings.dualsense_player_leds = DS_PLED_CHAMPIONS;
    g_now_ns = MS(120000);
    scene_frame(weather);
}

// Put simultaneous sources in one update so the real parser must arbitrate between them.
static void sound_pair(const char *first, const char *second, float level) {
    // Playing slots retain the source pointer until the tail finishes.
    static Snd catalog[128][2];
    static char labels[128 * 2 * 96];
    static unsigned next;
    unsigned index = next++ % 128;
    Snd *sounds = catalog[index];
    memset(test_audio_ram, 0, sizeof test_audio_ram);
    ncat = second ? 2 : 1;
    test_audio_ram[4] = (uint8_t)(2 * ncat);
    for (int j = 0; j < ncat; j++) {
        const char *label = j ? second : first;
        Snd *s = &sounds[j];
        *s = (Snd){.rate = USB_RATE, .nch = 1, .nsamp = 14 * 128, .name = 96u * (2 * index + j)};
        assert(strlen(label) < 96 && classify(label, s));
        strcpy(labels + s->name, label);
        uint8_t *p = test_audio_ram + 0x20 + j * (ADPCM_SOURCE_SIZE + MIX_GROUPED_SIZE);
        uint8_t *mix = p + ADPCM_SOURCE_SIZE;
        uint64_t data = GUEST_LO + 2048 + j * 1024, coef = GUEST_LO + 1536 + j * 32;
        p[5] = ADPCM_SOURCE;
        uint16_t size = ADPCM_SOURCE_SIZE;
        memcpy(p + 6, &size, sizeof size);
        memcpy(p + 0x38, &data, sizeof data);
        memcpy(p + 0x100, &coef, sizeof coef);
        uint32_t bytes = 128 * 8;
        memcpy(p + 0x48, &bytes, sizeof bytes);
        memcpy(p + 0x54, &s->nsamp, sizeof s->nsamp);
        for (int i = 0; i < 128; i++) {
            uint8_t *block = test_audio_ram + 2048 + j * 1024 + i * 8;
            block[0] = 12 - i / 16;
            memset(block + 1, 0x6b, 7);
        }
        mix[5] = MIX_GROUPED;
        size = MIX_GROUPED_SIZE;
        memcpy(mix + 6, &size, sizeof size);
        memcpy(mix + 0x84, &level, sizeof level);
        memcpy(mix + 0x88, &level, sizeof level);
        uint8_t *coefs = test_audio_ram + 1536 + j * 32;
        coefs[31] = (uint8_t)j;
        s->key = coef_key(coefs);
    }
    qsort(sounds, ncat, sizeof *sounds, snd_cmp);
    names = labels;
    cat = sounds;
    cat_ready = true;
    dualsense_fx_sounds(GUEST_LO);
    test_audio_ram[4] = 0;
    dualsense_fx_sounds(GUEST_LO);
    cat_ready = false;
}

static void sound_event(const char *label, float level) { sound_pair(label, NULL, level); }

typedef struct { double spk, left, right; float peak; int audio_at, vcm_at; } Output;

static Output capture(int frames) {
    assert(mock_audio_cb && frames <= 4096);
    mock_audio_frames = 0;
    mock_audio_cb(mock_audio_userdata, usb_stream, frames * USB_CHANNELS * (int)sizeof(float), 0);
    assert(mock_audio_frames == frames);
    Output o = {.audio_at = -1, .vcm_at = -1};
    for (int i = 0; i < frames; i++) {
        const float *v = mock_audio_capture + 4 * i;
        assert(v[0] == v[1] && fabsf(v[0]) <= .55f && fabsf(v[2]) <= 1 && fabsf(v[3]) <= 1);
        o.spk += v[0] * v[0];
        o.left += v[2] * v[2];
        o.right += v[3] * v[3];
        float peak = fmaxf(fabsf(v[2]), fabsf(v[3]));
        o.peak = fmaxf(o.peak, peak);
        if (o.audio_at < 0 && fabsf(v[0]) >= .0001f) o.audio_at = i;
        if (o.vcm_at < 0 && peak >= .0001f) o.vcm_at = i;
    }
    return o;
}

static void expect_voices(int audio, int grips) {
    int a = 0, v = 0;
    for (int i = 0; i < SPK_SLOTS; i++) a += g_spk_slots[i].state != 0;
    for (int i = 0; i < FX_SLOTS; i++) v += slots[i].state != 0;
    assert(a == audio && v == grips);
}

static void test_scene_matrix(bool report) {
    static const char *const grounds[] = {"Grass", "Soil", "Sand", "Snow", "Stone", "Metal", "Wood", "IceHard", "Cloth", "BonePile"};
    static const char *const moves[] = {"Slow", "Slow", "Normal", "Fast"};
    static const char *const water[] = {"Water_Pl_MoveShallowSlow", "Water_Pl_MoveMdlDepthNormal",
        "Water_Pl_MoveDeepFast", "Water_Pl_SwimHand_LargeSlow", "Water_In_LargeFast", "Water_Out_LargeFast"};
    int cells = 0, events = 0, max_delay = 0, max_diff = 0;
    if (report) puts("CASE,id,actions,usb_speaker_rms,usb_grip_peak,weather_rgb,verdict");
    for (int w = DS_CLEAR; w <= DS_SUN_SHOWER; w++) {
        start_scene((DsWeather)w);
        for (int g = G_GRASS; g <= G_WATER; g++) {
            float prev = 0;
            for (int m = 0; m < (g == G_WATER ? 6 : 4); m++) {
                double sum = 0;
                float peak = 0;
                for (int i = 0; i < 20; i++) {
                    g_now_ns += MS(300);
                    dualsense_fx_reset();
                    dualsense_fx_enable(true, true);
                    dualsense_fx_set_scene((DsWeather)w);
                    dualsense_set_crouch(g != G_WATER && m == 0);
                    spk_clear_slots();
                    g_spk_hpf_inited = false;
                    alive_ns = g_now_ns;
                    if (w == DS_RAIN || w == DS_HEAVY_RAIN || w == DS_THUNDER_RAIN || w == DS_SUN_SHOWER)
                        sound_event(w == DS_RAIN ? "EV_LightRain" : w == DS_SUN_SHOWER ? "Env_BlueskyRain" : "EV_HeavyRain", .009f);
                    char cue[96];
                    if (g == G_WATER) strcpy(cue, water[m]);
                    else snprintf(cue, sizeof cue, "Mt_%s_Pl_Move%s_Heel%c", grounds[g - 1], moves[m], (i & 1) ? 'R' : 'L');
                    sound_event(cue, .085f);
                    if (g != G_WATER) assert(cat->ground == g);
                    expect_voices(1, 1);
                    Output o = capture(2400);
                    assert(o.spk > 1e-7 && o.left + o.right > 1e-6);
                    if (w == DS_CLEAR && g != G_WATER) {
                        double lean = ((i & 1) ? o.right : o.left) / (o.left + o.right);
                        assert(lean >= .65 && lean <= .95);
                        assert(o.audio_at >= 0 && o.vcm_at >= 0);
                        int delay = o.audio_at > o.vcm_at ? o.audio_at : o.vcm_at;
                        if (delay > max_delay) max_delay = delay;
                        if (abs(o.audio_at - o.vcm_at) > max_diff) max_diff = abs(o.audio_at - o.vcm_at);
                    }
                    sum += o.spk;
                    peak = fmaxf(peak, o.peak);
                    events++;
                }
                if (w == DS_CLEAR && g != G_WATER) assert(peak > prev);
                prev = peak;
                if (report) printf("CASE,G%02d-W%d-%c%d,20,%.7f,%.5f,#%02X%02X%02X,pass\n",
                                   g, w, g == G_WATER ? 'P' : 'M', m + 1, sqrt(sum / 48000), peak,
                                   mock_led_rgb[0], mock_led_rgb[1], mock_led_rgb[2]);
                cells++;
            }
        }
    }
    assert(max_delay <= 30 * 48 && max_diff <= 15 * 48);
    printf("[PASS] 17. %d terrain/weather cells, %d actions, isolated step max onset %.3f ms / skew %.3f ms\n",
           cells, events, max_delay / 48.0, max_diff / 48.0);
    dualsense_reset();
}

static void test_control_transitions(void) {
    start_scene(DS_CLEAR);
    bool down;
    dualsense_trigger_pulled(scene_pad, 1, 23000, &down);
    dualsense_bow_state(DS_BOW_DRAW, g_now_ns);
    g_now_ns += MS(10);
    scene_frame(DS_CLEAR);
    assert(tsent.r[0] == 0x21);
    dualsense_bow_state(DS_BOW_IDLE, g_now_ns);
    scene_frame(DS_CLEAR);
    assert(tsent.r[0] == 0x05);
    expect_voices(0, 0);

    // Only the alternate button is an axis; the shield shares it with the bow.
    dualsense_bind_triggers(SDL_GAMEPAD_BUTTON_SOUTH, PADB_LTRIGGER, PADB_LTRIGGER, ACT_NONE, false);
    scene_frame(DS_CLEAR);
    assert(!dualsense_trigger_pulled(scene_pad, 1, 11000, &down));
    assert(dualsense_trigger_pulled(scene_pad, 0, 11000, &down) && down);
    guard_raised = true;
    dualsense_bow_state(DS_BOW_DRAW, g_now_ns);
    scene_frame(DS_CLEAR);
    assert(tsent.l[0] == 0x21 && tsent.r[0] == 0x05);
    dualsense_trigger_pulled(scene_pad, 0, 0, &down);
    scene_frame(DS_CLEAR);
    assert(tsent.l[0] == 0x05);
    expect_voices(0, 0);
    dualsense_bow_state(DS_BOW_SHOT, g_now_ns);
    sound_event("Bow_Release", .085f);
    expect_voices(1, 1);
    Output o = capture(2400);
    assert(o.left > 2 * o.right && o.spk > 0);
    dualsense_bind_triggers(ACT_NONE, ACT_NONE, PADB_RTRIGGER, ACT_NONE, false);
    dualsense_trigger_pulled(scene_pad, 1, 27000, &down);
    g_now_ns += MS(10);
    scene_frame(DS_CLEAR);
    assert(tsent.l[0] == 0x05 && tsent.r[0] == 0x21);
    dualsense_fx_reset();
    spk_clear_slots();
    g_now_ns += MS(500);
    scene_frame(DS_CLEAR);
    dualsense_note_guard_just();
    sound_event("Guard_", .085f);
    expect_voices(1, 1);
    o = capture(2400);
    assert(o.right > 2 * o.left && o.spk > 0);
    g_now_ns += MS(400);
    scene_frame(DS_CLEAR);
    assert(tsent.r[0] == 0x21);
    dualsense_frame(true);
    g_now_ns += MS(60);
    dualsense_update(scene_pad, true, TENSION_NONE);
    hid_flush();
    assert(tsent.r[0] == 0x05 && tsent.l[0] == 0x05);
    o = capture(2400);
    assert(o.spk == 0 && o.peak == 0);
    dualsense_reset();
    puts("[PASS] 18. Cancel without shot, shared/alternate trigger, mirrored recoil and block");
}

static void test_weather_and_output_modes(void) {
    static const uint8_t colors[][3] = {
        {20,215,55}, {20,215,55}, {20,125,195}, {18,88,158}, {194,217,239},
        {130,159,201}, {85,72,143}, {54,81,140}, {36,185,135},
    };
    double ambient[9] = {0};
    for (int w = DS_CLEAR; w <= DS_SUN_SHOWER; w++) {
        start_scene((DsWeather)w);
        bool rain = w == DS_RAIN || w == DS_HEAVY_RAIN || w == DS_THUNDER_RAIN || w == DS_SUN_SHOWER;
        bool snow = w == DS_SNOW || w == DS_HEAVY_SNOW;
        double a = 0, v = 0;
        for (int j = 0; j < 600; j++) {
            g_now_ns += MS(50);
            scene_frame((DsWeather)w);
            if (rain && !(j % 2))
                sound_event(w == DS_RAIN ? "EV_LightRain" : w == DS_SUN_SHOWER ? "Env_BlueskyRain" : "EV_HeavyRain", .009f);
            Output o = capture(2400);
            a += o.spk;
            v += o.left + o.right;
            assert(!dualsense_fx_last_step_ns());
            for (int c = 0; c < 3; c++) {
                int target = colors[w][c];
                if (w == DS_HEAVY_SNOW) assert(mock_led_rgb[c] >= .84 * target && mock_led_rgb[c] <= target);
                else assert(mock_led_rgb[c] == target);
            }
        }
        if (rain) assert(a > 0 && v > 0);
        else if (snow) assert(a == 0 && v > 0);  // Snow wind stays on main speakers + VCM palm breeze (no 20 mm white-noise hiss!)
        else assert(a == 0 && v == 0);
        ambient[w] = v;
        Output tail;
        for (int j = 0; j < 12; j++) {
            g_now_ns += MS(50);
            scene_frame(DS_INDOORS);
            tail = capture(2400);
        }
        assert(tail.spk <= a / 600 * .0025 && tail.left + tail.right <= v / 600 * .0025);
        assert(abs((int)mock_led_rgb[1] - 215) < 4);
    }
    assert(ambient[DS_HEAVY_SNOW] > ambient[DS_SNOW]);
    assert(ambient[DS_HEAVY_RAIN] > ambient[DS_RAIN] && ambient[DS_RAIN] > ambient[DS_SUN_SHOWER]);

    start_scene(DS_CLEAR);
    g_settings.rumble = false;
    g_now_ns += MS(60);
    scene_frame(DS_CLEAR);
    sound_event("Mt_Stone_Pl_MoveNormal_HeelR", .085f);
    Output silent_grip = capture(2400);
    assert(silent_grip.spk > 0 && silent_grip.peak == 0);
    g_settings.volume = 0;
    sound_event("SE_WeatherThunder", .55f);
    assert(capture(2400).spk == 0);
    g_settings.volume = 1;

    start_scene(DS_SNOW);
    g_settings.dualsense_ambient_haptics = false;
    g_now_ns += MS(60);
    scene_frame(DS_SNOW);
    sound_event("Mt_Cloth_Pl_MoveNormal_HeelL", .085f);
    Output o = capture(2400);
    assert(o.spk > 0 && o.peak == 0);
    g_settings.dualsense_ambient_haptics = true;
    g_settings.dualsense_speaker_mode = DS_SPEAKER_OFF;
    g_now_ns += MS(60);
    scene_frame(DS_SNOW);
    sound_event("Mt_Soil_Pl_MoveNormal_HeelR", .085f);
    o = capture(2400);
    assert(o.spk == 0 && o.peak > 0);
    g_settings.dualsense_haptics = g_settings.adaptive_triggers = false;
    g_settings.dualsense_player_leds = DS_PLED_DEFAULT;
    unsigned setups = mock_setup_count;
    g_now_ns += MS(700);
    scene_frame(DS_RAIN);
    assert(!mock_audio_cb && mock_setup_count == setups + 1);
    assert(mock_led_rgb[1] == 125 && !(mock_last_effect[1] & 0x11));
    g_settings.dualsense_lightbar = DS_LIGHTBAR_HEALTH;
    g_now_ns += MS(600);
    scene_frame(DS_RAIN);
    assert(mock_led_rgb[1] == 215);
    g_settings.dualsense_lightbar = DS_LIGHTBAR_OFF;
    g_now_ns += MS(60);
    scene_frame(DS_RAIN);
    assert(!mock_led_rgb[0] && !mock_led_rgb[1] && !mock_led_rgb[2]);
    unsigned writes = mock_led_count;
    g_settings.dualsense_player_leds = DS_PLED_STAMINA;
    g_now_ns += MS(600);
    scene_frame(DS_SNOW);
    assert(mock_led_count == writes && (mock_last_effect[1] & 0x10));
    assert(!(mock_last_effect[1] & 0x01));
    dualsense_reset();
    puts("[PASS] 19. 9 x 30s idle weather, indoor decay, speaker/VCM, RGB-only and white-only, release/default");
}

static void test_storm_timing(void) {
    for (int hz = 30; hz <= 120; hz *= 2) {
        uint64_t worst = 0;
        int max_vcm = 0;
        for (int phase = 0; phase < 20; phase++) {
            start_scene(DS_THUNDERSTORM);
            uint64_t first = g_now_ns, last = first;
            g_now_ns += (uint64_t)phase * 1000000000ull / (20 * hz);
            uint64_t thunder = g_now_ns;
            sound_event("SE_WeatherThunder", .55f);
            sound_event("SE_WeatherThunder", .55f);
            // Thunder drives VCM + RGB double-flash only (0 controller-speaker thunder noise).
            expect_voices(0, 1);
            Output o = capture(4096);
            assert(o.audio_at < 0 && o.spk == 0 && o.vcm_at >= 0);
            if (o.vcm_at > max_vcm) max_vcm = o.vcm_at;
            int state = 0;
            for (int frame = 1; frame <= hz; frame++) {
                unsigned updates = mock_led_count;
                g_now_ns = first + frame * 1000000000ull / hz;
                scene_frame(DS_THUNDERSTORM);
                if (mock_led_count == updates) continue;
                assert(g_now_ns - last >= MS(50));
                last = g_now_ns;
                if (state == 0 && mock_led_rgb[0] > 210) {
                    if (g_now_ns - thunder > worst) worst = g_now_ns - thunder;
                    state++;
                } else if (state == 1 && mock_led_rgb[0] < 145) state++;
                else if (state == 2 && mock_led_rgb[0] > 180) state++;
                else if (state == 3 && mock_led_rgb[0] < 90) state++;
            }
            assert(state == 4 && worst <= MS(100));
        }
        printf("[PASS] 20. %d fps x20 phases: double flash, max %.2f ms to RGB, VCM onset %.3f ms (speaker clean)\n",
               hz, worst * 1e-6, max_vcm / 48.0);
    }
    dualsense_reset();
}

static void test_world_cues(void) {
    static const struct { const char *name; int light; bool audible; } cues[] = {
        {"SE_NSword_SwingPlayer", 0, false}, {"EnemyHit_Critical", 0, false},
        {"Weapon_Broken", 0, true}, {"Shield_Gard_Carriage", 0, false},
        {"FireArrow_Splash", DS_GLOW_FIRE, false}, {"IceArrow_Splash", DS_GLOW_FROST, false},
        {"ElectricArrow_Splash", DS_GLOW_SHOCK, false}, {"Bitalock_Start_", DS_GLOW_STASIS, false},
        {"Guard_", 0, true}, {"guardian_beamsightlocked", DS_GLOW_GUARDIAN, false},
        {"Mt_Stone_Pl_LandMiddle", 0, true}, {"Mt_Wood_Pl_ClimbWeak_HandL", 0, false},
        {"Mt_Grass_Pl_MoveNaked_R", 0, true}, {"Mt_GrassWithMud_Pl_MoveNaked_R", 0, true},
        {"Mt_Soil_HrsPl_MoveFast_Front", 0, false}, {"Water_Pl_SwimKick_Hand", 0, false},
        {"Pl_Parashawl_Equip", 0, true}, {"RemoteBomb", DS_GLOW_BOMB, true},
        {"SE_BM_EXPLODE", DS_GLOW_BOMB, false}, {"SE_MagneCatch_Catch", DS_GLOW_MAGNESIS, false},
        {"Bitalock_Hit_", DS_GLOW_STASIS, false}, {"IceMakerBlock_TouchMaking", DS_GLOW_CRYONIS, true},
        {"Sys_Camera_Shutter", 0, true}, {"Sys_Item_SheikSensor", DS_GLOW_SENSOR, true},
        {"Pl_Kago_Wind", DS_GLOW_REVALI, false}, {"Pl_KagoShield_Broken", DS_GLOW_DARUK, true},
        {"Pl_Kago_Lightning", DS_GLOW_URBOSA, false}, {"Pl_KagoHeel", DS_GLOW_MIPHA, false},
        {"Pl_Kago_Ready", 0, true}, {"ElectricShock", DS_GLOW_SHOCK, false},
        {"SE_BLasBos_ThunderFallNear", DS_GLOW_SHOCK, false}, {"Frozen_Start", DS_GLOW_FROST, false},
        {"SE_Fire_IGNITION", DS_GLOW_FIRE, false}, {"TboxFieldWood_Open", 0, false},
        {"Pl_Get", 0, false}, {"SE_Cookset_Start", 0, false}, {"SE_S_RUPEE_COUNT_UP", 0, false},
        {"FindKorog_Solve", 0, true}, {"Sys_Cmn_Decide_", 0, false},
    };
    int16_t pulse[480];
    for (int i = 0; i < 480; i++) pulse[i] = (int16_t)(14000 * sin(i * TAU / 48));
    for (int i = 0; i < DS_CLIP_COUNT; i++) assert(spk_commit_pcm16(pulse, 480, USB_RATE, i));
    for (size_t i = 0; i < sizeof cues / sizeof *cues; i++) {
        start_scene(DS_CLEAR);
        sound_event(cues[i].name, .085f);
        Output o = capture(2400);
        if (o.peak <= 0 || (o.spk > 0) != cues[i].audible)
            fprintf(stderr, "%s: VCM %.4f, speaker energy %.6f\n", cues[i].name, o.peak, o.spk);
        assert(o.peak > 0 && (o.spk > 0) == cues[i].audible);
        if (cues[i].light) assert(glow_ns[cues[i].light] == g_now_ns);
        assert(!glow_ns[DS_GLOW_PARRY] && !glow_ns[DS_GLOW_FLASH]);
        assert(!tpulled[0] && !tpulled[1]);
    }
    dualsense_reset();
    for (int i = 0; i < DS_CLIP_COUNT; i++) {
        g_clips[i].ready = false;
        free(g_clips[i].pcm);
        g_clips[i].pcm = NULL;
        g_clips[i].len = 0;
    }
    printf("[PASS] 21. %zu synthetic gameplay cues through the mixer and light priorities\n", sizeof cues / sizeof *cues);
}

static void test_interruptions(void) {
    start_scene(DS_THUNDER_RAIN);
    sound_event("EV_HeavyRain", .009f);
    Output o = capture(2400);
    assert(o.spk > 0);
    sound_event("SE_WeatherThunder", .75f);
    dualsense_note_dodge();
    g_now_ns += MS(100);
    dualsense_frame(true);
    dualsense_update(scene_pad, true, TENSION_NONE);
    hid_flush();
    // No audio callback occurred while paused. A resumed stream must not replay the storm.
    g_now_ns += MS(100);
    scene_frame(DS_CLEAR);
    o = capture(2400);
    assert(o.spk == 0 && o.peak == 0 && !glow_ns[DS_GLOW_FLASH] && !g_dodge_ns);
    assert(mock_led_rgb[0] == 20 && mock_led_rgb[1] == 215);
    g_vib[0] = (VibrationValue){.low_amplitude = .4f, .low_frequency = 80};
    assert(capture(2400).peak > .3f);
    g_now_ns += MS(60);
    g_paused = true;
    scene_frame(DS_CLEAR);
    assert(capture(2400).peak == 0);
    g_paused = false;
    g_now_ns += MS(60);
    scene_frame(DS_CLEAR);
    assert(capture(2400).peak == 0);
    // The USB device can stop requesting samples for the entire pause/focus gap.
    for (int focus_loss = 0; focus_loss <= 1; focus_loss++) {
        g_vib[0] = (VibrationValue){.low_amplitude = .8f, .low_frequency = 80};
        assert(capture(2400).peak > .7f);
        g_now_ns += MS(60);
        g_paused = !focus_loss;
        dualsense_frame(false);
        dualsense_update(scene_pad, !focus_loss, TENSION_NONE);
        hid_flush();
        g_paused = false;
        g_now_ns += MS(120);
        scene_frame(DS_CLEAR);
        Output resumed = capture(2400);
        assert(resumed.peak == 0 && resumed.spk == 0);
        dualsense_fx_vcm_pulse(.4f, 68, 34);
        assert(capture(2400).peak > .38f);
    }
    for (int mode = DS_SPEAKER_LAYERED; mode <= DS_SPEAKER_FOCUSED; mode++) {
        double prev = 0;
        for (int vol = 10; vol <= 100; vol = vol == 10 ? 50 : vol + 50) {
            start_scene(DS_CLEAR);
            g_settings.dualsense_speaker_mode = mode;
            g_settings.dualsense_speaker_volume = vol;
            g_now_ns += MS(70);
            scene_frame(DS_CLEAR);
            sound_event("Mt_Stone_Pl_MoveNormal_HeelR", .085f);
            o = capture(2400);
            assert(o.spk > prev && o.right > o.left);
            prev = o.spk;
        }
    }
    sound_event("Water_Pl_MoveMdlDepthFast", .085f);
    bump_duck_state(false, true, DS_SPEAKER_FOCUSED);
    o = capture(2400);
    assert(o.spk == 0 && o.peak > 0);
    dualsense_pad_closed(scene_pad);
    assert(!mock_audio_cb && !world_output);
    dualsense_reset();
    puts("[PASS] 22. Pause/resume without replay, volume modes, fallback and removal");
}

static void test_guard_outcomes(void) {
    start_scene(DS_CLEAR);
    g_battle = true;
    g_now_ns += MS(60);
    scene_frame(DS_CLEAR);
    assert(mock_led_rgb[0] == 195 && mock_led_rgb[1] == 95);
    g_battle = false;
    g_now_ns += MS(60);
    scene_frame(DS_CLEAR);
    assert(mock_led_rgb[0] == 20 && mock_led_rgb[1] == 215);
    dualsense_note_guard_just();
    expect_voices(0, 0);
    g_now_ns += MS(800);
    scene_frame(DS_CLEAR);
    sound_event("Guard_", .085f);
    expect_voices(1, 1);
    assert(g_spk_slots[0].type == SPK_VOICE_BLOCK && !glow_ns[DS_GLOW_PARRY]);
    int block = g_spk_slots[0].len;
    g_now_ns += MS(60);
    scene_frame(DS_CLEAR);
    assert(mock_led_rgb[0] == 195 && mock_led_rgb[1] == 95);

    start_scene(DS_CLEAR);
    dualsense_note_guard_just();
    sound_event("Pl_KagoShield_Broken", .085f);
    expect_voices(1, 1);
    assert(g_spk_slots[0].type == SPK_VOICE_BLOCK && glow_ns[DS_GLOW_DARUK] && !glow_ns[DS_GLOW_PARRY]);
    int protect = g_spk_slots[0].len;

    start_scene(DS_CLEAR);
    dualsense_note_guard_just();
    sound_event("Guard_", .085f);
    dualsense_parry(true);
    expect_voices(1, 1);
    assert(g_spk_slots[0].type == SPK_VOICE_PARRY && glow_ns[DS_GLOW_PARRY]);
    assert(block < protect && protect < g_spk_slots[0].len);
    dualsense_reset();
    puts("[PASS] 23. Empty bash, ordinary block, automatic protection and a single perfect parry");
}

static int active_voice(int type) {
    int count = 0;
    for (int i = 0; i < SPK_SLOTS; i++)
        if (g_spk_slots[i].state && g_spk_slots[i].type == type) count++;
    return count;
}

static Output scene_tick(DsWeather weather) {
    if (weather == DS_RAIN) sound_event("EV_LightRain", .009f);
    scene_frame(weather);
    Output o = capture(2400);
    g_now_ns += MS(50);
    return o;
}

static void test_rain_bow_landing(void) {
    start_scene(DS_RAIN);
    sound_pair("Water_Pl_MoveShallowFast", "Mt_Grass_Pl_MoveNormal_HeelL", .085f);
    expect_voices(1, 1);
    assert(active_voice(SPK_VOICE_STEP_GRASS) == 1);
    Output o = scene_tick(DS_RAIN);
    assert(o.left > o.right && o.spk > 0);
    for (int i = 1; i < 6; i++) scene_tick(DS_RAIN);
    sound_pair("Mt_Stone_Pl_MoveNormal_HeelR", "Water_Pl_MoveShallowFast", .085f);
    assert(active_voice(SPK_VOICE_STEP_STONE) == 1 && !active_voice(SPK_VOICE_STEP_WATER));
    o = scene_tick(DS_RAIN);
    assert(o.right > o.left && o.spk > 0);
    for (int i = 1; i < 6; i++) scene_tick(DS_RAIN);

    bool down;
    assert(dualsense_trigger_pulled(scene_pad, 1, 25000, &down) && down);
    dualsense_bow_state(DS_BOW_DRAW, g_now_ns);
    for (int i = 0; i < 3; i++) scene_tick(DS_RAIN);
    // Enter 250 ms out of phase with the wall clock: the animation must still start at the center.
    for (int i = 0; i < 6; i++) {
        sound_event("SE_Scene_SlowLoop", .009f);
        if (i == 0) expect_voices(1 + active_voice(SPK_VOICE_DROP), 1);
        o = scene_tick(DS_RAIN);
        assert(tsent.r[0] == 0x21 && tsent.l[0] == 0x05);
        assert(mock_led_rgb[0] == 70 && mock_led_rgb[1] == 245 && mock_led_rgb[2] == 255);
        if (i == 0) assert(led_sent_pled == 0x04 && o.peak > .3f && o.spk > 0);
        if (i == 3) assert(led_sent_pled == 0x0e);
        if (i == 5) assert(led_sent_pled == 0x1f && !active_voice(SPK_VOICE_SLOWMO_ENTER));
    }
    assert(dualsense_trigger_pulled(scene_pad, 1, 0, &down) && !down);
    dualsense_bow_state(DS_BOW_SHOT, g_now_ns);
    sound_pair("Bow_Release", "FireArrow_Shoot", .085f);
    assert(active_voice(SPK_VOICE_BOW_TWANG) == 1);
    o = scene_tick(DS_CLEAR);
    assert(mock_last_effect[10] == 0x05 && o.right > o.left && o.spk > 0);
    dualsense_bow_state(DS_BOW_IDLE, g_now_ns);
    for (int i = 0; i < 12; i++) scene_tick(DS_CLEAR);
    assert(led_sent_pled == 0x04 && mock_led_rgb[1] >= 212 && mock_led_rgb[2] <= 58);
    sound_pair("Mt_Stone_Pl_MoveSlow_HeelL", "Mt_Stone_Pl_LandMiddle", .085f);
    expect_voices(1, 1);
    o = scene_tick(DS_CLEAR);
    assert(o.left > 0 && o.right > 0 && o.spk > 0);
    dualsense_reset();
    puts("[PASS] 24. Wet grass/stone, slow-motion draw, elemental release, cleared sky and one landing");
}

static void test_device_fallback(void) {
    mock_channels = 2;
    start_scene(DS_RAIN);
    assert(!mock_audio_cb && !last_suppress_rumble && !g_spk_hw_active);
    assert(mock_led_rgb[1] == 125);
    mock_channels = 4;
    g_now_ns += MS(2100);
    scene_frame(DS_RAIN);
    assert(mock_audio_cb && last_suppress_rumble && g_spk_hw_active);
    bool down;
    dualsense_bind_triggers(PADB_LTRIGGER, ACT_NONE, PADB_RTRIGGER, ACT_NONE, false);
    dualsense_trigger_pulled(scene_pad, 0, 20000, &down);
    dualsense_bow_state(DS_BOW_DRAW, g_now_ns);
    scene_frame(DS_RAIN);
    assert(tsent.l[0] == 0x21);
    g_now_ns += MS(50);
    dualsense_update(scene_pad, false, TENSION_NONE);
    hid_flush();
    assert(mock_last_effect[10] == 0x05 && mock_last_effect[21] == 0x05);
    assert(!g_spk_hw_active && !world_output);
    dualsense_pad_closed(scene_pad);
    mock_pad_type = SDL_GAMEPAD_TYPE_XBOXONE;
    unsigned pending = mock_effect_count;
    scene_frame(DS_CLEAR);
    assert(!mock_audio_cb && !last_suppress_rumble && mock_effect_count == pending);
    mock_pad_type = SDL_GAMEPAD_TYPE_PS5;
    g_now_ns += MS(2100);
    scene_frame(DS_CLEAR);
    assert(mock_audio_cb && tsent.l[0] == 0x05 && tsent.r[0] == 0x05);
    Output o = capture(2400);
    assert(o.peak == 0 && o.spk == 0);
    dualsense_reset();
    puts("[PASS] 25. Stereo fallback, quad recovery, left-handed focus loss, virtual Xbox and USB reconnect");
}

static void test_material_layers(void) {
    start_scene(DS_HEAVY_SNOW);
    sound_pair("Mt_GrassLong_Pl_MoveFast_", "Mt_HeavySnow_Pl_MoveNaked_L", .085f);
    expect_voices(1, 1);
    assert(active_voice(SPK_VOICE_STEP_SNOW) == 1);
    int thick_voice = g_spk_slots[0].len, thick_grip = slots[0].len;
    start_scene(DS_HEAVY_SNOW);
    sound_event("Mt_SnowShallow_Pl_MoveNaked_L", .085f);
    expect_voices(1, 1);
    assert(g_spk_slots[0].len < thick_voice && slots[0].len < thick_grip);

    start_scene(DS_CLEAR);
    sound_pair("Mt_Soil_Pl_MoveNormal_HeelR", "Water_Pl_MoveMdlDepthNormal", .085f);
    expect_voices(2, 2);
    assert(active_voice(SPK_VOICE_STEP_WATER) == 1);
    start_scene(DS_CLEAR);
    sound_pair("Water_Pl_MoveShallowSlow", "Mt_Wood_Pl_MoveNormal_HeelL", .085f);
    expect_voices(1, 1);
    assert(!active_voice(SPK_VOICE_STEP_WATER));
    sound_event("Water_Pl_MoveShallowSlow", .085f);
    expect_voices(2, 2);
    assert(active_voice(SPK_VOICE_STEP_WATER) == 1);
    // Secondary Toe scuff (snd->light) emits VCM grip texture but ZERO duplicate speaker step!
    start_scene(DS_SNOW);
    sound_event("Mt_Snow_Pl_MoveNormal_ToeL", .085f);
    Output toe_o = capture(2400);
    assert(toe_o.spk == 0.0 && toe_o.peak > 0.0f);
    sound_event("Mt_IceHard_Pl_MoveNormal_ToeR", .085f);
    Output ice_toe = capture(2400);
    assert(ice_toe.spk == 0.0 && ice_toe.peak > 0.0f);

    dualsense_reset();
    puts("[PASS] 26. Long grass over thick snow, shallow snow, wet wood vs independent shallow/medium water & Toe speaker suppression");
}

static void test_storm_recovery(void) {
    start_scene(DS_THUNDERSTORM);
    sound_event("SE_WeatherThunder", .04f);
    Output far = capture(2400);
    g_now_ns += MS(60);
    scene_frame(DS_THUNDERSTORM);
    int far_red = mock_led_rgb[0];
    g_now_ns += MS(170);
    scene_frame(DS_THUNDERSTORM);
    assert(far_red > 85 && far_red < 155 && mock_led_rgb[0] <= far_red);
    start_scene(DS_THUNDERSTORM);
    sound_event("SE_WeatherThunder", .55f);
    Output near = capture(2400);
    // Thunder stays strictly on VCM + RGB flash (0 controller speaker output).
    assert(far.spk == 0 && near.spk == 0 && far.peak > 0 && far.peak < .5f * near.peak);

    // Storm lightning strike fires immediate VCM impact + cold-white double-flash, with zero micro-speaker thunder noise
    // and zero yellow DS_GLOW_SHOCK leak on distant lightning bolts.
    start_scene(DS_THUNDER_RAIN);
    sound_event("SE_BLasBos_ThunderFallFar", .55f);
    assert(!glow_ns[DS_GLOW_SHOCK] && glow_ns[DS_GLOW_FLASH] == g_now_ns);
    g_now_ns += MS(600);
    scene_frame(DS_THUNDER_RAIN);
    sound_event("SE_BLasBos_ThunderFallNear", .55f);
    assert(!glow_ns[DS_GLOW_SHOCK] && glow_ns[DS_GLOW_FLASH] == g_now_ns);
    Output bolt_o = capture(2400);
    assert(bolt_o.spk == 0 && bolt_o.peak > 0);
    g_now_ns += MS(600);
    scene_frame(DS_THUNDER_RAIN);
    sound_event("SE_WeatherThunder", .55f);
    Output follow_o = capture(2400);
    assert(follow_o.spk == 0 && follow_o.peak > 0);

    mock_cur_q = 9;
    start_scene(DS_THUNDER_RAIN);
    sound_event("Sys_HeartAlert_L", .085f);
    expect_voices(0, 0);
    assert(!dualsense_low_hp_active() && !glow_ns[DS_GLOW_LOW_LIFE]);
    mock_cur_q = 4;
    start_scene(DS_THUNDER_RAIN);
    assert(dualsense_low_hp_active() && !mock_led_rgb[1] && !mock_led_rgb[2]);
    sound_event("EV_HeavyRain", .009f);
    capture(2400);
    float initial = g_spk_rain_heavy;
    assert(initial > 0);
    g_now_ns += MS(60);
    sound_event("SE_WeatherThunder", .55f);
    scene_frame(DS_THUNDER_RAIN);
    assert(mock_led_rgb[0] == 220);
    capture(2400);
    assert(g_spk_rain_heavy > 0 && g_spk_rain_heavy < initial * .5f);
    g_now_ns += MS(60);
    dualsense_hurt(4);
    mock_cur_q = 0;
    scene_frame(DS_THUNDER_RAIN);
    assert(mock_led_rgb[0] == 255 && !mock_led_rgb[1] && !mock_led_rgb[2]);
    assert(!dualsense_low_hp_active());
    g_now_ns += MS(100);
    mock_cur_q = 12;
    sound_event("Pl_KagoHeel", .085f);
    scene_frame(DS_THUNDER_RAIN);
    assert(mock_led_rgb[0] == 255 && !mock_led_rgb[1]);
    g_now_ns += MS(700);
    scene_frame(DS_THUNDER_RAIN);
    assert(mock_led_rgb[0] == 55 && mock_led_rgb[1] == 225 && mock_led_rgb[2] == 255);
    g_now_ns += MS(3500);
    scene_frame(DS_THUNDER_RAIN);
    assert(mock_led_rgb[0] == 54 && mock_led_rgb[1] == 81 && !dualsense_low_hp_active());
    mock_cur_q = -1;
    dualsense_reset();
    puts("[PASS] 27. Distant vs near thunder, no false heart cue, low HP, thunder, damage, Mipha and current sky");
}

static void test_cutscenes_movies_and_dialogue(void) {
    // 1. Session mode resolution priority: Pause/Menu/Loading/Title/UI/Unfocus > Movie > Dialogue > In-Event > Play
    assert(ds_resolve_session_mode(false, false, false, false, false, true,  false, false, false) == DS_MODE_PLAY);
    assert(ds_resolve_session_mode(false, false, false, false, false, true,  false, true,  false) == DS_MODE_CUTSCENE);
    assert(ds_resolve_session_mode(false, false, false, false, false, true,  true,  false, false) == DS_MODE_CUTSCENE);
    assert(ds_resolve_session_mode(false, false, false, false, false, true,  true,  true,  true ) == DS_MODE_CUTSCENE);
    assert(ds_resolve_session_mode(false, false, false, false, false, true,  false, true,  true ) == DS_MODE_DIALOGUE);
    assert(ds_resolve_session_mode(false, false, true,  false, false, true,  true,  true,  false) == DS_MODE_PAUSED);
    assert(ds_resolve_session_mode(false, false, false, false, false, false, true,  true,  false) == DS_MODE_PAUSED);
    assert(ds_resolve_session_mode(true,  false, false, false, false, true,  false, true,  false) == DS_MODE_PAUSED);
    assert(ds_resolve_session_mode(false, true,  false, false, false, true,  false, true,  false) == DS_MODE_PAUSED);
    assert(ds_resolve_session_mode(false, false, false, false, true,  true,  true,  false, false) == DS_MODE_PAUSED);

    // 2. Real-time in-engine cutscene (in_event=true, !dialogue):
    //    - Native nn::hid HD Rumble MUST pass straight through (never wiped on PLAY -> CUTSCENE!)
    //    - Adaptive triggers MUST immediately release to 0x05 even if bow was drawn entering the cutscene
    //    - Extended FX VCM & controller speaker MUST be 100% silent (pure native_only)
    //    - Main-speaker ducking MUST be OFF (1.0f) so cutscene voices/music stay untouched
    //    - RGB Lightbar MUST go pure #000000 cinema blackout (not menu dark green #084614!)
    start_scene(DS_RAIN);
    g_battle = true;
    mock_cur_q = 4;  // Low HP before cutscene
    bool down = false;
    assert(dualsense_trigger_pulled(scene_pad, 1, 26000, &down) && down);
    dualsense_bow_state(DS_BOW_DRAW, g_now_ns);
    g_now_ns = MS(120650);  // Align with beat-1 peak of 900 ms Low-HP heartbeat (120650 % 900 = 50 ms)
    scene_frame(DS_RAIN);
    assert(tsent.r[0] == 0x21);
    assert(mock_led_rgb[0] > 150 && mock_led_rgb[1] == 0 && mock_led_rgb[2] == 0);  // Bow heavy + bright low-HP red active in gameplay

    // Start cutscene while native HD Rumble (e.g., Sheikah Tower rising) is active
    g_vib[0] = (VibrationValue){.low_amplitude = 0.75f, .low_frequency = 120.0f, .high_amplitude = 0.35f, .high_frequency = 280.0f};
    g_vib[1] = g_vib[0];
    g_in_event = true;
    g_now_ns += MS(70);
    scene_frame(DS_RAIN);
    assert(native_vcm_output && !world_output);
    assert(tsent.r[0] == 0x05 && tsent.l[0] == 0x05);  // Triggers immediately SLACK!
    assert(!atomic_load(&g_spk_hw_active));             // Main-speaker ducking OFF (1.0f)!
    assert(dualsense_speaker_duck_for(DS_SPEAKER_FOCUSED, atomic_load(&g_spk_hw_active), false, DS_DUCK_CATB) == 1.0f);
    assert(mock_led_rgb[0] == 0 && mock_led_rgb[1] == 0 && mock_led_rgb[2] == 0);  // Cinema blackout #000000!

    // Fire footsteps, rain, thunder during cutscene: speaker MUST stay 0.0, native HD Rumble MUST play!
    sound_event("EV_HeavyRain", .05f);
    sound_event("Mt_Stone_Pl_MoveNormal_HeelR", .15f);
    sound_event("SE_WeatherThunder", .65f);
    Output cut_native = capture(2400);
    assert(cut_native.spk == 0.0 && cut_native.peak > 0.50f);

    // Zero native rumble during cutscene -> BOTH speaker and VCM must be 0.0 for footsteps/rain/thunder!
    vibration_clear();
    capture(2400);  // let 2 ms native actuator envelope settle to 0
    sound_event("Mt_Stone_Pl_MoveNormal_HeelL", .20f);
    sound_event("SE_WeatherThunder", .80f);
    Output cut_quiet = capture(2400);
    assert(cut_quiet.spk == 0.0 && cut_quiet.peak < 1e-4f);

    // 3. Mid-cutscene PAUSE / UNFOCUS MUST immediately silence native HD Rumble (zero stale carryover!)
    g_vib[0] = (VibrationValue){.low_amplitude = 0.80f, .low_frequency = 140.0f, .high_amplitude = 0.0f, .high_frequency = 320.0f};
    g_vib[1] = g_vib[0];
    assert(capture(2400).peak > 0.50f);
    g_paused = true;
    g_now_ns += MS(70);
    scene_frame(DS_RAIN);
    assert(!native_vcm_output && !world_output);
    assert(mock_led_rgb[0] == 8 && mock_led_rgb[1] == 70 && mock_led_rgb[2] == 20);  // Pause menu dark green
    Output paused_mid_cut = capture(2400);
    assert(paused_mid_cut.peak == 0.0f && paused_mid_cut.spk == 0.0);
    g_paused = false;

    // 4. Blood Moon cutscene (Demo011_0 / BloodyMoonRelief) keeps subtle dark crimson breath instead of full blackout
    g_blood_moon_event = true;
    g_now_ns += MS(70);
    scene_frame(DS_CLEAR);
    assert(mock_led_rgb[0] >= 35 && mock_led_rgb[0] <= 120 && mock_led_rgb[1] <= 8 && mock_led_rgb[2] <= 15);
    g_blood_moon_event = false;
    g_in_event = false;

    // 5. Pre-rendered WebM/MP4 movie (g_movie_playing_ui=true, even without in_event, e.g. Album Memory replay):
    //    - Triggers SLACK, cinema blackout #000000, pure native_only VCM passthrough, speaker 0.0, ducking OFF!
    g_movie_playing_ui = true;
    g_vib[0] = (VibrationValue){.low_amplitude = 0.65f, .low_frequency = 110.0f, .high_amplitude = 0.0f, .high_frequency = 320.0f};
    g_vib[1] = g_vib[0];
    g_now_ns += MS(70);
    scene_frame(DS_RAIN);
    assert(native_vcm_output && !world_output);
    assert(mock_led_rgb[0] == 0 && mock_led_rgb[1] == 0 && mock_led_rgb[2] == 0);
    assert(tsent.r[0] == 0x05 && tsent.l[0] == 0x05);
    Output mov_o = capture(2400);
    assert(mov_o.spk == 0.0 && mov_o.peak > 0.40f);
    g_movie_playing_ui = false;
    vibration_clear();

    // 6. NPC Dialogue (dialogue=true, !movie):
    //    - Preserves calm scene ambient weather color (rain blue #147DC3, NOT menu dark green #084614, NOT combat/low-HP red!)
    //    - Native HD Rumble allowed, triggers SLACK, speaker silent, ducking OFF!
    g_dialogue_ui = true;
    g_in_event = true;
    g_now_ns += MS(600);  // allow smooth sky_color crossfade from Step 4 DS_CLEAR -> DS_RAIN to settle
    scene_frame(DS_RAIN);
    assert(native_vcm_output && !world_output);
    assert(mock_led_rgb[0] == 20 && mock_led_rgb[1] == 125 && mock_led_rgb[2] == 195);  // Rain ambient preserved!
    assert(tsent.r[0] == 0x05 && tsent.l[0] == 0x05);
    assert(!atomic_load(&g_spk_hw_active));
    g_dialogue_ui = false;
    g_in_event = false;

    // 7. 5 White Player LEDs during Cutscene & Dialogue: hold steady unlocked-ready Champions (no snap to 0x04, no blinking!)
    PlayerLedState ps_all = {.pinfo_ok = true, .unlocked = 0x0F, .r_wind = true, .r_fire = true, .r_elec = true, .r_water = true, .crouched = true};
    PlayerLedState ps_cd  = {.pinfo_ok = true, .unlocked = 0x0F, .r_wind = true, .r_fire = false, .r_elec = true, .r_water = true, .crouched = true};
    uint8_t pled = 0, mute = 0;
    bool fade = true, set_p = false, set_m = false;
    compute_player_leds(g_now_ns, 0, DS_MODE_CUTSCENE, true, &ps_all, &pled, &fade, &mute, &set_p, &set_m);
    assert(set_p && !set_m && pled == 0x1Fu && !fade);  // Stays all 5 solid, zero crouch/slowmo blink!
    compute_player_leds(g_now_ns, 0, DS_MODE_CUTSCENE, false, &ps_cd, &pled, &fade, &mute, &set_p, &set_m);
    assert(set_p && pled == (0x01u | 0x04u | 0x08u | 0x10u) && !fade);  // Cooldown LED steady off (no cinema blinking!)
    compute_player_leds(g_now_ns, 0, DS_MODE_DIALOGUE, false, &ps_all, &pled, &fade, &mute, &set_p, &set_m);
    assert(set_p && pled == 0x1Fu && !fade);

    // 8. Returning to PLAY cleanly restores live scene color & speaker
    g_battle = false;
    mock_cur_q = 12;
    dualsense_bow_state(DS_BOW_IDLE, g_now_ns);
    g_now_ns += MS(70);
    scene_frame(DS_RAIN);
    assert(native_vcm_output && world_output);
    assert(mock_led_rgb[0] == 20 && mock_led_rgb[1] == 125 && mock_led_rgb[2] == 195);
    assert(atomic_load(&g_spk_hw_active));

    mock_cur_q = -1;
    dualsense_reset();
    puts("[PASS] 28. Cutscenes, pre-rendered movies, Blood Moon cutscene, NPC dialogue, mid-cutscene pause & native_only VCM");
}

static void test_shrine_ceremonies_and_warp(void) {
    start_scene(DS_CLEAR);

    // Prepare synthetic 48 kHz PCM envelopes:
    //  - DS_CERE_TERM_DRIP (Guidance Stone droplet): silent 0..50 ms, bright peak 50..250 ms
    //  - DS_CERE_PRIEST_BREAK (Shrine barrier shatter): silent 0..100 ms, strong burst 100..250 ms
    //  - DS_CERE_WARP_IN (Fast Travel departure): swirling sustained 0..300 ms
    static int16_t drip_pcm[48000 / 2];
    static int16_t break_pcm[48000 / 2];
    static int16_t warp_pcm[48000 / 2];
    memset(drip_pcm, 0, sizeof drip_pcm);
    memset(break_pcm, 0, sizeof break_pcm);
    memset(warp_pcm, 0, sizeof warp_pcm);
    for (int i = 2400; i < 12000; i++) drip_pcm[i] = (int16_t)(24000.0 * sin((double)i * 0.08));
    for (int i = 4800; i < 14400; i++) break_pcm[i] = (int16_t)(28000.0 * sin((double)i * 0.11));
    for (int i = 0; i < 19200; i++)    warp_pcm[i] = (int16_t)(26000.0 * sin((double)i * 0.07));

    int16_t c_drip[16]  = {11, 22, 33, 44, 55, 66, 77, 88, 101, 102, 103, 104, 105, 106, 107, 108};
    int16_t c_break[16] = {21, 32, 43, 54, 65, 76, 87, 98, 201, 202, 203, 204, 205, 206, 207, 208};
    int16_t c_warp[16]  = {31, 42, 53, 64, 75, 86, 97, 18, 301, 302, 303, 304, 305, 306, 307, 308};
    cere_register_coef((const uint8_t *)c_drip,  DS_CERE_TERM_DRIP);
    cere_register_coef((const uint8_t *)c_break, DS_CERE_PRIEST_BREAK);
    cere_register_coef((const uint8_t *)c_warp,  DS_CERE_WARP_IN);
    assert(cere_commit_pcm16(drip_pcm,  sizeof drip_pcm  / 2, 48000, DS_CERE_TERM_DRIP));
    assert(cere_commit_pcm16(break_pcm, sizeof break_pcm / 2, 48000, DS_CERE_PRIEST_BREAK));
    assert(cere_commit_pcm16(warp_pcm,  sizeof warp_pcm  / 2, 48000, DS_CERE_WARP_IN));
    assert(g_cere[DS_CERE_PRIEST_BREAK].env[0] == 0 && g_cere[DS_CERE_PRIEST_BREAK].env[15] > 200);

    // 1. Guidance Stone Rune Download (Demo003_0): in_event=true -> DS_MODE_CUTSCENE
    //    - Speaker stays 0.0 (cinema quiet), VCM follows exact droplet envelope, RGB glows Ancient Sheikah Blue (#1EA8FF)!
    g_in_event = true;
    g_now_ns += MS(70);
    scene_frame(DS_CLEAR);
    assert(mock_led_rgb[0] == 0 && mock_led_rgb[1] == 0 && mock_led_rgb[2] == 0);  // Ordinary cutscene still #000000!

    dualsense_speaker_on_voice(0xAAA1ull, c_drip);
    dualsense_speaker_on_voice(0xAAA2ull, c_drip);  // Stereo Ch 1 deduped by 600 ms cooldown -> only 1 slot!
    int active_slots = 0;
    for (int i = 0; i < CERE_SLOTS; i++) if (atomic_load(&g_cere_slots[i].state) == 2) active_slots++;
    assert(active_slots == 1);

    Output drip_pre = capture(1920);  // first 40 ms strictly inside 50 ms silent intro -> 0 VCM, 0 speaker
    assert(drip_pre.spk == 0.0 && drip_pre.peak < 1e-4f);
    Output drip_hit = capture(3600);  // 40..115 ms droplet impact -> strong VCM, 0 speaker!
    assert(drip_hit.spk == 0.0 && drip_hit.peak > 0.35f);
    g_now_ns += MS(100);
    scene_frame(DS_CLEAR);
    assert(mock_led_rgb[2] > 180 && mock_led_rgb[1] > 100 && mock_led_rgb[0] < 45);  // Ancient Sheikah Blue!

    // 2. Shrine Monk Barrier Shatter / Spirit Orb (Demo033_0): silent intro -> burst -> Sacred Gold RGB -> skip fade-out!
    cere_clear_slots();
    g_now_ns += MS(700);
    scene_frame(DS_CLEAR);
    dualsense_speaker_on_voice(0xBBB1ull, c_break);
    Output brk_pre = capture(4096);  // 0..85 ms strictly inside 100 ms silent intro -> 0 VCM
    assert(brk_pre.spk == 0.0 && brk_pre.peak < 1e-4f);
    Output brk_hit = capture(4096);  // 85..170 ms shatter -> strong VCM!
    assert(brk_hit.spk == 0.0 && brk_hit.peak > 0.40f);
    g_now_ns += MS(150);
    scene_frame(DS_CLEAR);
    assert(mock_led_rgb[0] > 180 && mock_led_rgb[1] > 150 && mock_led_rgb[2] < 120);  // Sacred Gold (#FFD86E)!

    // Pressing '+' to skip cutscene drops the audio voice -> smooth 25 ms fade-out to exact silence!
    dualsense_speaker_drop_voice(0xBBB1ull);
    capture(2400);  // 50 ms > 25 ms fade -> completely silent!
    Output after_skip = capture(2400);
    assert(after_skip.peak < 1e-4f && after_skip.spk == 0.0);

    // 3. Fast Travel Warp (Demo005_0): stereo L/R swirl VCM + Sheikah Warp Cyan (#28C8FF), cleared on loading screen!
    g_now_ns += MS(700);
    scene_frame(DS_CLEAR);
    dualsense_speaker_on_voice(0xCCC1ull, c_warp);
    Output warp_o = capture(4096);
    assert(warp_o.spk == 0.0 && warp_o.peak > 0.30f && fabs(warp_o.left - warp_o.right) > 1e-3);
    g_now_ns += MS(100);
    scene_frame(DS_CLEAR);
    assert(mock_led_rgb[2] > 180 && mock_led_rgb[1] > 140 && mock_led_rgb[0] < 60);  // Sheikah Warp Cyan!

    // Entering loading screen immediately clears ceremony VCM & restores steady pause/loading state (zero replay after load!)
    g_loading_ui = true;
    g_now_ns += MS(70);
    scene_frame(DS_CLEAR);
    assert(!native_vcm_output && capture(2400).peak == 0.0f);
    g_loading_ui = false;
    g_in_event = false;
    g_now_ns += MS(70);
    scene_frame(DS_CLEAR);
    assert(capture(2400).peak == 0.0f);

    dualsense_reset();
    puts("[PASS] 29. Shrine Guidance Stone rune download, Spirit Orb shatter/skip fade, & Fast Travel warp VCM + RGB");
}

static void test_systemic_event_and_movie_regressions(void) {
    // 1. Mini-events that run inside BotW's EventMgr (in_event=true: chest open/kick, cooking pot, Korok,
    //    Fairy/Mipha resurrection, heart refill, quest clear) MUST produce pure VCM haptics (peak > 0, spk == 0.0)
    //    instead of being silently dropped as DS_PAUSED, while footsteps/rain/thunder stay 100% blocked!
    start_scene(DS_RAIN);
    g_in_event = true;
    g_now_ns += MS(70);
    scene_frame(DS_RAIN);
    assert(native_vcm_output && !world_output);
    assert(dualsense_fx_weather(g_now_ns) == DS_CUTSCENE);

    static const char *const mini_events[] = {
        "TboxFieldStone_Open", "TboxFieldMetal_Kicked", "SE_Pot_Jump",
        "FindKorog_Solve", "Fairy_Resurrection", "Pl_KagoHeel", "SE_S_HP_GAUGE_UP",
    };
    for (size_t i = 0; i < sizeof mini_events / sizeof *mini_events; i++) {
        g_now_ns += MS(80);
        scene_frame(DS_RAIN);
        sound_event(mini_events[i], .18f);
        Output mo = capture(2400);
        assert(mo.spk == 0.0 && mo.peak > 0.05f);  // Pure VCM haptic live, ZERO speaker leak!
    }
    // Drain slots, then verify non-allowlisted world cues (steps, rain, thunder, guard) stay strictly 0 during in_event!
    g_paused = true;
    g_now_ns += MS(70);
    scene_frame(DS_RAIN);
    assert(!native_vcm_output && capture(2400).peak == 0.0f);
    g_paused = false;
    g_now_ns += MS(70);
    scene_frame(DS_RAIN);
    sound_event("Mt_Stone_Pl_MoveNormal_HeelR", .20f);
    sound_event("EV_HeavyRain", .05f);
    sound_event("SE_WeatherThunder", .75f);
    sound_event("Guard_", .20f);
    Output blocked_o = capture(2400);
    assert(blocked_o.spk == 0.0 && blocked_o.peak < 1e-4f);

    // Real pause menu MUST still kill mini-events immediately!
    g_paused = true;
    g_now_ns += MS(70);
    scene_frame(DS_RAIN);
    sound_event("TboxFieldStone_Open", .20f);
    assert(capture(2400).peak == 0.0f);
    g_paused = false;
    g_in_event = false;

    // 2. Pre-rendered WebM/MP4 movie > 500 ms VFR stall regression:
    //    3D rt_vfr_update() pauses while FFmpeg decodes WebM memories (>500 ms without dualsense_frame()!).
    //    dualsense_update() MUST stay in DS_MODE_CUTSCENE (#000000 cinema blackout + native_vcm_output == true),
    //    NEVER dropping to DS_MODE_PAUSED (menu dark green #084614) or wiping native movie HD rumble!
    start_scene(DS_CLEAR);
    g_movie_playing_ui = true;
    g_vib[0] = (VibrationValue){.low_amplitude = 0.70f, .low_frequency = 115.0f, .high_amplitude = 0.0f, .high_frequency = 320.0f};
    g_vib[1] = g_vib[0];
    g_now_ns += MS(70);
    scene_frame(DS_CLEAR);
    assert(native_vcm_output && mock_led_rgb[0] == 0 && mock_led_rgb[1] == 0 && mock_led_rgb[2] == 0);

    // Advance 1,500 ms (> 500 ms play_ns watchdog) calling ONLY dualsense_update() — ZERO dualsense_frame() calls!
    g_now_ns += MS(1500);
    dualsense_update(scene_pad, true, TENSION_NONE);
    hid_flush();
    assert(native_vcm_output && !world_output);
    assert(mock_led_rgb[0] == 0 && mock_led_rgb[1] == 0 && mock_led_rgb[2] == 0);  // Still cinema black, NOT #084614!
    Output movie_late = capture(2400);
    assert(movie_late.spk == 0.0 && movie_late.peak > 0.45f);  // Native movie rumble STILL alive past 500 ms!

    // Loading screen during/after movie still cleanly enters PAUSED and zeroes native rumble!
    g_loading_ui = true;
    g_now_ns += MS(70);
    dualsense_update(scene_pad, true, TENSION_NONE);
    hid_flush();
    assert(!native_vcm_output && capture(2400).peak == 0.0f);
    g_loading_ui = false;
    g_movie_playing_ui = false;
    vibration_clear();

    // 3. Additional milestone ceremony streams (Goddess Statue / Master Sword / Tower) follow same 100 Hz envelope path
    start_scene(DS_CLEAR);
    static int16_t ms_pcm[48000 / 2];
    memset(ms_pcm, 0, sizeof ms_pcm);
    for (int i = 2400; i < 16800; i++) ms_pcm[i] = (int16_t)(26000.0 * sin((double)i * 0.09));
    int16_t c_ms[16] = {41, 52, 63, 74, 85, 96, 17, 28, 401, 402, 403, 404, 405, 406, 407, 408};
    cere_register_coef((const uint8_t *)c_ms, DS_CERE_MS_ENERGY);
    assert(cere_commit_pcm16(ms_pcm, sizeof ms_pcm / 2, 48000, DS_CERE_MS_ENERGY));
    g_in_event = true;
    g_now_ns += MS(70);
    scene_frame(DS_CLEAR);
    dualsense_speaker_on_voice(0xDDD1ull, c_ms);
    assert(capture(1920).peak < 1e-4f);  // silent 0..40 ms
    Output ms_o = capture(3600);
    assert(ms_o.spk == 0.0 && ms_o.peak > 0.35f);
    g_now_ns += MS(100);
    scene_frame(DS_CLEAR);
    assert(mock_led_rgb[0] > 180 && mock_led_rgb[1] > 140);  // Sacred Gold glow during Master Sword pull!

    // 4. Hestu Maraca Dance (Demo707_0: Event_BGM_KorogMinister.bfstm) + Pouch Extend (Sys_Pouch_Extend.bfstm)
    //    must drive bouncy L/R alternating VCM grip shakes and golden lightbar inside AllPauseAndHide cutscenes!
    dualsense_speaker_drop_voice(0xDDD1ull);
    capture(2400);
    int16_t c_hestu[16] = {71, 72, 73, 74, 75, 76, 77, 78, 501, 502, 503, 504, 505, 506, 507, 508};
    cere_register_coef((const uint8_t *)c_hestu, DS_CERE_HESTU_BGM);
    assert(cere_commit_pcm16(ms_pcm, sizeof ms_pcm / 2, 48000, DS_CERE_HESTU_BGM));
    dualsense_speaker_on_voice(0xDDD2ull, c_hestu);
    capture(1920);
    Output h_o = capture(3600);
    assert(h_o.spk == 0.0 && h_o.left > 0.30f && h_o.right > 0.30f);
    g_now_ns += MS(100);
    scene_frame(DS_CLEAR);
    assert(mock_led_rgb[0] > 180 && mock_led_rgb[1] > 140);  // Sacred Gold pulse during Hestu dance!
    g_in_event = false;

    dualsense_reset();
    puts("[PASS] 30. Systemic regressions: in-event mini-events (chest/cook/Korok/Mipha), WebM >500ms stall, Hestu dance & milestone envelopes");
}

static void test_sw_runtime_bridges(void) {
    // 1. ds_frame_real_pause() + ds_resolve_session_mode(): covers production PAUSE_STATE 0/1/2/4,
    //    AllPauseAndHide inside cutscenes, and Quick Wheel inside vs outside events.
    assert(!ds_frame_real_pause(false, false, false, false, false));  // normal play
    assert( ds_frame_real_pause(true,  false, false, false, false));  // PAUSE_STATE == 2 pause/inventory/map
    assert( ds_frame_real_pause(false, true,  false, false, false));  // title screen
    assert( ds_frame_real_pause(false, false, true,  false, false));  // quick wheel during play -> pause triggers/steps
    assert(!ds_frame_real_pause(false, false, true,  true,  false));  // inside cutscene -> quick_ui/pause bits ignored
    assert(!ds_frame_real_pause(false, false, true,  false, true ));  // inside WebM movie -> ignored
    assert( ds_resolve_session_mode(false, false, ds_frame_real_pause(false, false, false, true, false),
                                    false, false, true, false, true, false) == DS_MODE_CUTSCENE);
    assert( ds_resolve_session_mode(false, false, ds_frame_real_pause(false, false, false, true, false),
                                    false, false, true, false, true, true ) == DS_MODE_DIALOGUE);

    // 2. ds_eval_player_memory() against synthetic BotW 1.9.0 Player struct (0x2004 bytes):
    //    - Fresh save initializes c_wind/c_elec/c_fire to 3 with Clear_Remains* == false -> unlocked MUST stay 0!
    static uint8_t pmem[0x2004];
    memset(pmem, 0, sizeof pmem);
    int32_t three = 3, zero = 0;
    float max_stam = 1400.0f, cd_active = 42.5f;
    uint32_t f_guard = 0x10u, f_crouch = 4u, f_tired = 0x00100000u;
    memcpy(pmem + 0xc40,  &f_guard,  4);
    memcpy(pmem + 0xcec,  &f_crouch, 4);
    memcpy(pmem + 0xc44,  &f_tired,  4);
    memcpy(pmem + 0x186c, &max_stam, 4);
    memcpy(pmem + 0x1ccc, &three,    4);  // c_wind = 3 (fresh save default!)
    memcpy(pmem + 0x1cd0, &three,    4);  // c_elec = 3 (fresh save default!)
    memcpy(pmem + 0x1cd4, &three,    4);  // c_fire = 3 (fresh save default!)

    DsPlayerMemSnapshot snap = {0};
    ds_eval_player_memory(pmem, sizeof pmem, true, &snap);
    assert(snap.valid && snap.guard_raised && snap.crouched && snap.game_tired);
    assert(fabsf(snap.max_stamina - 1400.0f) < 1e-3f);
    assert(snap.unlocked == 0 && !snap.r_wind && !snap.r_fire && !snap.r_elec && !snap.r_water);

    // Unlock Wind + Water via Clear_Remains*, put Wind on cooldown, verify exact ready/cooldown split
    snap.clear_wind = true;
    snap.clear_water = true;
    memcpy(pmem + 0x1ccc, &zero, 4);
    memcpy(pmem + 0x1df8, &cd_active, 4);
    ds_eval_player_memory(pmem, sizeof pmem, true, &snap);
    assert(snap.unlocked == (1 | 8) && !snap.r_wind && snap.r_water && !snap.r_fire && !snap.r_elec);

    // In cutscene (play=false): guard/crouch/tired MUST stay false while unlocked/ready stay readable for steady LEDs!
    ds_eval_player_memory(pmem, sizeof pmem, false, &snap);
    assert(snap.valid && !snap.guard_raised && !snap.crouched && !snap.game_tired);
    assert(snap.unlocked == (1 | 8) && snap.r_water);

    // Too-small / NULL buffer safely returns valid=false
    ds_eval_player_memory(pmem, 0x100, true, &snap);
    assert(!snap.valid);

    // 3. VFR slot 0 Bullet Time vs non-slot-0 melee hitstop & context gate
    uint8_t vfr[0x90];
    uint8_t slots_mem[4 * 12];
    memset(vfr, 0, sizeof vfr);
    memset(slots_mem, 0, sizeof slots_mem);
    uint32_t nslots = 4;
    float one = 1.0f, slow = 0.05f, nanv = NAN;
    memcpy(vfr + 0x78, &nslots, 4);
    for (int i = 0; i < 4; i++) {
        memcpy(slots_mem + i * 12 + 0x04, &one, 4);
        memcpy(slots_mem + i * 12 + 0x08, &one, 4);
    }
    assert(!ds_vfr_slot0_is_slow(vfr, sizeof vfr, slots_mem, nslots));
    // Melee hitstop slows slot 1 & slot 2 while slot 0 stays 1.0 -> MUST NOT trigger Bullet Time!
    memcpy(slots_mem + 1 * 12 + 0x04, &slow, 4);
    memcpy(slots_mem + 2 * 12 + 0x08, &slow, 4);
    assert(!ds_vfr_slot0_is_slow(vfr, sizeof vfr, slots_mem, nslots));
    // Genuine Bullet Time slows slot 0 -> triggers ONLY with bow/aim/dodge/ongoing context!
    memcpy(slots_mem + 0 * 12 + 0x04, &slow, 4);
    assert( ds_vfr_slot0_is_slow(vfr, sizeof vfr, slots_mem, nslots));
    assert(!ds_slowmo_context_ok(DS_BOW_IDLE, false, false, false));
    assert( ds_slowmo_context_ok(DS_BOW_DRAW, false, false, false));
    assert( ds_slowmo_context_ok(DS_BOW_IDLE, true,  false, false));
    assert( ds_slowmo_context_ok(DS_BOW_IDLE, false, true,  false));
    assert( ds_slowmo_context_ok(DS_BOW_IDLE, false, false, true ));
    // NaN / OOB safety
    memcpy(slots_mem + 0 * 12 + 0x04, &nanv, 4);
    memcpy(slots_mem + 0 * 12 + 0x08, &nanv, 4);
    assert(!ds_vfr_slot0_is_slow(vfr, sizeof vfr, slots_mem, nslots));
    assert(!ds_vfr_slot0_is_slow(vfr, 0x20, slots_mem, nslots));
    puts("[PASS] 31. Production SW_RUNTIME bridges: real_pause, BotW 1.9.0 player memory snapshot & VFR slot 0 gating");
}

static uint32_t ref_ieee_crc32(uint8_t prefix, const uint8_t *data, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t idx = 0; idx <= n; idx++) {
        uint8_t b = (idx == 0) ? prefix : data[idx - 1];
        c ^= b;
        for (int k = 0; k < 8; k++) c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
    }
    return ~c;
}

static void test_bluetooth_haptics_and_transport_handoff(void) {
    // 1. Direct Bluetooth 0x32 3 kHz packet framing, int8 saturation & IEEE 802.3 CRC32 (standard & saxense formats)
    float l[BT_FRAMES], r[BT_FRAMES];
    for (int i = 0; i < BT_FRAMES; i++) {
        l[i] = (i == 0) ? 2.0f : (i == 1) ? -2.0f : (i == 2) ? 0.0f : 0.5f * sinf((float)i * 0.25f);
        r[i] = -l[i];
    }
    uint8_t rep[BT_REPORT];
    for (int sax = 0; sax <= 1; sax++) {
        bt_report(rep, l, r, 7, 42, sax != 0);
        assert(rep[0] == 0x32u && rep[1] == (7u << 4));
        if (sax) {
            assert(rep[2] == 0x91u && rep[3] == 7u && rep[4] == 0xFEu && rep[9] == 0xFFu && rep[10] == 42u);
            assert(rep[11] == 0x92u && rep[12] == BT_FRAMES * 2);
            assert((int8_t)rep[13] == 127 && (int8_t)rep[14] == -128);
            assert((int8_t)rep[15] == -128 && (int8_t)rep[16] == 127);
            assert((int8_t)rep[17] == 0 && (int8_t)rep[18] == 0);
        } else {
            assert(rep[2] == 0x91u && rep[3] == 4u && rep[4] == 0x66u && rep[5] == 48u && rep[6] == 48u && rep[7] == 42u);
            assert(rep[8] == 0x92u && rep[9] == BT_FRAMES * 2);
            assert((int8_t)rep[10] == 127 && (int8_t)rep[11] == -128);
            assert((int8_t)rep[12] == -128 && (int8_t)rep[13] == 127);
            assert((int8_t)rep[14] == 0 && (int8_t)rep[15] == 0);
        }
        uint32_t expected_crc = ref_ieee_crc32(0xA2u, rep, BT_REPORT - 4);
        uint32_t got_crc = (uint32_t)rep[BT_REPORT - 4] | ((uint32_t)rep[BT_REPORT - 3] << 8) |
                           ((uint32_t)rep[BT_REPORT - 2] << 16) | ((uint32_t)rep[BT_REPORT - 1] << 24);
        assert(got_crc == expected_crc);
    }

    // 2. Wired -> Wireless -> Wired transport handoff & Bluetooth 500 ms keepalive suppression (dirty-checked <=20 Hz)
    start_scene(DS_CLEAR);
    assert(mock_audio_cb != NULL);  // USB 4-ch stream open on wired DualSense
    mock_conn = SDL_JOYSTICK_CONNECTION_WIRELESS;
    g_now_ns += MS(100);
    scene_frame(DS_CLEAR);
    assert(mock_audio_cb == NULL);  // USB 4-ch stream MUST close when switching to Bluetooth!

    unsigned fx_before_idle = mock_effect_count;
    unsigned led_before_idle = mock_led_count;
    for (int i = 0; i < 4; i++) {
        g_now_ns += MS(600);  // >500 ms USB keepalive interval; Bluetooth MUST stay completely silent when idle!
        scene_frame(DS_CLEAR);
    }
    assert(mock_effect_count == fx_before_idle && mock_led_count == led_before_idle);

    // Plug USB cable back in -> USB 4-ch stream cleanly reopens after scan window!
    mock_conn = SDL_JOYSTICK_CONNECTION_WIRED;
    g_now_ns += MS(2100);
    scene_frame(DS_CLEAR);
    assert(mock_audio_cb != NULL);
    dualsense_reset();

    // 3. Async BT worker hardening: write-confirmed probe + exponential backoff (5s->10s->20s->40s->60s),
    //    strict 2-controller serial matching (never hijack Player 2), off-thread HID open, and non-blocking hung-write teardown!
    pthread_t main_tid = pthread_self();
    SDL_Gamepad *pad = (SDL_Gamepad *)(uintptr_t)0x5555;
    mock_conn = SDL_JOYSTICK_CONNECTION_WIRELESS;
    mock_pad_path = "/dev/mock-dualsense-p1";
    mock_pad_serial = "d4-2f-4b-26-7f-64";
    atomic_store(&mock_bt_open_ok, true);
    atomic_store(&mock_bt_direct_path_ok, true);
    mock_bt_set_fail(-1, false);
    atomic_store(&mock_bt_opens, 0);
    atomic_store(&mock_bt_closes, 0);
    atomic_store(&mock_bt_write_attempts, 0);
    g_settings.dualsense_haptics = true;
    g_settings.rumble = true;

    // 3a. Read-only / write-denied handle (held by another app): normal SDL rumble NEVER muted + 1 probe write + exponential backoff
    g_now_ns += MS(100);
    assert(!dualsense_update(pad, true, TENSION_NONE));
    pthread_mutex_lock(&bt_lock);
    while (!bt_worker_idle || bt_try_pending) pthread_cond_wait(&bt_state_cond, &bt_lock);
    pthread_mutex_unlock(&bt_lock);
    assert(!dualsense_is_hd_active(pad));
    assert(atomic_load(&mock_bt_opens) == 1 && atomic_load(&mock_bt_closes) == 1);
    assert(atomic_load(&mock_bt_write_attempts) == 1);
    pthread_mutex_lock(&mock_bt_lock);
    assert(mock_bt_open_tid_set && !pthread_equal(mock_bt_open_tid, main_tid));
    pthread_mutex_unlock(&mock_bt_lock);

    const uint64_t delays_ms[] = {5000, 10000, 20000, 40000, 60000};
    for (int step = 0; step < 5; step++) {
        int before = atomic_load(&mock_bt_opens);
        g_now_ns += MS(delays_ms[step] - 500);
        assert(!dualsense_update(pad, true, TENSION_NONE));
        assert(atomic_load(&mock_bt_opens) == before);
        g_now_ns += MS(500);
        assert(!dualsense_update(pad, true, TENSION_NONE));
        pthread_mutex_lock(&bt_lock);
        while (!bt_worker_idle || bt_try_pending) pthread_cond_wait(&bt_state_cond, &bt_lock);
        pthread_mutex_unlock(&bt_lock);
        assert(atomic_load(&mock_bt_opens) == before + 1 && atomic_load(&mock_bt_closes) == before + 1);
    }

    // 3b. Two controllers: direct path fails -> must NEVER steal Player 2 (first in enumeration)!
    dualsense_reset();
    pthread_mutex_lock(&bt_lock);
    while (!bt_worker_idle || bt_try_pending) pthread_cond_wait(&bt_state_cond, &bt_lock);
    pthread_mutex_unlock(&bt_lock);
    mock_bt_set_fail(0, false);
    atomic_store(&mock_bt_direct_path_ok, false);
    int opens_before = atomic_load(&mock_bt_opens);
    mock_pad_serial = "";
    g_now_ns += MS(100);
    assert(!dualsense_update(pad, true, TENSION_NONE));
    pthread_mutex_lock(&bt_lock);
    while (!bt_worker_idle || bt_try_pending) pthread_cond_wait(&bt_state_cond, &bt_lock);
    pthread_mutex_unlock(&bt_lock);
    assert(atomic_load(&mock_bt_opens) == opens_before);

    mock_pad_serial = "d4-2f-4b-26-7f-64";
    g_now_ns += MS(100);
    dualsense_update(pad, true, TENSION_NONE);
    pthread_mutex_lock(&bt_lock);
    while (!atomic_load(&bt_confirmed)) pthread_cond_wait(&bt_state_cond, &bt_lock);
    pthread_mutex_unlock(&bt_lock);
    g_now_ns += MS(20);
    assert(dualsense_update(pad, true, TENSION_NONE) && dualsense_is_hd_active(pad));
    pthread_mutex_lock(&mock_bt_lock);
    assert(!strcmp(mock_bt_last_path, mock_bt_path_p1));
    pthread_mutex_unlock(&mock_bt_lock);

    // 3b2. Short burst of failed writes (>= BT_FALLBACK_FAILS, < BT_MAX_FAILS) temporarily restores normal rumble,
    //      and the next good write MUST re-confirm bt_confirmed so both never play simultaneously!
    g_vib[0] = (VibrationValue){0.7f, 160.0f, 0.4f, 320.0f};
    g_now_ns += MS(20);
    dualsense_frame(false);
    assert(dualsense_update(pad, true, TENSION_NONE));
    int closes_before_transient = atomic_load(&mock_bt_closes);
    mock_bt_set_fail(BT_FALLBACK_FAILS, true);
    pthread_mutex_lock(&bt_lock);
    while (atomic_load(&bt_confirmed)) pthread_cond_wait(&bt_state_cond, &bt_lock);
    pthread_mutex_unlock(&bt_lock);
    g_now_ns += MS(20);
    assert(!dualsense_update(pad, true, TENSION_NONE));  // normal SDL rumble restored during burst
    mock_bt_set_fail(0, false);
    pthread_mutex_lock(&bt_lock);
    while (!atomic_load(&bt_confirmed)) pthread_cond_wait(&bt_state_cond, &bt_lock);
    pthread_mutex_unlock(&bt_lock);
    g_now_ns += MS(20);
    assert(dualsense_update(pad, true, TENSION_NONE) && dualsense_is_hd_active(pad));
    assert(atomic_load(&mock_bt_closes) == closes_before_transient);

    // 3c. Hung SDL_hid_write: switching to USB and dualsense_reset() NEVER block the window thread!
    int closes_before_hang = atomic_load(&mock_bt_closes);
    g_vib[0] = (VibrationValue){0.7f, 160.0f, 0.4f, 320.0f};
    g_now_ns += MS(20);
    dualsense_frame(false);
    assert(dualsense_update(pad, true, TENSION_NONE));
    pthread_mutex_lock(&mock_bt_lock);
    mock_bt_block_writes = true;
    while (!mock_bt_blocked_now) pthread_cond_wait(&mock_bt_cond, &mock_bt_lock);
    pthread_mutex_unlock(&mock_bt_lock);

    mock_conn = SDL_JOYSTICK_CONNECTION_WIRED;
    g_now_ns += MS(2100);
    assert(dualsense_update(pad, true, TENSION_NONE));  // returns immediately and opens USB!
    assert(mock_audio_cb != NULL);
    dualsense_reset();
    assert(mock_audio_cb == NULL);

    pthread_mutex_lock(&mock_bt_lock);
    mock_bt_block_writes = false;
    pthread_cond_broadcast(&mock_bt_cond);
    pthread_mutex_unlock(&mock_bt_lock);
    pthread_mutex_lock(&bt_lock);
    while (!bt_worker_idle || bt_try_pending) pthread_cond_wait(&bt_state_cond, &bt_lock);
    pthread_mutex_unlock(&bt_lock);
    assert(atomic_load(&mock_bt_closes) == closes_before_hang + 1);

    // Restore mock defaults for subsequent suites
    memset(g_vib, 0, sizeof g_vib);
    atomic_store(&mock_bt_open_ok, false);
    atomic_store(&mock_bt_direct_path_ok, true);
    mock_bt_set_fail(0, false);
    mock_pad_path = NULL;
    mock_pad_serial = NULL;
    mock_conn = SDL_JOYSTICK_CONNECTION_WIRED;
    dualsense_reset();
    puts("[PASS] 32. Bluetooth 0x32 CRC32 (std/saxense), confirmed-write + backoff, 2-pad serial match, hung-write teardown & USB<->BT handoff");
}

static void test_ceremony_lightbar_only_eviction_and_bfstm_safety(void) {
    // 1. Lightbar-only mode (dualsense_haptics=false, dualsense_ambient_haptics=false):
    //    6 consecutive ceremonies (> CERE_SLOTS=4) MUST auto-reclaim/evict slots and keep pulsing RGB!
    start_scene(DS_CLEAR);
    g_settings.dualsense_haptics = false;
    g_settings.dualsense_ambient_haptics = false;
    g_settings.dualsense_lightbar = DS_LIGHTBAR_DYNAMIC;
    g_in_event = true;
    g_now_ns += MS(70);
    scene_frame(DS_CLEAR);

    static int16_t short_pcm[48000 / 5];  // 200 ms = 20 bins
    for (int i = 0; i < (int)(sizeof short_pcm / 2); i++)
        short_pcm[i] = (int16_t)(24000.0 * sin((double)i * 0.08));

    static const int ids[6] = {
        DS_CERE_TERM_TOUCH, DS_CERE_TERM_OPEN, DS_CERE_TERM_DRIP,
        DS_CERE_PRIEST_MARK, DS_CERE_PRIEST_PROOF, DS_CERE_WARP_IN,
    };
    int16_t coefs[6][16];
    for (int k = 0; k < 6; k++) {
        for (int j = 0; j < 16; j++) coefs[k][j] = (int16_t)(500 + k * 37 + j * 3);
        cere_register_coef((const uint8_t *)coefs[k], ids[k]);
        assert(cere_commit_pcm16(short_pcm, sizeof short_pcm / 2, 48000, ids[k]));
    }

    // Fire 6 ceremonies back-to-back without ever calling render_ceremony_vcm() or drop_voice()!
    for (int k = 0; k < 6; k++) {
        g_now_ns += MS(70);
        dualsense_speaker_on_voice(0xE000ull + (uint64_t)k, coefs[k]);
        g_now_ns += MS(80);
        scene_frame(DS_CLEAR);
        assert(mock_led_rgb[0] > 0 || mock_led_rgb[1] > 0 || mock_led_rgb[2] > 0);
    }
    // Wait past 200 ms duration -> cere_lightbar_sample() auto-reclaims ALL expired slots back to #000000!
    g_now_ns += MS(300);
    scene_frame(DS_CLEAR);
    assert(mock_led_rgb[0] == 0 && mock_led_rgb[1] == 0 && mock_led_rgb[2] == 0);
    for (int i = 0; i < CERE_SLOTS; i++) assert(atomic_load(&g_cere_slots[i].state) == 0);

    // 2. DS_LIGHTBAR_HEALTH and DS_LIGHTBAR_OFF MUST NOT be overridden by active ceremony glows!
    g_settings.dualsense_lightbar = DS_LIGHTBAR_HEALTH;
    g_now_ns += MS(700);
    dualsense_speaker_on_voice(0xE100ull, coefs[5]);  // DS_CERE_WARP_IN
    g_now_ns += MS(80);
    scene_frame(DS_CLEAR);
    assert(mock_led_rgb[0] == 0 && mock_led_rgb[1] == 0 && mock_led_rgb[2] == 0);  // Cinema black in Health mode, no Warp Cyan!

    g_settings.dualsense_lightbar = DS_LIGHTBAR_OFF;
    g_now_ns += MS(80);
    scene_frame(DS_CLEAR);
    assert(mock_led_rgb[0] == 0 && mock_led_rgb[1] == 0 && mock_led_rgb[2] == 0);
    g_in_event = false;

    // 3. Malformed / truncated / wrong-magic BFSTM safety for both load_bfstm_clip() & load_bfstm_ceremony()
    uint8_t junk[128];
    memset(junk, 0xAB, sizeof junk);
    assert(!load_bfstm_clip(NULL, 0, DS_CLIP_PARRY, DS_DUCK_NONE));
    assert(!load_bfstm_clip(junk, 16, DS_CLIP_PARRY, DS_DUCK_NONE));
    assert(!load_bfstm_clip(junk, sizeof junk, DS_CLIP_PARRY, DS_DUCK_NONE));
    assert(!load_bfstm_ceremony(NULL, 0, DS_CERE_WARP_IN));
    assert(!load_bfstm_ceremony(junk, 16, DS_CERE_WARP_IN));
    memcpy(junk, "FSTM\xFF\xFE", 6);
    assert(!load_bfstm_ceremony(junk, sizeof junk, DS_CERE_WARP_IN));

    dualsense_reset();
    puts("[PASS] 33. Ceremony lightbar-only slot auto-reclaim/eviction, HEALTH/OFF isolation & malformed BFSTM safety");
}

static void test_voice_ducking_and_blood_moon_lifecycle(void) {
    start_scene(DS_CLEAR);
    int16_t c_sensor[16] = {71, 72, 73, 74, 75, 76, 77, 78, 79, 80, 81, 82, 83, 84, 85, 86};
    int16_t c_slate[16]  = {91, 92, 93, 94, 95, 96, 97, 98, 99, 10, 11, 12, 13, 14, 15, 16};
    int16_t c_other[16]  = {31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46};
    spk_register_coef_entry((const uint8_t *)c_sensor, DS_CLIP_SENSOR, DS_DUCK_SENSOR);
    spk_register_coef_entry((const uint8_t *)c_slate,  DS_CLIP_SLATE_OPEN, DS_DUCK_CATB);

    // Layered (-6 dB) -> Focused (-18 dB sensor / -12 dB Cat B) -> Cutscene (1.0f) -> Play -> Voice handle reuse -> Drop
    uint32_t ep0 = dualsense_speaker_duck_epoch();
    dualsense_speaker_on_voice(0x9001ull, c_sensor);
    dualsense_speaker_on_voice(0x9002ull, c_slate);
    assert(fabsf(dualsense_speaker_voice_duck(0x9001ull) - 0.50f) < 1e-4f);
    assert(fabsf(dualsense_speaker_voice_duck(0x9002ull) - 0.50f) < 1e-4f);

    g_settings.dualsense_speaker_mode = DS_SPEAKER_FOCUSED;
    g_now_ns += MS(60);
    scene_frame(DS_CLEAR);
    uint32_t ep1 = dualsense_speaker_duck_epoch();
    assert(ep1 > ep0);
    assert(fabsf(dualsense_speaker_voice_duck(0x9001ull) - 0.12f) < 1e-4f);
    assert(fabsf(dualsense_speaker_voice_duck(0x9002ull) - 0.25f) < 1e-4f);

    // Entering cutscene MUST bump duck_epoch and restore main-speaker ducking to 1.0f!
    g_in_event = true;
    g_now_ns += MS(60);
    scene_frame(DS_CLEAR);
    uint32_t ep2 = dualsense_speaker_duck_epoch();
    assert(ep2 > ep1);
    assert(dualsense_speaker_voice_duck(0x9001ull) == 1.0f);
    assert(dualsense_speaker_voice_duck(0x9002ull) == 1.0f);

    // Returning to gameplay restores Focused ducking and bumps duck_epoch again
    g_in_event = false;
    g_now_ns += MS(60);
    scene_frame(DS_CLEAR);
    assert(dualsense_speaker_duck_epoch() > ep2);
    assert(fabsf(dualsense_speaker_voice_duck(0x9001ull) - 0.12f) < 1e-4f);

    // Reusing voice handle 0x9001 with an untracked sound clears its duck entry immediately
    dualsense_speaker_on_voice(0x9001ull, c_other);
    assert(dualsense_speaker_voice_duck(0x9001ull) == 1.0f);
    assert(fabsf(dualsense_speaker_voice_duck(0x9002ull) - 0.25f) < 1e-4f);
    dualsense_speaker_drop_voice(0x9002ull);
    assert(dualsense_speaker_voice_duck(0x9002ull) == 1.0f);

    // Blood Moon omen flag switches live lightbar to crimson breath and cleanly exits back to Link Green
    dualsense_set_blood_moon(true);
    g_now_ns += MS(70);
    scene_frame(DS_CLEAR);
    assert(mock_led_rgb[0] >= 80 && mock_led_rgb[1] <= 12 && mock_led_rgb[2] <= 24);
    dualsense_set_blood_moon(false);
    g_now_ns += MS(70);
    scene_frame(DS_CLEAR);
    assert(mock_led_rgb[1] >= 210);

    dualsense_reset();
    puts("[PASS] 34. Voice ducking lifecycle (Layered/Focused/Cutscene/reuse/drop) & Blood Moon state transitions");
}

static uint8_t *read_host_file(const char *path, size_t *out_sz) {
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    if (sz <= 0) { fclose(f); return NULL; }
    fseek(f, 0, SEEK_SET);
    uint8_t *buf = malloc((size_t)sz);
    if (!buf || fread(buf, 1, (size_t)sz, f) != (size_t)sz) { free(buf); fclose(f); return NULL; }
    fclose(f);
    *out_sz = (size_t)sz;
    return buf;
}

static void test_real_romfs_bfstm_decoders(const char *romfs_dir) {
    dualsense_reset();
    atomic_store(&g_cere_ncoefs, 0);
    atomic_store(&g_spk_ncoefs, 0);

    // 1. Decode Shield_JustGird.bfstm through production load_bfstm_clip()
    char path[1200];
    snprintf(path, sizeof path, "%s/Sound/Resource/Stream/Shield_JustGird.bfstm", romfs_dir);
    size_t sz = 0;
    uint8_t *buf = read_host_file(path, &sz);
    assert(buf && load_bfstm_clip(buf, sz, DS_CLIP_PARRY, DS_DUCK_NONE));
    assert(atomic_load(&g_clips[DS_CLIP_PARRY].ready) && g_clips[DS_CLIP_PARRY].len > 2000);
    free(buf);

    // 2. Decode ALL standalone .bfstm ceremony/milestone/warp streams through production load_bfstm_ceremony()
    int tested = 0;
    for (int id = 0; id < DS_CERE_COUNT; id++) {
        if (k_cere_defs[id].bars_name) continue;
        snprintf(path, sizeof path, "%s/%s", romfs_dir, k_cere_defs[id].rel);
        buf = read_host_file(path, &sz);
        assert(buf != NULL);
        bool ok = load_bfstm_ceremony(buf, sz, id);
        free(buf);
        assert(ok && atomic_load(&g_cere[id].ready) && g_cere[id].nbins > 0);
        uint8_t pk = 0;
        for (int b = 0; b < g_cere[id].nbins; b++) if (g_cere[id].env[b] > pk) pk = g_cere[id].env[b];
        assert(pk == 255);
        tested++;
    }
    int ncoefs = atomic_load(&g_cere_ncoefs);
    assert(tested == DS_CERE_COUNT - 1 && ncoefs > tested && ncoefs < CERE_COEF_MAX);
    // Verify ZERO coefficient hash collisions across all registered ceremony channels
    for (int i = 0; i < ncoefs; i++)
        for (int j = i + 1; j < ncoefs; j++)
            assert(g_cere_coefs[i].hash != g_cere_coefs[j].hash);
    printf("[PASS] RomFS real BFSTM decode: %d/%d ceremony/warp streams + Shield_JustGird.bfstm (%d/%d coef keys, 0 collisions)\n",
           tested, DS_CERE_COUNT - 1, ncoefs, CERE_COEF_MAX);
    dualsense_reset();
}

static void test_cinema_lfe_haptics(void) {
    // 1. Pure DSP verification: speech rejection, quiet floor, stereo L/R directionality, and 5.1 LFE subwoofer.
    DsCinemaDsp dsp;
    ds_cinema_dsp_init(&dsp, 48000);
    float voice_pk = 0.0f;
    for (int i = 0; i < 4800; i++) {
        double t = (double)i / 48000.0;
        // Loud male voice fundamentals + harmonics (180 + 360 + 720 Hz), no LFE
        float v = 0.06f * (float)sin(TAU * 180.0 * t) + 0.07f * (float)sin(TAU * 360.0 * t) + 0.05f * (float)sin(TAU * 720.0 * t);
        float ol = 0.0f, or_ = 0.0f;
        ds_cinema_dsp_step(&dsp, v, v, 0.0f, &ol, &or_);
        if (fabsf(ol) > voice_pk) voice_pk = fabsf(ol);
        if (fabsf(or_) > voice_pk) voice_pk = fabsf(or_);
    }
    assert(voice_pk < 1e-4f);

    ds_cinema_dsp_init(&dsp, 48000);
    float quiet_pk = 0.0f;
    for (int i = 0; i < 4800; i++) {
        float q = 0.004f * (float)sin(TAU * 55.0 * (double)i / 48000.0);
        float ol = 0.0f, or_ = 0.0f;
        ds_cinema_dsp_step(&dsp, q, q, 0.0f, &ol, &or_);
        if (fabsf(ol) > quiet_pk) quiet_pk = fabsf(ol);
    }
    assert(quiet_pk == 0.0f);

    ds_cinema_dsp_init(&dsp, 48000);
    float left_pk = 0.0f, right_pk = 0.0f;
    for (int i = 0; i < 4800; i++) {
        float boom = 0.08f * (float)sin(TAU * 55.0 * (double)i / 48000.0);
        float ol = 0.0f, or_ = 0.0f;
        ds_cinema_dsp_step(&dsp, boom, 0.0f, 0.0f, &ol, &or_);
        if (fabsf(ol) > left_pk) left_pk = fabsf(ol);
        if (fabsf(or_) > right_pk) right_pk = fabsf(or_);
    }
    assert(left_pk > 0.35f && right_pk < 1e-4f);

    ds_cinema_dsp_init(&dsp, 48000);
    float lfe_l = 0.0f, lfe_r = 0.0f;
    for (int i = 0; i < 4800; i++) {
        float sub = 0.035f * (float)sin(TAU * 45.0 * (double)i / 48000.0);
        float ol = 0.0f, or_ = 0.0f;
        ds_cinema_dsp_step(&dsp, 0.0f, 0.0f, sub, &ol, &or_);
        if (fabsf(ol) > lfe_l) lfe_l = fabsf(ol);
        if (fabsf(or_) > lfe_r) lfe_r = fabsf(or_);
    }
    assert(lfe_l > 0.40f && lfe_r > 0.40f && fabsf(lfe_l - lfe_r) < 1e-4f);

    // 2. End-to-end session isolation: OFF in PLAY and DIALOGUE, ON in CUTSCENE/WebM movie (including >500 ms VFR stall).
    start_scene(DS_CLEAR);
    assert(!dualsense_cinema_audio_wanted());
    float fl[240], fr[240], lfe[240];
    for (int i = 0; i < 240; i++) {
        fl[i] = 0.08f * (float)sin(TAU * 55.0 * (double)i / 48000.0);
        fr[i] = fl[i];
        lfe[i] = 0.04f * (float)sin(TAU * 45.0 * (double)i / 48000.0);
    }
    dualsense_cinema_audio(fl, fr, lfe, 240, 48000);
    Output play_o = capture(480);
    assert(play_o.peak == 0.0f && play_o.spk == 0.0);

    // Dialogue mode: stays strictly OFF so NPC chatter never vibrates.
    g_in_event = true;
    g_dialogue_ui = true;
    scene_frame(DS_CLEAR);
    assert(!dualsense_cinema_audio_wanted());

    // Pre-rendered WebM movie (Demo101_0.webm): even with subtitles (dialogue_ui=true) AND 3D VFR stalled 1.2s!
    g_movie_playing_ui = true;
    g_now_ns += MS(1200);
    dualsense_update(scene_pad, true, TENSION_NONE);
    hid_flush();
    assert(dualsense_cinema_audio_wanted());
    assert(mock_led_rgb[0] == 0 && mock_led_rgb[1] == 0 && mock_led_rgb[2] == 0);

    // Feed 100 ms of Calamity Ganon eruption audio into the 48 kHz lock-free cinema tap and verify USB 48 kHz VCM!
    float usb_pk_l = 0.0f, usb_pk_r = 0.0f;
    double usb_spk = 0.0;
    for (int blk = 0; blk < 20; blk++) {
        for (int i = 0; i < 240; i++) {
            double t = (double)(blk * 240 + i) / 48000.0;
            fl[i] = 0.09f * (float)sin(TAU * 52.0 * t);
            fr[i] = 0.03f * (float)sin(TAU * 52.0 * t);
            lfe[i] = 0.035f * (float)sin(TAU * 42.0 * t);
        }
        dualsense_cinema_audio(fl, fr, lfe, 240, 48000);
        Output o = capture(240);
        if (o.left > usb_pk_l) usb_pk_l = o.left;
        if (o.right > usb_pk_r) usb_pk_r = o.right;
        if (o.spk > usb_spk) usb_spk = o.spk;
    }
    assert(usb_pk_l > 0.35f && usb_pk_r > 0.25f && usb_pk_l > usb_pk_r && usb_spk == 0.0);

    // Bluetooth 3 kHz path also renders the exact same cinema sub-bass waveform!
    for (int blk = 0; blk < 6; blk++) {
        for (int i = 0; i < 240; i++) {
            double t = (double)((20 + blk) * 240 + i) / 48000.0;
            fl[i] = 0.08f * (float)sin(TAU * 50.0 * t);
            fr[i] = fl[i];
            lfe[i] = 0.035f * (float)sin(TAU * 40.0 * t);
        }
        dualsense_cinema_audio(fl, fr, lfe, 240, 48000);
    }
    float btl[BT_FRAMES], btr[BT_FRAMES];
    synth_vcm(btl, btr, BT_FRAMES, BT_RATE);
    float bt_pk = 0.0f;
    for (int i = 0; i < BT_FRAMES; i++) {
        if (fabsf(btl[i]) > bt_pk) bt_pk = fabsf(btl[i]);
        if (fabsf(btr[i]) > bt_pk) bt_pk = fabsf(btr[i]);
    }
    assert(bt_pk > 0.25f);

    // Priority yield: movie stop -> gameplay immediately silences cinema VCM on the next frame!
    g_movie_playing_ui = false;
    g_in_event = false;
    g_dialogue_ui = false;
    g_now_ns += MS(16);
    scene_frame(DS_CLEAR);
    assert(!dualsense_cinema_audio_wanted());
    // Drain smooth 15 ms release ramp then verify dead-zero silence in gameplay.
    capture(2400);
    Output after = capture(480);
    assert(after.peak < 1e-4f);

    // Ambient haptics toggle OFF also silences cinema VCM even while a movie is playing.
    g_movie_playing_ui = true;
    g_settings.dualsense_ambient_haptics = false;
    g_now_ns += MS(16);
    dualsense_update(scene_pad, true, TENSION_NONE);
    hid_flush();
    assert(!dualsense_cinema_audio_wanted());
    g_movie_playing_ui = false;
    g_settings.dualsense_ambient_haptics = true;

    dualsense_reset();
    puts("[PASS] 35. Cutscene/movie cinema LFE haptics (voice rejection, stereo 5.1 LFE, USB+BT, >500ms VFR stall & gameplay isolation)");
}

int main(int argc, char **argv) {
    test_hid_packets();
    test_butterworth_hpf();
    test_rain_sync_and_fadeout();
    test_bow_release_and_1676();
    test_footsteps_and_vcm_ducking();
    test_main_speaker_ducking();
    test_led_priority_and_ratelimit();
    test_hid_submit_merge();
    test_within_ns_wraparound();
    test_flurry_and_parry_single_shot();
    test_left_handed_bow_and_1676();
    test_reset_and_speaker_only_rumble();
    test_no_trigger_clack_and_live_leds();
    test_low_hp_vs_exhausted_linkages();
    test_playtest_round2_fixes();
    test_all_grounds_parry_and_slowmo();
    test_scene_matrix(argc == 2 && !strcmp(argv[1], "--matrix"));
    test_control_transitions();
    test_weather_and_output_modes();
    test_storm_timing();
    test_world_cues();
    test_interruptions();
    test_guard_outcomes();
    test_rain_bow_landing();
    test_device_fallback();
    test_material_layers();
    test_storm_recovery();
    test_cutscenes_movies_and_dialogue();
    test_shrine_ceremonies_and_warp();
    test_systemic_event_and_movie_regressions();
    test_sw_runtime_bridges();
    test_bluetooth_haptics_and_transport_handoff();
    test_ceremony_lightbar_only_eviction_and_bfstm_safety();
    test_voice_ducking_and_blood_moon_lifecycle();
    test_cinema_lfe_haptics();
    if (argc == 3 && !strcmp(argv[1], "--romfs"))
        test_real_romfs_bfstm_decoders(argv[2]);
    puts("ALL 35 DualSense Immersion Engine test suites PASSED!");
    return 0;
}
