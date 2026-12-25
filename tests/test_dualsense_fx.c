// The DualSense's haptic effects (runtime/hle/dualsense_fx.c), synthetic: one made-up footstep sound (a heel's thud
// and a crunch of noise) through the step recipe on every ground, measured - how long it lasts, how high it sits
// (its spectral centroid), how much of it is texture (its energy above 250 Hz), how far a left foot leans left - and
// the grounds checked against what each should feel like; and the game's mix read as how close and to which side a
// sound is (a made-up MixRampGroupedCommand). No game files or controller. make test-dualsense-fx
//
// Ported from Pedro-Cesar-Rocha/rx580-SavageWindRecomp (commit 2f7f29d6ee949e33fff2e53d6dc01cd79840a778, MIT License).
#include <assert.h>
#include <stdio.h>
#include "../src/dualsense_fx.c"

Settings g_settings = {.rumble = true, .rumble_strength = 100, .dualsense_ambient_haptics = true};
uint64_t rt_log_bytes;
void rt_log_capped(void) {}
uint64_t plat_now_ns(void) { return 0; }
void dualsense_trigger_event(int ev, int arg) { (void)ev, (void)arg; }
void dualsense_glow(int kind, float strength) { (void)kind, (void)strength; }

int dualsense_action_axis(bool bow) { return bow ? 1 : 0; }
bool dualsense_recent_parry(uint64_t now) { (void)now; return false; }
bool dualsense_low_hp_active(void) { return false; }
bool dualsense_heart_alert_allowed(void) { return true; }
float dualsense_thunder_gain(uint64_t now) { (void)now; return 1; }
void dualsense_speaker_tactile(int kind, float amp) { (void)kind; (void)amp; }
void dualsense_speaker_step(int kind, float gain, int depth) { (void)kind; (void)gain; (void)depth; }
void dualsense_speaker_play_clip(int clip, float gain) { (void)clip; (void)gain; }
void dualsense_slowmo_enter(void) {}
void dualsense_speaker_set_rain(float l, float h, bool on) { (void)l; (void)h; (void)on; }
void dualsense_speaker_set_snow(float gust) { (void)gust; }
void dualsense_speaker_raindrop(float amp, float freq) { (void)amp; (void)freq; }

// A made-up footstep at 48 kHz: a 70 Hz thud and, 40 ms later, a decaying crunch of white noise
static int fake_step(int16_t *pcm) {
    int n = 48000 * 3 / 10;
    uint32_t r = 12345;
    for (int i = 0; i < n; i++) {
        double t = i / 48000.0, v = .5 * exp(-t / .03) * sin(TAU * 70 * t);
        r = r * 1664525u + 1013904223u;
        if (t > .04) v += .4 * exp(-(t - .04) / .06) * ((int32_t)r / 2147483648.0);
        pcm[i] = (int16_t)(v * 30000);
    }
    return n;
}

typedef struct { double ms, centroid, texture, lean, peak, vcm_e; } Measure;

static Measure measure(const Slot *s, int len) {
    Measure m = {0};
    double pk = 0, e[2] = {0};
    int last = 0;
    double lp1 = 0, lp2 = 0, k_lp = 1.0 - exp(-TAU * 260.0 / FX_RATE), vcm_e = 0;
    for (int i = 0; i < len; i++) {
        for (int c = 0; c < 2; c++) pk = fmax(pk, fabs(s->buf[c][i])), e[c] += s->buf[c][i] * s->buf[c][i];
        double mono = 0.5 * (s->buf[0][i] + s->buf[1][i]);
        lp1 += (mono - lp1) * k_lp;
        lp2 += (lp1 - lp2) * k_lp;
        vcm_e += lp2 * lp2;
    }
    for (int i = 0; i < len; i++)
        if (fabs(s->buf[0][i]) > pk * .05 || fabs(s->buf[1][i]) > pk * .05) last = i;
    m.ms = last * 1000.0 / FX_RATE;
    m.lean = e[0] / (e[0] + e[1] + 1e-12);
    m.peak = pk;
    m.vcm_e = vcm_e / FX_RATE * 1000.0;
    double sum = 0, wsum = 0, hi = 0;
    for (int f = 20; f <= 1200; f += 10) {
        double w = TAU * f / FX_RATE, c = 2 * cos(w), s0 = 0, s1 = 0, s2 = 0;
        for (int i = 0; i < len; i++) s0 = s->buf[0][i] + s->buf[1][i] + c * s1 - s2, s2 = s1, s1 = s0;
        double p = s1 * s1 + s2 * s2 - c * s1 * s2;
        sum += p, wsum += p * f;
        if (f > 250) hi += p;
    }
    m.centroid = wsum / (sum + 1e-12), m.texture = hi / (sum + 1e-12);
    return m;
}

static void check_bars_bank(const char *path, uint8_t expected_ground) {
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); exit(EXIT_FAILURE); }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    assert(sz > 0);
    fseek(f, 0, SEEK_SET);
    uint8_t *d = malloc((size_t)sz);
    assert(d && fread(d, 1, (size_t)sz, f) == (size_t)sz);
    fclose(f);
    Build b = {0};
    note_bars(&b, d, (size_t)sz);
    free(d);
    int steps = 0, landings = 0;
    for (int i = 0; i < b.n; i++) {
        Snd *s = &b.v[i];
        if (!is_step(s) && !is_landing(s)) continue;
        assert(s->ground == expected_ground);
        const Snd *resolved = bsearch(s, cat, ncat, sizeof *cat, snd_cmp);
        assert(resolved);
        if (resolved->fx == FX_COUNT) {
            // The same sub-millisecond toe sample is reused for both feet and three gaits.
            assert(s->light && s->ground == G_SNOW && s->nsamp * 1000ull < s->rate);
        } else {
            assert(resolved->fx == s->fx && resolved->side == s->side);
            if (resolved->ground == G_NONE) {
                assert((s->ground == G_SOIL || s->ground == G_CLOTH) && strstr(b.names + s->name, "_Pl_SurfLand_"));
            } else {
                assert(resolved->ground == s->ground);
                assert(resolved->depth == s->depth || (s->ground == G_METAL && resolved->depth == 2));
            }
        }
        if (is_step(s)) steps++;
        else landings++;
    }
    assert(steps >= 32 && landings >= 5);
    free(b.v);
    free(b.names);
}

static void test_wet_footsteps(void) {
    dualsense_fx_reset();
    const uint64_t t = 1000000000ull;
    const char *shallow = "Water_Pl_MoveShallowFast02";
    Snd grass = {0}, stone = {0}, water = {0};
    assert(classify("Mt_Grass_Pl_MoveNaked_L", &grass));
    assert(classify("Mt_StoneMarble_Pl_MoveNormal_HeelR", &stone));
    assert(classify(shallow, &water) && water.fx == FX_WADE);
    const Snd *what[] = {&grass, &water};
    Playing now[] = {{.wave = 1, .count = 1}, {.wave = 2, .count = 1}};
    Mix mix[] = {{.080f, .080f}, {.027f, .027f}};
    atomic_store(&sus_seen[SUS_RAIN_HEAVY], t);
    assert(wet_step_layer(shallow, now, what, mix, 2));
    assert(!wet_step_layer("Water_Pl_MoveMdlDepthNormal03", now, what, mix, 2));
    assert(!wet_step_layer("Water_Pl_MoveDeepFast01", now, what, mix, 2));

    // Swapping voice order must not change which layer wins. A prior step still ringing out is not a new one.
    what[0] = &water;
    what[1] = &stone;
    atomic_store(&sus_seen[SUS_RAIN_HEAVY], 0);
    atomic_store(&sus_seen[SUS_RAIN_LIGHT], t);
    assert(wet_step_layer("Water_Pl_MoveShallowSlow07", now, what, mix, 2));
    assert(!wet_step_layer(shallow, now, what, mix, 1));
    atomic_store(&sus_seen[SUS_RAIN_LIGHT], 0);
    assert(wet_step_layer(shallow, now, what, mix, 2));  // still wet after rain stops
    playing[0] = now[1];
    nplaying = 1;
    assert(!wet_step_layer(shallow, now, what, mix, 2));
    now[1].count++;
    assert(wet_step_layer(shallow, now, what, mix, 2));
    mix[1] = (Mix){0};
    assert(!wet_step_layer(shallow, now, what, mix, 2));
    dualsense_fx_reset();
}

static void test_contact_before_crunch(void) {
    static int16_t samples[7200];
    samples[0] = 200;
    samples[4800] = 30000;
    const char *cases[] = {"Mt_HeavySnow_Pl_MoveNormal_HeelL", "Water_Pl_MoveShallowNormal", "Mt_Stone_Pl_LandMiddle"};
    for (size_t i = 0; i < sizeof cases / sizeof *cases; i++) {
        Snd snd = {0};
        assert(classify(cases[i], &snd));
        Slot *s = slot_take();
        assert(s);
        int len = make_impacts(&recipes[snd.fx], &snd, analyse(samples, 7200, 48000, 20), s);
        assert(len > FX_RATE / 100);
        float early = 0;
        for (int k = 0; k < FX_RATE / 100; k++) early = fmaxf(early, fabsf(s->buf[0][k]));
        assert(early > .01f);
        s->state = 0;
    }
}

int main(int argc, char **argv) {
    test_wet_footsteps();
    static int16_t pcm[48000];
    int n = fake_step(pcm);
    static const char *const gname[G_COUNT] = {"none", "grass", "soil", "sand", "snow", "stone", "metal", "wood",
                                               "ice", "cloth", "bone", "water"};
    Measure m[G_COUNT];
    printf("%-6s %6s %8s %9s %8s %6s %7s\n", "ground", "peak", "ms", "centroid", "texture", "left", "vcm_e");
    for (int g = 0; g < G_COUNT; g++) {
        Snd snd = {.fx = FX_STEP_RUN, .side = SIDE_L, .ground = (uint8_t)g, .rate = 48000};
        Slot *s = slot_take();
        assert(s);
        int o = analyse(pcm, n, 48000, 20);
        int len = make_impacts(&recipes[FX_STEP_RUN], &snd, o, s);
        assert(len > 0);
        m[g] = measure(s, len);
        s->state = 0;
        printf("%-6s %6.2f %8.0f %8.0fHz %7.0f%% %5.0f%% %7.3f\n", gname[g], m[g].peak, m[g].ms, m[g].centroid,
               m[g].texture * 100, m[g].lean * 100, m[g].vcm_e);
    }
    fflush(stdout);
    assert(m[G_METAL].ms > 2 * m[G_STONE].ms);
    assert(m[G_SAND].texture > m[G_STONE].texture);
    assert(m[G_SAND].ms > m[G_STONE].ms);
    assert(m[G_CLOTH].texture < .05 && m[G_CLOTH].centroid < m[G_STONE].centroid);
    assert(m[G_ICE].centroid > m[G_GRASS].centroid);
    assert(m[G_STONE].centroid > m[G_SOIL].centroid);
    assert(m[G_WATER].ms > m[G_STONE].ms);
    for (int g = 0; g < G_COUNT; g++) assert(m[g].lean > .65 && m[g].lean < .95);

    // Hardware playtest balance (~30% gentler overall): Metal > Stone > Wood/Bone > Water/Ice/Snow > Sand/Soil/Grass/Cloth!
    assert(m[G_METAL].peak >= 0.34 && m[G_METAL].peak <= 0.42);
    assert(m[G_STONE].peak >= 0.28 && m[G_STONE].peak <= 0.36);
    assert(m[G_WOOD].peak  >= 0.24 && m[G_WOOD].peak  <= 0.31);
    assert(m[G_BONE].peak  >= 0.23 && m[G_BONE].peak  <= 0.30);
    assert(m[G_WATER].peak >= 0.22 && m[G_WATER].peak <= 0.30);
    assert(m[G_ICE].peak   >= 0.22 && m[G_ICE].peak   <= 0.29);
    assert(m[G_SNOW].peak  >= 0.21 && m[G_SNOW].peak  <= 0.28);
    assert(m[G_SOIL].peak  <= 0.16 && m[G_GRASS].peak <= 0.16 && m[G_SAND].peak <= 0.16 && m[G_CLOTH].peak <= 0.16);
    assert(m[G_STONE].peak > 2.0 * m[G_SOIL].peak);
    assert(m[G_STONE].peak > 2.0 * m[G_GRASS].peak);
    assert(m[G_STONE].centroid > 1.8 * m[G_SOIL].centroid);
    assert(m[G_STONE].vcm_e > 2.5 * m[G_SOIL].vcm_e);

    // Classification checks for Stone / Soil / Metal variants (plus real RomFS .bars verification when present locally)
    Snd cs = {0};
    assert(classify("Mt_Stone_Pl_MoveNormal_HeelL", &cs) && cs.ground == G_STONE && cs.fx == FX_STEP_RUN);
    assert(classify("Mt_StoneDgnHeavy_Pl_MoveFast_ToeR", &cs) && cs.ground == G_STONE && cs.fx == FX_STEP_DASH);
    assert(classify("Mt_StoneMarble_Pl_MoveSlow_HeelR", &cs) && cs.ground == G_STONE && cs.fx == FX_STEP_WALK);
    assert(classify("Mt_Soil_Pl_MoveNormal_HeelL", &cs) && cs.ground == G_SOIL && cs.fx == FX_STEP_RUN);
    assert(classify("Mt_GrassWithMud_Pl_MoveNormal_HeelR", &cs) && cs.ground == G_SOIL && cs.fx == FX_STEP_RUN);
    assert(classify("Mt_Metal_Pl_MoveNormal_HeelL", &cs) && cs.ground == G_METAL && cs.fx == FX_STEP_RUN);
    assert(!classify("Pl_KagoShield_Count", &cs));
    if (argc == 2) {
        load_thread(strdup(argv[1]));
        assert(cat_ready);
        static const struct { const char *name; int ground; } banks[] = {
            {"Grass", G_GRASS}, {"GrassLeaf", G_GRASS}, {"GrassMoss", G_GRASS}, {"GrassStraw", G_GRASS},
            {"GrassThatch", G_GRASS}, {"GrassWithMud", G_SOIL}, {"Soil", G_SOIL}, {"SoilHard", G_SOIL},
            {"SoilSoft", G_SOIL}, {"SandShallow", G_SAND}, {"Sand", G_SAND}, {"HeavySand", G_SAND},
            {"SnowShallow", G_SNOW}, {"Snow", G_SNOW}, {"HeavySnow", G_SNOW}, {"Stone", G_STONE},
            {"StoneDgnHeavy", G_STONE}, {"StoneDgnLight", G_STONE}, {"StoneMarble", G_STONE},
            {"StoneHeavy", G_STONE}, {"StoneLight", G_STONE}, {"Metal", G_METAL}, {"MetalLight", G_METAL},
            {"Wood", G_WOOD}, {"WoodThin", G_WOOD}, {"IceHard", G_ICE}, {"Cloth", G_CLOTH},
            {"ClothCarpet", G_CLOTH}, {"ClothLeather", G_CLOTH}, {"Bone", G_BONE}, {"BonePile", G_BONE},
        };
        for (size_t i = 0; i < sizeof banks / sizeof *banks; i++) {
            char path[1200];
            int len = snprintf(path, sizeof path, "%s/Sound/Resource/M_Mt_%s.bars", argv[1], banks[i].name);
            assert(len > 0 && (size_t)len < sizeof path);
            check_bars_bank(path, banks[i].ground);
        }
        printf("DualSense: %zu local move and landing banks matched\n", sizeof banks / sizeof *banks);
        cat_ready = false;
        free(cat);
        free(names);
    } else puts("DualSense: local banks not requested (pass the RomFS directory to check them)");

    // Thunder / Lightning flash mapping & SE_Scene_SlowLoop Bullet Time sound classification
    Snd th = {0}, lnear = {0}, lfar = {0}, sl = {0};
    assert(classify("SE_WeatherThunder", &th) && th.fx == FX_THUNDER && glow_of(&th) == DS_GLOW_FLASH);
    assert(classify("SE_BLasBos_ThunderFallNear", &lnear) && lnear.fx == FX_LIGHTNING_NEAR && glow_of(&lnear) == DS_GLOW_SHOCK);
    assert(classify("SE_BLasBos_ThunderFallFar", &lfar) && lfar.fx == FX_LIGHTNING_FAR && glow_of(&lfar) == DS_GLOW_SHOCK);
    assert(classify("SE_Scene_SlowLoop", &sl) && sl.fx == FX_SLOWMO && recipes[sl.fx].sus == SUS_SLOWMO);

    // Raindrop + footstep balance: heavy rain VCM droplets stay delicate (<= 0.19 peak)
    // and never overpower Stone/Wood/Metal footsteps!
    assert(recipes[FX_RAIN_LIGHT].gain >= 0.10f && recipes[FX_RAIN_LIGHT].gain <= 0.14f);
    assert(recipes[FX_RAIN_HEAVY].gain >= 0.14f && recipes[FX_RAIN_HEAVY].gain <= 0.18f);
    dualsense_fx_reset();
    dualsense_fx_enable(true, true);
    dualsense_fx_set_scene(DS_HEAVY_RAIN);
    atomic_store_explicit(&sus_to_l[SUS_RAIN_HEAVY], 1.0f, memory_order_relaxed);
    atomic_store_explicit(&sus_to_r[SUS_RAIN_HEAVY], 1.0f, memory_order_relaxed);
    atomic_store_explicit(&sus_seen[SUS_RAIN_HEAVY], 1, memory_order_relaxed);  // plat_now_ns() == 0 -> within_ns(0, 1, 120ms) == true
    float rl[4800] = {0}, rr[4800] = {0};
    float rain_pk = 0.0f;
    for (int blk = 0; blk < 10; blk++) {
        memset(rl, 0, sizeof rl);
        memset(rr, 0, sizeof rr);
        dualsense_fx_render(rl, rr, 4800, 48000.0, 1.0f);
        for (int i = 0; i < 4800; i++) {
            float a = fmaxf(fabsf(rl[i]), fabsf(rr[i]));
            if (a > rain_pk) rain_pk = a;
        }
    }
    assert(rain_pk > 0.03f && rain_pk <= 0.19f);
    assert(m[G_STONE].peak > rain_pk * 1.5);
    dualsense_fx_reset();
    Slot *s = slot_take();
    Snd none = {.fx = FX_UI_DECIDE};
    float bh, bm;
    const Timbre *t = timbre_of(&recipes[FX_UI_DECIDE], &none, &bh, &bm);
    int len = finish(s, impact(s, 0, 1, 1, 1, t, bh, bm, false, NULL, 0, 1), .3f, SIDE_BOTH);
    Measure tick = measure(s, len);
    s->state = 0;
    s = slot_take();
    Snd boom = {.fx = FX_EXPLODE, .rate = 48000};
    len = make_flow(&recipes[FX_EXPLODE], &boom, analyse(pcm, n, 48000, 60), s);
    Measure blast = measure(s, len);
    s->state = 0;
    printf("tick %0.f ms %0.f Hz, blast %0.f ms %0.f Hz\n", tick.ms, tick.centroid, blast.ms, blast.centroid);
    assert(tick.ms < 40 && blast.centroid < tick.centroid);
    static uint8_t cmd[MIX_GROUPED_SIZE];
    float v[6] = {.085f, .085f, 0, 0, 0, 0};
    for (int k = 0; k < 6; k++) memcpy(cmd + 0x84 + 4 * k, &v[k], 4), memcpy(cmd + 0xE4 + 4 * k, &v[k], 4);
    Mix mid = mix_read(cmd), left = {.1f, .025f}, far = {.008f, .008f}, gone = {.002f, .002f}, chan0 = {.12f, 0};
    float gl, gr;
    assert(fabsf(mix_level(mid, 1, MIX_REF) - 1) < .02f);
    mix_sides(mid, 1, &gl, &gr);
    assert(fabsf(gl - 1) < 1e-3f && fabsf(gr - 1) < 1e-3f);
    mix_sides(left, 1, &gl, &gr);
    printf("mix: middle %.2f, left %.2f/%.2f, far %.2f, gone %.2f\n", mix_level(mid, 1, MIX_REF), gl, gr,
           mix_level(far, 1, MIX_REF), mix_level(gone, 1, MIX_REF));
    assert(fabsf(gl - 1) < 1e-3f && gr >= .25f && gr < .6f);
    assert(mix_level(far, 1, MIX_REF) < .4f && mix_level(far, 1, MIX_REF) > hypotf(far.l, far.r) / MIX_REF);
    assert(mix_level(gone, 1, MIX_REF) == 0);
    mix_sides(chan0, 2, &gl, &gr);
    assert(gl == 1 && gr == 1 && mix_level(chan0, 2, MIX_REF) > .9f);
    test_contact_before_crunch();
    printf("dualsense effects: grounds, sides, ticks, blasts and the mix checks passed\n");
    return 0;
}
