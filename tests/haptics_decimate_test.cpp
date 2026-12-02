// Host test: HapticsDecimator (src/port/bl616/haptics_decimate.h) against
// WDL_Resampler set up as src/audio.cpp's audio_init() sets it up for the
// haptics channels: 48000 -> 3000, linear interpolation, no filter, feed mode,
// stereo, one call per USB packet with nsamples_out = frames / 4.
//
// The claim tested is equality, not closeness: for this configuration every
// output of WDL is one of its input samples, so the whole-number version must
// return the same counts and the same floats, call for call. Stated bound:
// zero difference, in every sample.
//
// Built by tests/test_haptics_decimate.py.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "resample.h"

#include "port/bl616/haptics_decimate.h"

namespace {

uint32_t g_rng = 0x1234abcdu;
uint32_t rnd() {
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 17;
    g_rng ^= g_rng << 5;
    return g_rng;
}

// One sample as audio_loop() makes it: a 16-bit value over 32768.
float sample() {
    const int16_t v = static_cast<int16_t>(rnd() & 0xFFFFu);
    return v / 32768.0f;
}

struct Totals {
    long calls = 0, frames_in = 0, frames_out = 0, differing = 0, count_mismatch = 0;
};

// Feeds both with the same packets; sizes come from next_size().
template <typename F>
bool run(const char *name, long packets, F next_size, Totals *t) {
    WDL_Resampler wdl;
    wdl.SetMode(true, 0, false);
    wdl.SetRates(48000, 3000);
    wdl.SetFeedMode(true);
    wdl.Prealloc(2, 48, 4);
    HapticsDecimator dec;
    dec.reset();

    Totals local;
    for (long p = 0; p < packets; p++) {
        const int frames = next_size(p);
        WDL_ResampleSample *wdl_in = nullptr;
        float *dec_in = nullptr;
        const int wdl_n = wdl.ResamplePrepare(frames, 2, &wdl_in);
        const int dec_n = dec.prepare(frames, &dec_in);
        if (wdl_n != dec_n) {
            printf("%s: packet %ld: prepare gave %d, WDL %d\n", name, p, dec_n, wdl_n);
            return false;
        }
        for (int i = 0; i < wdl_n * 2; i++) {
            const float v = sample();
            wdl_in[i] = v;
            dec_in[i] = v;
        }
        float wdl_out[64 * 2], dec_out[64 * 2];
        memset(wdl_out, 0, sizeof(wdl_out));
        memset(dec_out, 0, sizeof(dec_out));
        const int max_out = wdl_n / 4; // as audio_loop() asks
        const int wdl_got = wdl.ResampleOut(wdl_out, wdl_n, max_out, 2);
        const int dec_got = dec.out(dec_out, dec_n, max_out);
        ++local.calls;
        local.frames_in += wdl_n;
        local.frames_out += wdl_got;
        if (wdl_got != dec_got) {
            ++local.count_mismatch;
            if (local.count_mismatch < 5) {
                printf("%s: packet %ld (%d frames): %d outputs, WDL %d\n", name, p, frames, dec_got, wdl_got);
            }
            continue;
        }
        for (int i = 0; i < wdl_got * 2; i++) {
            // Bit for bit: the same float, not merely an equal one.
            if (memcmp(&wdl_out[i], &dec_out[i], sizeof(float)) != 0) {
                ++local.differing;
                if (local.differing < 5) {
                    printf("%s: packet %ld sample %d: %.9g, WDL %.9g\n", name, p, i, dec_out[i], wdl_out[i]);
                }
            }
        }
    }
    printf("%s: %ld calls, %ld frames in, %ld frames out (%.4f in per out), count mismatches %ld, "
           "differing samples %ld\n",
           name, local.calls, local.frames_in, local.frames_out,
           local.frames_out ? static_cast<double>(local.frames_in) / local.frames_out : 0.0, local.count_mismatch,
           local.differing);
    t->calls += local.calls;
    t->frames_in += local.frames_in;
    t->frames_out += local.frames_out;
    t->differing += local.differing;
    t->count_mismatch += local.count_mismatch;
    return local.differing == 0 && local.count_mismatch == 0;
}

} // namespace

int main() {
    Totals t;
    bool ok = true;
    // What the firmware sees: 48 frames in every 1 ms packet.
    ok &= run("whole packets (48)", 200000, [](long) { return 48; }, &t);
    // A host whose packets vary by a frame (47/48/49), as an adaptive or
    // drifting stream sends them.
    ok &= run("47..49 frames", 200000, [](long) { return 47 + static_cast<int>(rnd() % 3u); }, &t);
    // Short reads and long ones mixed: 16..64 frames.
    ok &= run("16..64 frames", 200000, [](long) { return 16 + static_cast<int>(rnd() % 49u); }, &t);
    // A stream that starts and stops: runs of packets separated by empty reads.
    ok &= run("with empty reads", 200000, [](long p) { return (p / 37) % 5 == 4 ? 0 : 48; }, &t);

    if (t.frames_out == 0) {
        // The instrument produced nothing: that is not a pass.
        printf("FAILED: no output frames were compared\n");
        return 1;
    }
    printf("%s: %ld output frames compared, bound: 0 differing samples\n", ok ? "OK" : "FAILED", t.frames_out);
    return ok ? 0 : 1;
}
