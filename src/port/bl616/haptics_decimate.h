#pragma once

// The haptics path's rate step, 48 kHz stereo to 3 kHz stereo, in whole
// numbers.
//
// The shared audio_loop() (src/audio.cpp) does this step with WDL_Resampler,
// set to 48000 -> 3000, linear interpolation, no filter, input-driven
// ("feed") mode, once for every 1 ms USB packet. WDL keeps the read position
// as a double and computes each output as in[i] * (1 - frac) + in[i + 1] *
// frac in double precision. On a processor whose FPU is single precision only
// (the BL616's E907) every one of those operations is a library call.
//
// The ratio is exactly 16, so the position is always a whole number of input
// frames and frac is always 0: each output IS an input sample, one in sixteen.
// This class is WDL's bookkeeping for that case with the position kept as an
// integer -- which frames are consumed, what is carried to the next call,
// when an output is withheld -- so its output is WDL's, sample for sample
// (tests/haptics_decimate_test.cpp checks that against WDL_Resampler itself).
//
// Header only, no platform dependency: the host test includes it as is.

#include <cstddef>
#include <cstring>

class HapticsDecimator {
public:
    static constexpr int kStep = 16; // input frames per output frame
    static constexpr int kChannels = 2;
    // Frames the buffer holds: what is carried over (at most one in normal
    // use) plus one call's input (48 from a 1 ms packet).
    static constexpr int kCapacity = 128;

    void reset() {
        held_ = 0;
        offset_ = 0;
        requested_ = 0;
    }

    // WDL_Resampler::ResamplePrepare in feed mode: room for `frames` input
    // frames. Returns how many may be written at *in (fewer only if the
    // buffer is full, which the caller's packet sizes cannot cause).
    int prepare(int frames, float **in) {
        if (frames < 0) frames = 0;
        if (frames > kCapacity) frames = kCapacity;
        if (held_ + frames > kCapacity) {
            // Not reachable with whole packets: WDL would grow its buffer
            // here. Start over rather than write past the end.
            held_ = 0;
            offset_ = 0;
        }
        *in = buf_ + held_ * kChannels;
        requested_ = frames;
        return frames;
    }

    // WDL_Resampler::ResampleOut for the frames just written (frames_in must
    // be what prepare() returned): writes up to max_out stereo frames to out
    // and returns how many.
    int out(float *out, int frames_in, int max_out) {
        if (frames_in > requested_) frames_in = requested_;
        if (frames_in < 0) frames_in = 0;
        held_ += frames_in;
        requested_ = 0;

        int pos = offset_;
        int produced = 0;
        // WDL's linear path reads frames pos and pos + 1, so the last frame
        // held cannot be an output position yet.
        while (produced < max_out && pos < held_ - 1) {
            out[0] = buf_[pos * kChannels];
            out[1] = buf_[pos * kChannels + 1];
            out += kChannels;
            pos += kStep;
            ++produced;
        }

        // Drop what the position has passed; what it has passed beyond the
        // frames held is owed by the next call's input.
        int consumed = pos;
        if (consumed > held_) consumed = held_;
        offset_ = pos - consumed;
        held_ -= consumed;
        if (held_ > 0) {
            memmove(buf_, buf_ + consumed * kChannels, static_cast<size_t>(held_) * kChannels * sizeof(float));
        }
        return produced;
    }

private:
    float buf_[kCapacity * kChannels];
    int held_ = 0;      // frames in buf_
    int offset_ = 0;    // position of the next output, in frames from buf_[0]
    int requested_ = 0; // what the last prepare() granted
};
