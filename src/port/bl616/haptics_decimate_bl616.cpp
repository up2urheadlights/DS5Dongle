// BL616: the haptics path's 48 kHz -> 3 kHz step without double arithmetic.
//
// V's profile (v-log.txt, busy audio) had about 5% of all samples in libgcc's
// software double routines and libm's floor(): __muldf3, __adddf3,
// __extendsfdf2, __fixdfsi ... Their callers at run time are
// WDL_Resampler::ResamplePrepare and ResampleOut, which the shared
// audio_loop() (src/audio.cpp) calls for every 1 ms USB packet to turn the
// haptics channels from 48 kHz into 3 kHz. The E907's FPU is single precision
// only (-march=rv32imafc..., -mabi=ilp32f), so each double operation is a
// call, into flash.
//
// The shared code is not edited. Its two calls are wrapped at link time
// (-Wl,--wrap, ports/bl616_haute/CMakeLists.txt) and answered by
// HapticsDecimator (haptics_decimate.h), which gives the same samples as WDL
// for this configuration with the position kept in whole numbers.
//
// The wrapper takes over only for the configuration it was written for, read
// from the object on every call: 48000 -> 3000 (ratio exactly 16), linear
// interpolation, no filter, no sinc, feed mode, stereo. Anything else -- a
// future change to audio_init() -- goes to WDL as before.

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>

#include "port/port_mem.h"

// WDL_Resampler keeps its settings private and has no getters. This file reads
// five of them to check the configuration; nothing is written.
#define private public
#include "resample.h"
#undef private

#include "haptics_decimate.h"

namespace {
HapticsDecimator g_decimator;
const WDL_Resampler *g_owner = nullptr; // the one resampler taken over (audio.cpp's)
bool g_active = false;                  // the last ResamplePrepare was answered here
bool g_called = false;                  // ResamplePrepare has been called at all

// m_ratio == 16.0 without a double comparison (a library call here).
inline bool ratio_is_16(const WDL_Resampler *r) {
    // The double's two words, read as integers (this build compiles without
    // builtins, so a memcpy of the eight bytes would be a call).
    const volatile uint32_t *w = reinterpret_cast<const volatile uint32_t *>(&r->m_ratio);
    return w[0] == 0u && w[1] == 0x40300000u; // little endian: 16.0 = 0x4030000000000000
}

inline bool takes_over(const WDL_Resampler *r, int nch) {
    return nch == HapticsDecimator::kChannels && r->m_feedmode && r->m_interp && r->m_sincsize == 0 &&
           r->m_prepost_filtercnt <= 0 && ratio_is_16(r);
}
} // namespace

extern "C" {

// For the debug build's [w] line: what the wrapper last did, so the log says
// which code ran rather than which was meant to. 0 = not called yet,
// 1 = answered here (the whole-number decimator), 2 = passed on to WDL.
int bl616_haptics_decimator_state(void) {
    return !g_called ? 0 : (g_active ? 1 : 2);
}

int __real__ZN13WDL_Resampler15ResamplePrepareEiiPPf(WDL_Resampler *self, int out_samples, int nch,
                                                     WDL_ResampleSample **inbuffer);
int __real__ZN13WDL_Resampler11ResampleOutEPfiii(WDL_Resampler *self, WDL_ResampleSample *out, int nsamples_in,
                                                 int nsamples_out, int nch);

int PORT_FAST_FUNC(__wrap__ZN13WDL_Resampler15ResamplePrepareEiiPPf)(WDL_Resampler *self, int out_samples,
                                                                      int nch, WDL_ResampleSample **inbuffer) {
    g_called = true;
    if (g_owner == nullptr && takes_over(self, nch)) {
        g_owner = self;
        g_decimator.reset();
    }
    if (self == g_owner && takes_over(self, nch)) {
        g_active = true;
        return g_decimator.prepare(out_samples, inbuffer);
    }
    if (self == g_owner) g_active = false;
    return __real__ZN13WDL_Resampler15ResamplePrepareEiiPPf(self, out_samples, nch, inbuffer);
}

int PORT_FAST_FUNC(__wrap__ZN13WDL_Resampler11ResampleOutEPfiii)(WDL_Resampler *self, WDL_ResampleSample *out,
                                                                  int nsamples_in, int nsamples_out, int nch) {
    if (self == g_owner && g_active) {
        return g_decimator.out(out, nsamples_in, nsamples_out);
    }
    return __real__ZN13WDL_Resampler11ResampleOutEPfiii(self, out, nsamples_in, nsamples_out, nch);
}

} // extern "C"
