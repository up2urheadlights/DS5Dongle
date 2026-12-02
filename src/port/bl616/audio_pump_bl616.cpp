// BL616: drain TinyUSB's speaker FIFO every main-loop pass.
//
// The shared audio_loop() (src/audio.cpp) takes at most one 1 ms USB packet
// per call: tud_audio_read(raw, sizeof(raw)) with raw[] 384 bytes, 48 frames of
// 4 channels x 16 bit. That assumes the main loop passes at least 1000 times a
// second, which it does on the Pico, where it has core 0 to itself.
//
// On this single-core target it does not while the speaker plays. The audio
// worker is a task at the main loop's priority (port_bl616.cpp launch_worker),
// and the main loop hands it the core once per pass (bt_transport_bl616.cpp,
// taskYIELD at the end of bt_transport_poll). While the worker is encoding it
// keeps the core until the next tick, so the main loop runs about one pass per
// 1 ms tick, fewer when higher-priority tasks take a tick. Variant P measured
// 760 passes a second during a stream, against 7,300 idle. TinyUSB's speaker
// FIFO (8 packets, 3136 bytes: tusb_config.h CFG_TUD_AUDIO_FUNC_1_EP_OUT_SW_BUF_SZ)
// then sat full -- P logged 3136 B in every line -- and it is configured
// overwritable (audio_device.c tu_fifo_config(..., true)), so each packet that
// arrived with the FIFO full overwrote the oldest unread audio: about a quarter
// of the stream lost, in pieces.
//
// The call is wrapped at link time (-Wl,--wrap=_Z10audio_loopv, CMakeLists.txt)
// so the shared code stays unchanged: after the first call, audio_loop() is
// called again while a whole packet is waiting, at most kMaxCallsPerPass times
// in all (the FIFO's depth in packets). The extra calls also run the mic pacing
// and audio_bt_task() again; both only act when they have something to do (the
// mic is paced by the clock, the BT task by its queue levels).
//
// Variant S: the worker now runs above the main loop, so the main loop waits
// out each Opus encode and then finds several packets waiting. The FIFO holds
// 16 packets for that (bl616_tusb_mem.h), and the limit below follows it.

#include <cstdint>

#include "port/port_mem.h"
#include "tusb.h"

#if DS5_BL616_DIAG_LOG
extern "C" {
#include "diag_log.h"
}
#endif

namespace {
// One 1 ms packet of the speaker stream: 48 frames x 4 channels x 2 bytes, the
// size of audio_loop()'s read buffer (audio.cpp, int16_t raw[192]).
constexpr uint16_t kPacketBytes = 48 * 4 * 2;
// The FIFO's depth in whole packets: 16 since variant S (bl616_tusb_mem.h),
// when the main loop started waiting out whole Opus encodes and so finds more
// packets waiting at once.
constexpr int kMaxCallsPerPass = CFG_TUD_AUDIO_FUNC_1_EP_OUT_SW_BUF_SZ / kPacketBytes;
static_assert(kMaxCallsPerPass >= 8, "speaker FIFO smaller than the shared default");
} // namespace

extern "C" void __real__Z10audio_loopv(void);
extern "C" void __wrap__Z10audio_loopv(void);

extern "C" void PORT_FAST_FUNC(__wrap__Z10audio_loopv)(void) {
#if DS5_BL616_DIAG_LOG
    diag_set_where(DIAG_WHERE_AUDIO_LOOP);
    // Variant W: the cycles audio_loop() costs the main task, for the [w] line.
    diag_stage_audio_loop(1);
    const uint32_t stage_begin = diag_stage_begin();
#endif
    int calls = 1;
    __real__Z10audio_loopv();
    while (calls < kMaxCallsPerPass && tud_audio_available() >= kPacketBytes) {
        __real__Z10audio_loopv();
        ++calls;
    }
#if DS5_BL616_DIAG_LOG
    diag_stage_end(DIAG_STAGE_AUDIO_LOOP, stage_begin);
    diag_stage_audio_loop(0);
    diag_audio_note_pump(static_cast<uint32_t>(calls));
    diag_set_where(DIAG_WHERE_AUDIO_LOOP | DIAG_WHERE_RETURNED);
#endif
}
