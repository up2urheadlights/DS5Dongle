// Debug build only (variant Q): the speaker pipeline measured stage by stage,
// and the CPU each task actually gets.
//
// The shared audio code (src/audio.cpp) is not edited. Every call it makes out
// of its own translation unit is wrapped at link time (-Wl,--wrap, see
// CMakeLists.txt), as diag_probes.c does for the main loop:
//
//   USB iso OUT -> TinyUSB FIFO     tu_fifo_write_n_access_mode (audio_device.c)
//   FIFO -> audio_loop()            tud_audio_n_read
//   pcm queue -> worker resample    speaker_resample_process
//   worker Opus encode              opus_encode_float
//   worker mic decode               opus_decode
//   reports -> Bluetooth            bt_write (calls from audio.cpp and main.cpp;
//                                   bt.cpp's own calls are not wrapped)
//
// The queues themselves (port::Queue, inline) cannot be wrapped; what entered
// and left each is computed from the stage counts above, and labelled computed.
//
// CPU per task: FreeRTOS's trace hooks (FreeRTOSConfig.h, DS5_BL616_TASK_CPU)
// call diag_task_switch_out/in on every context switch, which add the time,
// cycles (mcycle), instructions (minstret) and, once enabled, the E907's L1
// cache access/miss counters since the task was switched in.
// Interrupt handlers run on the interrupted task's stack and time, so their
// cost is counted to whichever task they interrupted. From the same counters,
// the CPU time of one Opus encode excludes the time other tasks ran during it,
// which wall-clock time does not: the main loop and the worker time-slice at
// the 1 ms tick.

#include <cstdint>
#include <cstdio>
#include <cstring>

#include "opus.h"
#include "port/port.h"
#include "speaker_resample.h"
#include "tusb.h"
#include "worker_sched_bl616.h"

extern "C" {
#include "bflb_irq.h"
#include "bflb_mtimer.h"
#include "FreeRTOS.h"
#include "task.h"
#include "mm.h"
#include "diag_log.h"

// Variant S: where the encoder's code actually ended up (CMakeLists.txt,
// opus_to_ram.cmake). Declared by name only, for their addresses: the linker
// does not check the types, and nothing here calls them.
extern char __itcm_start__[], __itcm_end__[]; // SDK linker script: the RAM code section
void celt_encode_with_ec(void);               // celt_encoder.c
void quant_all_bands(void);                   // bands.c
void clt_mdct_forward_c(void);                // mdct.c
void opus_fft_impl(void);                     // kiss_fft.c
void alg_quant(void);                         // vq.c
void ec_enc_uint(void);                       // entenc.c
// Variant U: the rest of the encoder's per-frame path, the static mode tables
// and the mic decoder, also moved to RAM (CMakeLists.txt).
void opus_custom_mode_create(void);           // modes.c (its tables are in the same object)
void celt_decode_with_ec(void);               // celt_decoder.c
void ec_dec_uint(void);                       // entdec.c
}                                             // opus_encoder_ctl (opus_encoder.c): RAM since variant U

extern port::Queue audio_fifo, audio_spk_fifo, haptics_fifo; // audio.cpp
extern port::Queue mic_fifo, mic_decode_fifo;               // audio.cpp
extern port::Queue send_fifo;                               // bt.cpp
bool audio_mic_active();                                    // audio.cpp

namespace {

inline uint32_t now_us32() { return static_cast<uint32_t>(bflb_mtimer_get_time_us()); }

// ------------------------------------------------------------ CPU per task
//
// Counters per task: microseconds, then the E907's mcycle and minstret, then
// (once enabled, see hpm_enable) four of its T-Head performance counters: L1
// I-cache accesses and misses (mhpmevent3/4 = 1/2) and L1 D-cache read
// accesses and misses (mhpmevent14/15 = 12/13). The event numbers are the
// SDK's (drivers/lhal/include/arch/risc-v/t-head/rv_hpm.h). Only the low 32
// bits are read: a task never runs 13 s without a switch at 320 MHz.

enum { C_US, C_CYC, C_INS, C_IA, C_IM, C_DA, C_DM, C_N };
constexpr int kHpmFirst = C_IA;

// 0 until hpm_enable() has run; reading an HPM counter the core does not have
// would trap, so the hooks read only mcycle/minstret until then.
volatile uint32_t g_hpm_on = 0;

inline uint32_t rd_csr_counter(int which) {
    uint32_t v = 0;
    switch (which) {
        case C_US: v = now_us32(); break;
        case C_CYC: __asm__ volatile("csrr %0, mcycle" : "=r"(v)); break;
        case C_INS: __asm__ volatile("csrr %0, minstret" : "=r"(v)); break;
        case C_IA: __asm__ volatile("csrr %0, mhpmcounter3" : "=r"(v)); break;
        case C_IM: __asm__ volatile("csrr %0, mhpmcounter4" : "=r"(v)); break;
        case C_DA: __asm__ volatile("csrr %0, mhpmcounter14" : "=r"(v)); break;
        case C_DM: __asm__ volatile("csrr %0, mhpmcounter15" : "=r"(v)); break;
        default: break;
    }
    return v;
}

inline void read_all(uint32_t *v) {
    const int n = g_hpm_on ? C_N : kHpmFirst;
    for (int i = 0; i < n; i++) v[i] = rd_csr_counter(i);
    for (int i = n; i < C_N; i++) v[i] = 0;
}

constexpr int kSlots = 16;
struct CpuSlot {
    void *tcb;
    char name[configMAX_TASK_NAME_LEN];
    uint64_t c[C_N];
};
CpuSlot g_slots[kSlots];
CpuSlot *g_cur = nullptr;
uint32_t g_in[C_N];
uint32_t g_switches;
uint32_t g_slots_full; // switches into a task that found no free slot

struct CpuNow {
    uint64_t c[C_N];
};

// A task's totals, including the slice it is in now if it is running. Must be
// called with interrupts masked.
CpuNow slot_now_locked(const CpuSlot *s) {
    CpuNow r;
    for (int i = 0; i < C_N; i++) r.c[i] = s->c[i];
    if (s == g_cur) {
        uint32_t v[C_N];
        read_all(v);
        for (int i = 0; i < C_N; i++) r.c[i] += static_cast<uint32_t>(v[i] - g_in[i]);
    }
    return r;
}

// The calling task's own totals so far (the wrappers run on the worker).
bool self_now(CpuNow *out) {
    const uintptr_t f = bflb_irq_save();
    const bool ok = g_cur != nullptr;
    if (ok) *out = slot_now_locked(g_cur);
    bflb_irq_restore(f);
    return ok;
}

// The HPM counters, enabled once, lazily from the monitor task when the first
// audio report is due, never at boot: if this core lacked them the csrw would
// trap (FAULT, illegal instruction, then a reset). A word in RAM that survives
// a software reset records the attempt, so a boot after such a fault skips it
// and says so instead of faulting at every stream.
constexpr uint32_t kHpmTrying = 0x48504D3FU; // "HPM?"
constexpr uint32_t kHpmOk = 0x48504D21U;     // "HPM!"
uint32_t g_hpm_attempt __attribute__((section(".noinit_data.ds5_hpm")));
bool g_hpm_tried = false;

void hpm_enable() {
    if (g_hpm_tried) return;
    g_hpm_tried = true;
    // Through the non-cacheable alias only (as diag_log.c does for its ring):
    // the "trying" mark must be in RAM, not a cache line, if the next
    // instruction traps and resets.
    const uintptr_t a = reinterpret_cast<uintptr_t>(&g_hpm_attempt);
    volatile uint32_t *guard = reinterpret_cast<volatile uint32_t *>((a >> 28) == 0x6U ? (a & 0x2FFFFFFFU) : a);
    if (*guard == kHpmTrying) {
        diag_logf_mon("[cpu] HPM cache counters SKIPPED: the previous boot reset while enabling them"
                      " (a FAULT line there says why); cache figures could not be measured\r\n");
        *guard = 0;
        return;
    }
    diag_logf_mon("[cpu] enabling the E907 HPM cache counters (mhpmevent3/4 = 1/2, 14/15 = 12/13);"
                  " a FAULT right after this line means the core lacks them\r\n");
    *guard = kHpmTrying;
    const uintptr_t f = bflb_irq_save();
    __asm__ volatile("csrw mhpmevent3, %0" ::"r"(1u));
    __asm__ volatile("csrw mhpmevent4, %0" ::"r"(2u));
    __asm__ volatile("csrw mhpmevent14, %0" ::"r"(12u));
    __asm__ volatile("csrw mhpmevent15, %0" ::"r"(13u));
    // Restart the running slice's baseline with the new counters included.
    uint32_t v[C_N];
    g_hpm_on = 1;
    read_all(v);
    for (int i = kHpmFirst; i < C_N; i++) g_in[i] = v[i];
    bflb_irq_restore(f);
    *guard = kHpmOk;
    diag_logf_mon("[cpu] HPM cache counters enabled\r\n");
}

// ------------------------------------------------------- stage counters

struct MinMax {
    uint32_t n, min, max;
    uint64_t sum;
    void add(uint32_t v) {
        if (n == 0 || v < min) min = v;
        if (v > max) max = v;
        sum += v;
        ++n;
    }
};

struct Stats {
    // USB FIFO writes (TinyUSB, from tud_task)
    uint32_t ff_out_writes, ff_out_bytes, ff_out_over_writes, ff_out_over_bytes;
    uint32_t ff_in_over_bytes; // mic IN FIFO: bytes overwritten by tud_audio_write
    // audio_loop reads
    uint32_t rd_calls, rd_bytes, rd_short, rd_empty;
    uint32_t lvl_min, lvl_max; // FIFO level before each read
    bool lvl_seen;
    // the pump (audio_pump_bl616.cpp)
    uint32_t pump_passes, pump_calls, pump_max;
    // worker
    MinMax rs_wall;           // speaker_resample_process wall us
    MinMax enc_wall, enc_cpu; // opus_encode_float wall / own-CPU us
    uint64_t enc_c[C_N]; // own counters summed over the encodes (C_US unused: enc_cpu)
    uint32_t enc_len_min, enc_len_max, enc_fail; // min 0 = none this interval
    MinMax dec_wall;
    uint32_t dec_fail; // variant U: opus_decode returned <= 0
    // variant U: mic packets from the pad (main.cpp -> mic_add_queue)
    uint32_t mic_pkts, mic_pkts_open, mic_bytes;
    uint8_t mic_toc;
    uint16_t mic_len;
    // bt_write
    uint32_t id39, id36, id32, id31, id_other, send_full, seq_repeat, seq_gap, pc_bad;
    uint32_t gap39_max_us, gap39_over32;
};

Stats g_st;
// What the last report said, to print deltas.
Stats g_last;

uint8_t g_last_seq = 0xFF;
uint8_t g_last_pc = 0;
bool g_last_audio_was_39 = false;
uint32_t g_last39_us = 0;
bool g_have_last39 = false;

template <typename F>
inline void locked(F f) {
    const uintptr_t fl = bflb_irq_save();
    f();
    bflb_irq_restore(fl);
}

} // namespace

// ------------------------------------------------------------ the hooks

extern "C" void diag_task_switch_out(void *tcb) {
    (void) tcb;
    CpuSlot *s = g_cur;
    if (s == nullptr) return;
    uint32_t v[C_N];
    read_all(v);
    for (int i = 0; i < C_N; i++) s->c[i] += static_cast<uint32_t>(v[i] - g_in[i]);
    g_cur = nullptr;
}

extern "C" void diag_task_switch_in(void *tcb) {
    ++g_switches;
    CpuSlot *s = nullptr, *free_slot = nullptr;
    for (auto &slot : g_slots) {
        if (slot.tcb == tcb) {
            s = &slot;
            break;
        }
        if (slot.tcb == nullptr && free_slot == nullptr) free_slot = &slot;
    }
    const char *name = pcTaskGetName(static_cast<TaskHandle_t>(tcb));
    if (s == nullptr) {
        if (free_slot == nullptr) {
            ++g_slots_full;
            g_cur = nullptr;
            return;
        }
        s = free_slot;
        s->tcb = tcb;
        strncpy(s->name, name, sizeof(s->name) - 1);
        s->name[sizeof(s->name) - 1] = '\0';
    } else if (strncmp(s->name, name, sizeof(s->name) - 1) != 0) {
        // A TCB address reused by a new task: start its counts over.
        strncpy(s->name, name, sizeof(s->name) - 1);
        s->name[sizeof(s->name) - 1] = '\0';
        for (auto &c : s->c) c = 0;
    }
    g_cur = s;
    read_all(g_in);
}

// ------------------------------------------------ variant U: PC sampler
//
// T measured the core about 98% busy while the speaker played (worker 50%,
// main loop 30%, Bluetooth controller 17%; no IDLE time in any [cpu] line),
// with each task's IPC falling as its cache misses rise. The [cpu] line says
// which task; this says which code. Timer 0 (diag_log.c, every 997 us)
// samples the interrupted program counter; the samples are counted per 1 KB
// block of code, and every 5 s the busiest blocks are printed by start address.
// Map an address to its functions with the build's ELF, staged next to the
// image: riscv64-unknown-elf-nm -n -S <elf>, or addr2line -f -e <elf> <addr>.

namespace {
constexpr uint32_t kFlashBase = 0xA0000000u, kFlashSpan = 0x120000u; // XIP image (about 1.1 MB)
constexpr uint32_t kRamBase = 0x62FC0000u, kRamSpan = 0x20000u;      // RAM code (the itcm section)
constexpr uint32_t kRomBase = 0x90000000u, kRomSpan = 0x20000u;      // mask ROM (ROM API functions)
constexpr uint32_t kBlockShift = 10;                                 // 1 KB blocks
constexpr uint32_t kFlashBlocks = kFlashSpan >> kBlockShift;
constexpr uint32_t kRamBlocks = kRamSpan >> kBlockShift;
constexpr uint32_t kRomBlocks = kRomSpan >> kBlockShift;
constexpr uint32_t kBlocks = kFlashBlocks + kRamBlocks + kRomBlocks;
enum { P_FLASH, P_RAM, P_ROM, P_OTHER, P_N };
uint16_t g_prof[kBlocks];
uint32_t g_prof_task[kSlots + 1][P_N]; // per CPU slot; the last: no task (inside the scheduler)
uint32_t g_prof_other;                 // samples outside all three ranges
uint32_t g_prof_total;

uint32_t block_address(uint32_t idx) {
    if (idx < kFlashBlocks) return kFlashBase + (idx << kBlockShift);
    idx -= kFlashBlocks;
    if (idx < kRamBlocks) return kRamBase + (idx << kBlockShift);
    idx -= kRamBlocks;
    return kRomBase + (idx << kBlockShift);
}
} // namespace

// Timer 0 interrupt: one sample.
extern "C" void diag_prof_sample(uint32_t pc) {
    uint32_t idx = kBlocks;
    int kind = P_OTHER;
    if (pc - kFlashBase < kFlashSpan) {
        idx = (pc - kFlashBase) >> kBlockShift;
        kind = P_FLASH;
    } else if (pc - kRamBase < kRamSpan) {
        idx = kFlashBlocks + ((pc - kRamBase) >> kBlockShift);
        kind = P_RAM;
    } else if (pc - kRomBase < kRomSpan) {
        idx = kFlashBlocks + kRamBlocks + ((pc - kRomBase) >> kBlockShift);
        kind = P_ROM;
    }
    if (idx < kBlocks) {
        if (g_prof[idx] != 0xFFFFu) ++g_prof[idx];
    } else {
        ++g_prof_other;
    }
    const int slot = g_cur != nullptr ? static_cast<int>(g_cur - g_slots) : kSlots;
    ++g_prof_task[slot][kind];
    ++g_prof_total;
}

// Monitor task, every 5 s: the busiest blocks since the last line, then zero.
extern "C" void bl616_diag_prof_line(uint32_t now_ms, int streaming) {
    constexpr int kTop = 24;
    uint32_t top_idx[kTop];
    uint16_t top_n[kTop];
    int nt = 0;
    for (uint32_t i = 0; i < kBlocks; i++) {
        const uint16_t c = g_prof[i];
        if (c == 0 || (nt == kTop && c <= top_n[kTop - 1])) continue;
        int p = nt < kTop ? nt++ : kTop - 1;
        while (p > 0 && top_n[p - 1] < c) {
            top_n[p] = top_n[p - 1];
            top_idx[p] = top_idx[p - 1];
            --p;
        }
        top_n[p] = c;
        top_idx[p] = i;
    }
    static uint32_t task[kSlots + 1][P_N];
    static char names[kSlots][configMAX_TASK_NAME_LEN];
    uint32_t total = 0;
    locked([&] {
        memcpy(task, g_prof_task, sizeof(task));
        for (int i = 0; i < kSlots; i++) memcpy(names[i], g_slots[i].name, sizeof(names[i]));
        total = g_prof_total;
        memset(g_prof, 0, sizeof(g_prof));
        memset(g_prof_task, 0, sizeof(g_prof_task));
        g_prof_other = 0;
        g_prof_total = 0;
    });
    uint32_t kind_sum[P_N] = {};
    for (int s = 0; s <= kSlots; s++)
        for (int k = 0; k < P_N; k++) kind_sum[k] += task[s][k];
    static char buf[1000];
    const uint32_t t = total ? total : 1u;
    int n = snprintf(buf, sizeof(buf),
                     "[prof] t=%lu last 5 s%s: %lu samples | flash %lu%% RAM code %lu%% ROM %lu%% other %lu%%"
                     " | per task, samples in flash/RAM/ROM/other:",
                     (unsigned long) now_ms, streaming ? " (a stream open at the end)" : "", (unsigned long) total,
                     (unsigned long) (kind_sum[P_FLASH] * 100u / t), (unsigned long) (kind_sum[P_RAM] * 100u / t),
                     (unsigned long) (kind_sum[P_ROM] * 100u / t), (unsigned long) (kind_sum[P_OTHER] * 100u / t));
    for (int s = 0; s <= kSlots && n > 0 && n < static_cast<int>(sizeof(buf)) - 64; s++) {
        const uint32_t sum = task[s][P_FLASH] + task[s][P_RAM] + task[s][P_ROM] + task[s][P_OTHER];
        if (sum == 0) continue;
        n += snprintf(buf + n, sizeof(buf) - n, " %s %lu/%lu/%lu/%lu;", s < kSlots ? names[s] : "(scheduler)",
                      (unsigned long) task[s][P_FLASH], (unsigned long) task[s][P_RAM],
                      (unsigned long) task[s][P_ROM], (unsigned long) task[s][P_OTHER]);
    }
    if (n > 0 && n < static_cast<int>(sizeof(buf)) - 40) {
        n += snprintf(buf + n, sizeof(buf) - n, " | busiest 1 KB blocks, start:samples");
    }
    for (int i = 0; i < nt && n > 0 && n < static_cast<int>(sizeof(buf)) - 24; i++) {
        n += snprintf(buf + n, sizeof(buf) - n, " %08lx:%u", (unsigned long) block_address(top_idx[i]),
                      static_cast<unsigned>(top_n[i]));
    }
    diag_logf_mon("%s\r\n", buf);
}

// --------------------------------------------------------- the wrappers

extern "C" void diag_audio_note_pump(uint32_t calls) {
    locked([&] {
        ++g_st.pump_passes;
        g_st.pump_calls += calls;
        if (calls > g_st.pump_max) g_st.pump_max = calls;
    });
}

extern "C" uint16_t __real_tu_fifo_write_n_access_mode(tu_fifo_t *f, const void *data, uint16_t n,
                                                       const tu_hwfifo_access_t *access_mode);
extern "C" uint16_t __wrap_tu_fifo_write_n_access_mode(tu_fifo_t *f, const void *data, uint16_t n,
                                                       const tu_hwfifo_access_t *access_mode) {
    tu_fifo_t *out_ff = tud_audio_get_ep_out_ff();
    tu_fifo_t *in_ff = tud_audio_get_ep_in_ff();
    if (f != nullptr && (f == out_ff || f == in_ff)) {
        const uint32_t count = tu_fifo_count(f);
        const uint32_t depth = tu_fifo_depth(f);
        const uint32_t over = count + n > depth ? count + n - depth : 0u;
        locked([&] {
            if (f == out_ff) {
                ++g_st.ff_out_writes;
                g_st.ff_out_bytes += n;
                if (over) {
                    ++g_st.ff_out_over_writes;
                    g_st.ff_out_over_bytes += over;
                }
            } else {
                g_st.ff_in_over_bytes += over;
            }
        });
    }
    return __real_tu_fifo_write_n_access_mode(f, data, n, access_mode);
}

extern "C" uint16_t __real_tud_audio_n_read(uint8_t func_id, void *buffer, uint16_t bufsize);
extern "C" uint16_t __wrap_tud_audio_n_read(uint8_t func_id, void *buffer, uint16_t bufsize) {
    tu_fifo_t *ff = tud_audio_get_ep_out_ff();
    const uint32_t level = ff != nullptr ? tu_fifo_count(ff) : 0u;
    const uint16_t got = __real_tud_audio_n_read(func_id, buffer, bufsize);
    locked([&] {
        ++g_st.rd_calls;
        g_st.rd_bytes += got;
        if (got == 0) {
            ++g_st.rd_empty;
        } else if (got < bufsize) {
            ++g_st.rd_short;
        }
        if (!g_st.lvl_seen || level < g_st.lvl_min) g_st.lvl_min = level;
        if (!g_st.lvl_seen || level > g_st.lvl_max) g_st.lvl_max = level;
        g_st.lvl_seen = true;
    });
    return got;
}

extern "C" int __real__Z24speaker_resample_processR16SpeakerResamplerPf(SpeakerResampler &r, float *out);
extern "C" int __wrap__Z24speaker_resample_processR16SpeakerResamplerPf(SpeakerResampler &r, float *out) {
    const uint32_t t0 = now_us32();
    const int n = __real__Z24speaker_resample_processR16SpeakerResamplerPf(r, out);
    const uint32_t dt = now_us32() - t0;
    locked([&] { g_st.rs_wall.add(dt); });
    return n;
}

// Variant V: a drop injector, to settle whether the static IS the dropped
// blocks. T and U measured 8-14 of the 93.75 speaker blocks a second never
// encoded whenever the music was busy, and he heard static; with light
// content, no drops. That is a correlation. Here the firmware drops blocks
// itself, at a rate like the natural one, on a fixed schedule, so a steady
// test tone (light content: no natural drops) is heard with and without them:
// while the speaker stream is open, 20 s ON / 20 s OFF by uptime (ON when
// uptime / 20 s is odd), and during ON every 9th encode is skipped (about
// 10.4 blocks a second). A skipped encode returns an error, so speaker_proc()
// queues nothing for that block: the same hole a natural drop leaves (the
// block never reaches the encoder; the 0x39 report waits for the next two).
// Each phase change is an [inject] line; [aud-q] counts them per second.
namespace {
constexpr uint32_t kInjectPhaseMs = 20000;
constexpr uint32_t kInjectEvery = 9;
uint32_t g_inj_calls, g_inj_skipped, g_inj_skipped_last, g_inj_phase_skipped;
int g_inj_phase = -1; // -1 not yet decided, 0 OFF, 1 ON
} // namespace

extern "C" opus_int32 __real_opus_encode_float(OpusEncoder *st, const float *pcm, int frame_size,
                                               unsigned char *data, opus_int32 max_data_bytes);
extern "C" opus_int32 __wrap_opus_encode_float(OpusEncoder *st, const float *pcm, int frame_size,
                                               unsigned char *data, opus_int32 max_data_bytes) {
    {
        const uint32_t now_ms = static_cast<uint32_t>(bflb_mtimer_get_time_ms());
        const int on = (diag_cnt.stream_alt[1] != 0 && ((now_ms / kInjectPhaseMs) & 1u) != 0) ? 1 : 0;
        if (on != g_inj_phase) {
            diag_logf("[inject] t=%lu %s: %s (the phase before skipped %lu encodes)\r\n", (unsigned long) now_ms,
                      on ? "ON" : "OFF",
                      on ? "skipping 1 encode in 9 (about 10.4 blocks a second) until the next 20 s mark"
                         : "the injector skips nothing until the next 20 s mark",
                      (unsigned long) g_inj_phase_skipped);
            g_inj_phase = on;
            g_inj_phase_skipped = 0;
            g_inj_calls = 0;
        }
        if (on && ++g_inj_calls % kInjectEvery == 0) {
            ++g_inj_skipped;
            ++g_inj_phase_skipped;
            return OPUS_INTERNAL_ERROR;
        }
    }
    CpuNow c0{}, c1{};
    const bool have0 = self_now(&c0);
    const uint32_t t0 = now_us32();
    const opus_int32 len = __real_opus_encode_float(st, pcm, frame_size, data, max_data_bytes);
    const uint32_t dt = now_us32() - t0;
    const bool have1 = self_now(&c1);
    locked([&] {
        g_st.enc_wall.add(dt);
        if (have0 && have1) {
            g_st.enc_cpu.add(static_cast<uint32_t>(c1.c[C_US] - c0.c[C_US]));
            for (int i = 0; i < C_N; i++) g_st.enc_c[i] += c1.c[i] - c0.c[i];
        }
        if (len <= 0) {
            ++g_st.enc_fail;
        } else {
            const uint32_t l = static_cast<uint32_t>(len);
            if (g_st.enc_len_min == 0 || l < g_st.enc_len_min) g_st.enc_len_min = l;
            if (l > g_st.enc_len_max) g_st.enc_len_max = l;
        }
    });
    return len;
}

extern "C" int __real_opus_decode(OpusDecoder *st, const unsigned char *data, opus_int32 len, opus_int16 *pcm,
                                  int frame_size, int decode_fec);
extern "C" int __wrap_opus_decode(OpusDecoder *st, const unsigned char *data, opus_int32 len, opus_int16 *pcm,
                                  int frame_size, int decode_fec) {
    const uint32_t t0 = now_us32();
    const int n = __real_opus_decode(st, data, len, pcm, frame_size, decode_fec);
    const uint32_t dt = now_us32() - t0;
    locked([&] {
        g_st.dec_wall.add(dt);
        if (n <= 0) ++g_st.dec_fail;
    });
    return n;
}

// Variant U: every mic packet the pad sends (main.cpp's input-report handler
// calls mic_add_queue with the Opus payload), counted whether or not the mic
// stream is open (mic_add_queue drops it when it is not).
extern "C" void __real__Z13mic_add_queuePht(uint8_t *data, uint16_t len);
extern "C" void __wrap__Z13mic_add_queuePht(uint8_t *data, uint16_t len) {
    const bool open = audio_mic_active();
    locked([&] {
        ++g_st.mic_pkts;
        if (open) ++g_st.mic_pkts_open;
        g_st.mic_bytes += len;
        g_st.mic_len = len;
        if (data != nullptr && len > 0) g_st.mic_toc = data[0];
    });
    __real__Z13mic_add_queuePht(data, len);
}

extern "C" void __real__Z8bt_writePKht(const uint8_t *data, uint16_t len);
extern "C" void __wrap__Z8bt_writePKht(const uint8_t *data, uint16_t len) {
    if (data != nullptr && len >= 10) {
        const uint8_t id = data[0];
        const uint8_t seq = data[1] >> 4;
        const bool full = send_fifo.is_full();
        const uint32_t now = now_us32();
        locked([&] {
            if (full) ++g_st.send_full;
            switch (id) {
                case 0x39: ++g_st.id39; break;
                case 0x36: ++g_st.id36; break;
                case 0x32: ++g_st.id32; break;
                case 0x31: ++g_st.id31; break;
                default: ++g_st.id_other; break;
            }
            if (g_last_seq != 0xFF) {
                if (seq == g_last_seq) {
                    ++g_st.seq_repeat;
                } else if (seq != ((g_last_seq + 1) & 0x0F)) {
                    ++g_st.seq_gap;
                }
            }
            g_last_seq = seq;
            if (id == 0x39) {
                // audio_send_double: pkt[9] = packetCounter += 2.
                const uint8_t pc = data[9];
                if (g_last_audio_was_39 && pc != static_cast<uint8_t>(g_last_pc + 2)) ++g_st.pc_bad;
                g_last_pc = pc;
                g_last_audio_was_39 = true;
                if (g_have_last39) {
                    const uint32_t gap = now - g_last39_us;
                    if (gap > g_st.gap39_max_us) g_st.gap39_max_us = gap;
                    if (gap > 32000u) ++g_st.gap39_over32;
                }
                g_last39_us = now;
                g_have_last39 = true;
            } else if (id == 0x36 || (id == 0x32 && data[3] == 4)) {
                g_last_audio_was_39 = false; // another audio report moved packetCounter
            }
        });
    }
    __real__Z8bt_writePKht(data, len);
}


// ------------------------------------------------------------ the report

namespace {
struct CpuLast {
    void *tcb;
    uint64_t c[C_N];
};
CpuLast g_cpu_last[kSlots];
uint32_t g_cpu_last_switches;
uint32_t g_rep_last_us;
size_t g_lvl_pcm_last, g_lvl_opus_last, g_lvl_hap_last;

uint32_t avg(const MinMax &now, const MinMax &last) {
    const uint32_t n = now.n - last.n;
    return n ? static_cast<uint32_t>((now.sum - last.sum) / n) : 0u;
}

uint32_t min_or_0(const MinMax &m) { return m.min == 0xFFFFFFFFu ? 0u : m.min; }

// "x.yy" of a ratio, into buf.
const char *ratio2(char *buf, size_t cap, uint64_t num, uint64_t den) {
    if (den == 0) {
        snprintf(buf, cap, "n/a");
    } else {
        const uint64_t r = num * 100u / den;
        snprintf(buf, cap, "%lu.%02lu", (unsigned long) (r / 100u), (unsigned long) (r % 100u));
    }
    return buf;
}

// Cache misses per 1000 instructions, or why there is no figure.
const char *per_kinstr(char *buf, size_t cap, uint64_t miss, uint64_t acc, uint64_t ins) {
    if (!g_hpm_on) {
        snprintf(buf, cap, "n/a");
    } else if (acc == 0) {
        snprintf(buf, cap, "0 accesses (counter not counting?)");
    } else {
        snprintf(buf, cap, "%lu/kinstr", (unsigned long) (ins ? miss * 1000u / ins : 0u));
    }
    return buf;
}
} // namespace

namespace {
// "RAM", "flash" or "?": which memory an address is in, as linked.
const char *where(const void *p) {
    const uintptr_t a = reinterpret_cast<uintptr_t>(p);
    if (a >= reinterpret_cast<uintptr_t>(__itcm_start__) && a < reinterpret_cast<uintptr_t>(__itcm_end__)) return "RAM";
    if (a >= 0xA0000000u && a < 0xA0400000u) return "flash";
    return "?";
}

// Once per stream: what variant S changed, read back from the running image
// and the scheduler rather than restated from the source.
void print_variant_s_line(uint32_t now_ms) {
    TaskHandle_t w = xTaskGetHandle("audio_worker");
    TaskHandle_t m = xTaskGetHandle("ds5_main");
    tu_fifo_t *ff = tud_audio_get_ep_out_ff();
    const void *fns[] = {reinterpret_cast<const void *>(&celt_encode_with_ec),
                         reinterpret_cast<const void *>(&quant_all_bands),
                         reinterpret_cast<const void *>(&clt_mdct_forward_c),
                         reinterpret_cast<const void *>(&opus_fft_impl),
                         reinterpret_cast<const void *>(&alg_quant),
                         reinterpret_cast<const void *>(&ec_enc_uint),
                         reinterpret_cast<const void *>(&opus_encoder_ctl),
                         reinterpret_cast<const void *>(&__real_opus_encode_float),
                         reinterpret_cast<const void *>(&opus_custom_mode_create),
                         reinterpret_cast<const void *>(&__real_opus_decode),
                         reinterpret_cast<const void *>(&celt_decode_with_ec),
                         reinterpret_cast<const void *>(&ec_dec_uint)};
    diag_logf_mon("[aud-s] t=%lu code: celt_encode_with_ec %s 0x%08lx, quant_all_bands %s, clt_mdct_forward_c %s,"
                  " opus_fft_impl %s, alg_quant %s, ec_enc_uint %s, opus_encoder_ctl %s; variant U, RAM expected:"
                  " opus_encode_float %s, modes (tables) %s, opus_decode %s, celt_decode_with_ec %s, ec_dec_uint %s"
                  " | RAM code section %lu B | priority worker %lu, main %lu | speaker FIFO %u B | heap free %lu B\r\n",
                  (unsigned long) now_ms, where(fns[0]), (unsigned long) reinterpret_cast<uintptr_t>(fns[0]),
                  where(fns[1]), where(fns[2]), where(fns[3]), where(fns[4]), where(fns[5]), where(fns[6]),
                  where(fns[7]), where(fns[8]), where(fns[9]), where(fns[10]), where(fns[11]),
                  (unsigned long) (__itcm_end__ - __itcm_start__),
                  w != nullptr ? (unsigned long) uxTaskPriorityGet(w) : 0ul,
                  m != nullptr ? (unsigned long) uxTaskPriorityGet(m) : 0ul,
                  ff != nullptr ? (unsigned) tu_fifo_depth(ff) : 0u, (unsigned long) kfree_size(0));
}
} // namespace

// Variant T: what the worker/main-loop handoff did (src/port/bl616/
// port_bl616.cpp, worker_sched_bl616.h), as counted there, since the last line.
extern "C" void bl616_diag_sched_line(uint32_t now_ms, int streaming) {
    static bl616_sched_stats last{};
    static uint32_t last_us = 0;
    bl616_sched_stats *g = bl616_sched_stats_get();
    bl616_sched_stats s;
    locked([&] {
        s.main_passes = g->main_passes;
        s.items = g->items;
        s.idle_waits = g->idle_waits;
        s.idle_woken_by_work = g->idle_woken_by_work;
        s.idle_timeouts = g->idle_timeouts;
        s.handoff_waits = g->handoff_waits;
        s.handoff_timeouts = g->handoff_timeouts;
        s.worker_state = g->worker_state;
        s.main_gap_max_us = g->main_gap_max_us;
        s.worker_run_max_us = g->worker_run_max_us;
        g->main_gap_max_us = 0;
        g->worker_run_max_us = 0;
    });
    const uint32_t now_us = now_us32();
    const unsigned el_ms = last_us != 0 ? (now_us - last_us + 500u) / 1000u : 0u;
    last_us = now_us;
    static const char *const states[] = {"not started", "blocked (no work)", "blocked (waiting for a main pass)",
                                         "running"};
    diag_logf_mon("[sched] t=%lu in %u ms%s: main loop passes +%lu, longest gap between passes %lu us | worker:"
                  " items +%lu, blocked with no work +%lu (woken by queued work +%lu, by the 10 ms timeout +%lu),"
                  " blocked for a main pass between items +%lu (went on after 20 ms +%lu), longest run without"
                  " blocking %lu us, now %s\r\n",
                  (unsigned long) now_ms, el_ms, streaming ? " (stream open)" : "",
                  (unsigned long) (s.main_passes - last.main_passes), (unsigned long) s.main_gap_max_us,
                  (unsigned long) (s.items - last.items), (unsigned long) (s.idle_waits - last.idle_waits),
                  (unsigned long) (s.idle_woken_by_work - last.idle_woken_by_work),
                  (unsigned long) (s.idle_timeouts - last.idle_timeouts),
                  (unsigned long) (s.handoff_waits - last.handoff_waits),
                  (unsigned long) (s.handoff_timeouts - last.handoff_timeouts), (unsigned long) s.worker_run_max_us,
                  s.worker_state < 4 ? states[s.worker_state] : "?");
    last.main_passes = s.main_passes;
    last.items = s.items;
    last.idle_waits = s.idle_waits;
    last.idle_woken_by_work = s.idle_woken_by_work;
    last.idle_timeouts = s.idle_timeouts;
    last.handoff_waits = s.handoff_waits;
    last.handoff_timeouts = s.handoff_timeouts;
}

namespace {
// Variant U: the mic path end to end, once a second while the mic interface is
// open or anything moved on it. T measured: itf 2 at alt 1 only for 7-9 ms at
// a time (53385-53394, 122750-122757, 131061-131069), ep 0x82 armed 3 times,
// len=0 each, completed 0 times. Expected while recording: about 1000 data
// packets a second of 188-196 B, pad mic packets about 100 a second.
uint32_t g_mic_last_in_bytes, g_mic_last_soft, g_mic_last_tx0, g_mic_last_done;

void print_mic_line(uint32_t now_ms, unsigned el_ms, const Stats &s, const Stats &l) {
    uint32_t in_bytes = 0, inmps2 = 0, ise = 0, sfn = 0;
    int zlp_waiting = 0;
    bl616_dcd_diag_mic(&in_bytes, &inmps2, &ise, &sfn, &zlp_waiting);
    uint32_t soft = 0, tx0 = 0;
    bl616_dcd_iso_zlp_counts(&soft, &tx0);
    const uint32_t done = diag_cnt.usb_done_in[2];
    const uint32_t d_done = done - g_mic_last_done, d_soft = soft - g_mic_last_soft;
    const uint32_t d_bytes = in_bytes - g_mic_last_in_bytes, d_tx0 = tx0 - g_mic_last_tx0;
    const uint32_t d_pkts = s.mic_pkts - l.mic_pkts;
    const uint8_t alt = diag_cnt.stream_alt[2];
    g_mic_last_done = done;
    g_mic_last_soft = soft;
    g_mic_last_in_bytes = in_bytes;
    g_mic_last_tx0 = tx0;
    if (alt == 0 && d_done == 0 && d_pkts == 0 && ise == 0) return;

    // RFC 6716 TOC byte: config (bits 7-3) 0-11 SILK, 12-15 hybrid, 16-31 CELT;
    // bit 2 stereo; bits 1-0 frames per packet code.
    const uint8_t toc = s.mic_toc;
    const unsigned config = toc >> 3;
    static const char *const celt_ms[4] = {"2.5", "5", "10", "20"};
    char tocs[64];
    if (s.mic_pkts == 0) {
        snprintf(tocs, sizeof(tocs), "none yet");
    } else if (config >= 16) {
        snprintf(tocs, sizeof(tocs), "0x%02x = CELT %s ms, %s, code %u", toc, celt_ms[config & 3u],
                 (toc & 4u) ? "stereo" : "mono", toc & 3u);
    } else {
        snprintf(tocs, sizeof(tocs), "0x%02x = %s config %u, %s, code %u", toc, config >= 12 ? "hybrid" : "SILK",
                 config, (toc & 4u) ? "stereo" : "mono", toc & 3u);
    }
    tu_fifo_t *ff = tud_audio_get_ep_in_ff();
    const uint32_t n_dec = s.dec_wall.n - l.dec_wall.n;
    diag_logf_mon("[mic] t=%lu in %u ms: itf2 alt %u, host mic open %s | usb ep 0x82: data packets +%lu (+%lu B,"
                  " exp ~1000 x 192 B/s), zero-length done by the driver +%lu, TX0BYTE irqs ignored +%lu, zero-length"
                  " waiting %s; INMPS2 0x%08lx (bit 15 TX0BYTE %s), ISE 0x%08lx, frame %lu | usb mic fifo %u of %u B"
                  " | pad mic packets +%lu (while open +%lu, +%lu B, last %u B, TOC %s) | queues mic %u/8,"
                  " decoded %u/8 | decodes +%lu fail +%lu wall avg %lu max %lu us\r\n",
                  (unsigned long) now_ms, el_ms, (unsigned) alt, audio_mic_active() ? "yes" : "no",
                  (unsigned long) (d_done >= d_soft ? d_done - d_soft : 0u), (unsigned long) d_bytes,
                  (unsigned long) d_soft, (unsigned long) d_tx0, zlp_waiting ? "yes" : "no", (unsigned long) inmps2,
                  (inmps2 & (1u << 15)) ? "PENDING" : "clear", (unsigned long) ise, (unsigned long) sfn,
                  ff != nullptr ? (unsigned) tu_fifo_count(ff) : 0u, ff != nullptr ? (unsigned) tu_fifo_depth(ff) : 0u,
                  (unsigned long) d_pkts, (unsigned long) (s.mic_pkts_open - l.mic_pkts_open),
                  (unsigned long) (s.mic_bytes - l.mic_bytes), (unsigned) s.mic_len, tocs,
                  (unsigned) mic_fifo.level(), (unsigned) mic_decode_fifo.level(), (unsigned long) n_dec,
                  (unsigned long) (s.dec_fail - l.dec_fail), (unsigned long) avg(s.dec_wall, l.dec_wall),
                  (unsigned long) s.dec_wall.max);
}
} // namespace

// Called by the monitor task once a second while a stream is open (diag_log.c).
extern "C" void bl616_diag_audio_lines(uint32_t now_ms) {
    hpm_enable();

    Stats s;
    locked([&] {
        s = g_st;
        // min/max are per report: start them over. n and sum keep growing
        // (deltas are printed); a min of 0xFFFFFFFF means "none this interval".
        g_st.lvl_seen = false;
        g_st.pump_max = 0;
        g_st.gap39_max_us = 0;
        g_st.rs_wall.max = g_st.enc_wall.max = g_st.enc_cpu.max = g_st.dec_wall.max = 0;
        g_st.rs_wall.min = g_st.enc_wall.min = g_st.enc_cpu.min = g_st.dec_wall.min = 0xFFFFFFFFu;
        g_st.enc_len_max = 0;
        g_st.enc_len_min = 0;
    });
    const Stats &l = g_last;
    const uint32_t now_us = now_us32();
    const uint32_t el_us = g_rep_last_us != 0 ? now_us - g_rep_last_us : 0;
    if (g_rep_last_us == 0 || el_us > 2000000u) print_variant_s_line(now_ms); // a stream (re)opened
    g_rep_last_us = now_us;
    const unsigned el_ms = (el_us + 500) / 1000;

    tu_fifo_t *ff = tud_audio_get_ep_out_ff();
    const unsigned depth = ff != nullptr ? tu_fifo_depth(ff) : 0u;
    const uint32_t rd_bytes = s.rd_bytes - l.rd_bytes;
    // Expected per second (src/audio.cpp, 48 kHz x 4 ch x 16 bit in):
    // 384000 B read; pcm blocks of 512 frames 93.75; resample 93.75 (480 frames
    // out each); Opus encodes 93.75 of 200 B; haptics elements 93.75 (32 frames
    // at 3 kHz each); 0x39 reports 46.875 (2 haptics + 2 Opus frames each).
    diag_logf_mon("[aud-usb] t=%lu in %u ms: fifo writes +%lu (+%lu B, exp 384000/s), OVERWRITTEN +%lu B in +%lu writes"
                  " | reads +%lu (+%lu B), short +%lu, empty +%lu | level before read %lu..%lu of %u"
                  " | pump: passes +%lu, audio_loop calls +%lu, max %lu/pass | mic fifo overwritten +%lu B\r\n",
                  (unsigned long) now_ms, el_ms, (unsigned long) (s.ff_out_writes - l.ff_out_writes),
                  (unsigned long) (s.ff_out_bytes - l.ff_out_bytes),
                  (unsigned long) (s.ff_out_over_bytes - l.ff_out_over_bytes),
                  (unsigned long) (s.ff_out_over_writes - l.ff_out_over_writes), (unsigned long) (s.rd_calls - l.rd_calls),
                  (unsigned long) rd_bytes, (unsigned long) (s.rd_short - l.rd_short),
                  (unsigned long) (s.rd_empty - l.rd_empty), (unsigned long) (s.lvl_seen ? s.lvl_min : 0),
                  (unsigned long) (s.lvl_seen ? s.lvl_max : 0), depth, (unsigned long) (s.pump_passes - l.pump_passes),
                  (unsigned long) (s.pump_calls - l.pump_calls), (unsigned long) s.pump_max,
                  (unsigned long) (s.ff_in_over_bytes - l.ff_in_over_bytes));

    const uint32_t n_enc = s.enc_wall.n - l.enc_wall.n;
    const uint32_t n_cpu = s.enc_cpu.n - l.enc_cpu.n;
    uint64_t e[C_N];
    for (int i = 0; i < C_N; i++) e[i] = s.enc_c[i] - l.enc_c[i];
    const uint64_t enc_cpu_sum = s.enc_cpu.sum - l.enc_cpu.sum;
    const unsigned enc_share_pm = el_us ? static_cast<unsigned>(enc_cpu_sum * 1000u / el_us) : 0u;
    char ipc[16], im[40], dm[40];
    diag_logf_mon("[aud-wrk] t=%lu resample +%lu (exp 93.75/s) us %lu/%lu/%lu | opus enc +%lu (exp 93.75/s) fail +%lu"
                  " len %lu..%lu (exp 200) | wall us %lu/%lu/%lu | own cpu us %lu/%lu/%lu = %u.%u%% of the core"
                  " (budget 10667 us per encode on the whole core) | per encode %lu kcycles %lu kinstr IPC %s,"
                  " I$ miss %s, D$ read miss %s | mic dec +%lu wall avg %lu max %lu us\r\n",
                  (unsigned long) now_ms, (unsigned long) (s.rs_wall.n - l.rs_wall.n), (unsigned long) min_or_0(s.rs_wall),
                  (unsigned long) avg(s.rs_wall, l.rs_wall), (unsigned long) s.rs_wall.max, (unsigned long) n_enc,
                  (unsigned long) (s.enc_fail - l.enc_fail), (unsigned long) s.enc_len_min,
                  (unsigned long) s.enc_len_max, (unsigned long) min_or_0(s.enc_wall),
                  (unsigned long) avg(s.enc_wall, l.enc_wall), (unsigned long) s.enc_wall.max,
                  (unsigned long) min_or_0(s.enc_cpu), (unsigned long) avg(s.enc_cpu, l.enc_cpu),
                  (unsigned long) s.enc_cpu.max, enc_share_pm / 10, enc_share_pm % 10,
                  (unsigned long) (n_cpu ? e[C_CYC] / n_cpu / 1000u : 0), (unsigned long) (n_cpu ? e[C_INS] / n_cpu / 1000u : 0),
                  ratio2(ipc, sizeof(ipc), e[C_INS], e[C_CYC]), per_kinstr(im, sizeof(im), e[C_IM], e[C_IA], e[C_INS]),
                  per_kinstr(dm, sizeof(dm), e[C_DM], e[C_DA], e[C_INS]), (unsigned long) (s.dec_wall.n - l.dec_wall.n),
                  (unsigned long) avg(s.dec_wall, l.dec_wall), (unsigned long) s.dec_wall.max);

    // Queues (computed). In = what the stage before produced, out = what the
    // stage after took; the rest, less the change in level, was dropped.
    const size_t lp = audio_fifo.level(), lo = audio_spk_fifo.level(), lh = haptics_fifo.level();
    const uint32_t frames_in = rd_bytes / 8u;
    const uint32_t d39 = s.id39 - l.id39, d36 = s.id36 - l.id36;
    const uint32_t opus_out = 2u * d39 + d36;
    const int32_t opus_drop = static_cast<int32_t>(n_enc) - static_cast<int32_t>(opus_out) -
                              (static_cast<int32_t>(lo) - static_cast<int32_t>(g_lvl_opus_last));
    const uint32_t n_rs = s.rs_wall.n - l.rs_wall.n;
    // pcm blocks into the queue: about frames/512 (audio_loop's partial block
    // carries over, hence "~").
    const uint32_t pcm_in = frames_in / 512u;
    const int32_t pcm_drop = static_cast<int32_t>(pcm_in) - static_cast<int32_t>(n_rs) -
                             (static_cast<int32_t>(lp) - static_cast<int32_t>(g_lvl_pcm_last));
    // haptics: 48 kHz -> 3 kHz, 32 frames per element = 512 input frames.
    const int32_t hap_drop = static_cast<int32_t>(pcm_in) - static_cast<int32_t>(opus_out) -
                             (static_cast<int32_t>(lh) - static_cast<int32_t>(g_lvl_hap_last));
    g_lvl_pcm_last = lp;
    g_lvl_opus_last = lo;
    g_lvl_hap_last = lh;
    diag_logf_mon("[aud-q] t=%lu frames read +%lu (exp 48000/s) | pcm in ~%lu, to resample %lu, dropped ~%ld, now %u/2"
                  " | opus in %lu, to bt %lu, dropped %ld, now %u/2 | haptics in ~%lu, to bt %lu, dropped ~%ld, now %u/2"
                  " | bt speaker frames +%lu (exp 45000/s) | send_fifo full at bt_write +%lu, now %u/10"
                  " | injected drops +%lu (injector %s)\r\n",
                  (unsigned long) now_ms, (unsigned long) frames_in, (unsigned long) pcm_in, (unsigned long) n_rs,
                  (long) pcm_drop, (unsigned) lp, (unsigned long) n_enc, (unsigned long) opus_out, (long) opus_drop,
                  (unsigned) lo, (unsigned long) pcm_in, (unsigned long) opus_out, (long) hap_drop, (unsigned) lh,
                  (unsigned long) (opus_out * 480u), (unsigned long) (s.send_full - l.send_full),
                  (unsigned) send_fifo.level(), (unsigned long) (g_inj_skipped - g_inj_skipped_last),
                  g_inj_phase == 1 ? "ON" : "OFF");
    g_inj_skipped_last = g_inj_skipped;

    diag_logf_mon("[aud-bt] t=%lu reports 0x39 +%lu (exp 46.875/s) 0x36 +%lu 0x32 +%lu 0x31 +%lu other +%lu"
                  " | 0x39 packetCounter step != 2: +%lu | seq nibble repeats +%lu, gaps +%lu (bt.cpp's own writes"
                  " also advance it) | 0x39 interval max %lu us (exp 21333), over 32 ms +%lu\r\n",
                  (unsigned long) now_ms, (unsigned long) d39, (unsigned long) d36, (unsigned long) (s.id32 - l.id32),
                  (unsigned long) (s.id31 - l.id31), (unsigned long) (s.id_other - l.id_other),
                  (unsigned long) (s.pc_bad - l.pc_bad), (unsigned long) (s.seq_repeat - l.seq_repeat),
                  (unsigned long) (s.seq_gap - l.seq_gap), (unsigned long) s.gap39_max_us,
                  (unsigned long) (s.gap39_over32 - l.gap39_over32));

    // CPU per task over the same interval.
    static CpuNow snap[kSlots];
    static void *tcbs[kSlots];
    static char names[kSlots][configMAX_TASK_NAME_LEN];
    uint32_t switches, slots_full;
    locked([&] {
        for (int i = 0; i < kSlots; i++) {
            tcbs[i] = g_slots[i].tcb;
            memcpy(names[i], g_slots[i].name, sizeof(names[i]));
            snap[i] = slot_now_locked(&g_slots[i]);
        }
        switches = g_switches;
        slots_full = g_slots_full;
    });
    static char buf[900];
    uint64_t sum_cyc = 0;
    int n = snprintf(buf, sizeof(buf), "[cpu] t=%lu in %u ms, %lu context switches; per task: %% of the time, IPC,"
                     " I$ / D$-read misses per 1000 instr:", (unsigned long) now_ms, el_ms,
                     (unsigned long) (switches - g_cpu_last_switches));
    for (int i = 0; i < kSlots && n > 0 && n < static_cast<int>(sizeof(buf)) - 96; i++) {
        if (tcbs[i] == nullptr) continue;
        CpuLast &cl = g_cpu_last[i];
        if (cl.tcb != tcbs[i]) {
            cl = CpuLast{};
            cl.tcb = tcbs[i];
        }
        uint64_t d[C_N];
        for (int k = 0; k < C_N; k++) {
            d[k] = snap[i].c[k] - cl.c[k];
            cl.c[k] = snap[i].c[k];
        }
        sum_cyc += d[C_CYC];
        if (el_us == 0 || d[C_US] == 0) continue;
        const unsigned pm = static_cast<unsigned>(d[C_US] * 1000u / el_us);
        char tipc[16], tim[40], tdm[40];
        n += snprintf(buf + n, sizeof(buf) - n, " %s %u.%u%% ipc %s i$ %s d$ %s;", names[i], pm / 10, pm % 10,
                      ratio2(tipc, sizeof(tipc), d[C_INS], d[C_CYC]), per_kinstr(tim, sizeof(tim), d[C_IM], d[C_IA], d[C_INS]),
                      per_kinstr(tdm, sizeof(tdm), d[C_DM], d[C_DA], d[C_INS]));
    }
    if (n > 0 && n < static_cast<int>(sizeof(buf)) - 90) {
        // The core's clock as mcycle saw it, summed over the tasks: about 320
        // if mcycle counts every cycle; 0 means it does not count, and then no
        // cycle figure above is valid.
        n += snprintf(buf + n, sizeof(buf) - n, " | mcycle %lu MHz%s",
                      (unsigned long) (el_us ? sum_cyc / el_us : 0),
                      sum_cyc == 0 ? " (NOT COUNTING: cycle/IPC figures could not be measured)" : "");
    }
    if (slots_full != 0 && n > 0 && n < static_cast<int>(sizeof(buf)) - 40) {
        n += snprintf(buf + n, sizeof(buf) - n, " | %lu switches to untracked tasks", (unsigned long) slots_full);
    }
    g_cpu_last_switches = switches;
    diag_logf_mon("%s\r\n", buf);

    print_mic_line(now_ms, el_ms, s, l);

    g_last = s;
}

// Variant V: the configuration descriptor exactly as the host gets it (after
// usb_hid_bl616.cpp's link-time rewrite), every 60 s, 32 bytes a line, so the
// audio part can be compared byte for byte with the Pico build's and a real
// DualSense's. tud_descriptor_configuration_cb here is the wrapped one.
extern "C" void bl616_diag_cfg_dump(uint32_t now_ms) {
    const uint8_t *d = tud_descriptor_configuration_cb(0);
    if (d == nullptr) {
        diag_logf_mon("[usbcfg] t=%lu no configuration descriptor\r\n", (unsigned long) now_ms);
        return;
    }
    const unsigned total = static_cast<unsigned>(d[2] | (d[3] << 8));
    diag_logf_mon("[usbcfg] t=%lu configuration descriptor as served: %u bytes, %u interfaces\r\n",
                  (unsigned long) now_ms, total, static_cast<unsigned>(d[4]));
    for (unsigned off = 0; off < total && off < 1024u; off += 32u) {
        char line[32 * 3 + 1];
        int n = 0;
        for (unsigned i = off; i < off + 32u && i < total; i++) {
            n += snprintf(line + n, sizeof(line) - n, "%02x ", d[i]);
        }
        diag_logf_mon("[usbcfg] %04x: %s\r\n", off, line);
    }
}
