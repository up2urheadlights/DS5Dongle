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
// The queues themselves (port::Queue, inline) cannot be wrapped. Variant W: in
// the debug build each queue counts what was added, what could not be added
// and what was discarded from its head (src/port/bl616/port_queue_impl.h), so
// the block counts in the [w] line are counted, not computed.
//
// Variant W, the [w] line, once a second while a stream is open: speaker
// blocks needed / encoded / dropped, and where the core's cycles went, per
// stage, in thousands of cycles per 10.67 ms block (see "the [w] line" below).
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

#include <math.h>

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
#include "queue.h"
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
    if (s == nullptr) {
        if (free_slot == nullptr) {
            ++g_slots_full;
            g_cur = nullptr;
            return;
        }
        // First switch into this task. (Variant W: the name is read here only.
        // Until V every switch read and compared it, to notice a TCB address
        // reused by a new task -- two calls into flash 2,000 times a second --
        // and this firmware creates its tasks once and deletes none.)
        const char *name = pcTaskGetName(static_cast<TaskHandle_t>(tcb));
        s = free_slot;
        s->tcb = tcb;
        strncpy(s->name, name, sizeof(s->name) - 1);
        s->name[sizeof(s->name) - 1] = '\0';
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
constexpr uint32_t kRamBase = 0x62FC0000u, kRamSpan = 0x30000u;      // RAM code (the itcm section; W: 192 KB)
constexpr uint32_t kRomBase = 0x90000000u, kRomSpan = 0x20000u;      // mask ROM (ROM API functions)
constexpr uint32_t kBlockShift = 10;                                 // 1 KB blocks
constexpr uint32_t kFlashBlocks = kFlashSpan >> kBlockShift;
constexpr uint32_t kRamBlocks = kRamSpan >> kBlockShift;
constexpr uint32_t kRomBlocks = kRomSpan >> kBlockShift;
constexpr uint32_t kBlocks = kFlashBlocks + kRamBlocks + kRomBlocks;
enum { P_FLASH, P_RAM, P_ROM, P_OTHER, P_N };
// Variant W: in the "wifi" RAM with the debug build's other large buffers
// (diag_log.c, DIAG_WRAM); one counter is touched per sample.
uint16_t g_prof[kBlocks] __attribute__((section(".wifi_ram.ds5_prof")));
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
    static char buf[1000] __attribute__((section(".wifi_ram.ds5_prof")));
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

// ------------------------------------------ variant W: cycles per stage
//
// A stage's cost is the cycles its task ran between the two marks: the task's
// own count (the per-task mcycle totals the context-switch hooks keep), so
// time another task took the core in between is not in it. Interrupt handlers
// run on the interrupted task's time and so are.

namespace {
struct Stage {
    uint64_t cyc;
    uint32_t n;
};
Stage g_stage[DIAG_STAGE_COUNT];
volatile uint32_t g_in_audio_loop; // main task: inside audio_loop() (audio_pump_bl616.cpp)

inline uint32_t rd_mcycle() {
    uint32_t v;
    __asm__ volatile("csrr %0, mcycle" : "=r"(v));
    return v;
}
} // namespace

// The calling task's own cycles so far (low 32 bits: only differences are used).
extern "C" uint32_t diag_stage_begin(void) {
    const uintptr_t f = bflb_irq_save();
    uint32_t v = 0;
    if (g_cur != nullptr) v = static_cast<uint32_t>(g_cur->c[C_CYC]) + (rd_mcycle() - g_in[C_CYC]);
    bflb_irq_restore(f);
    return v;
}

extern "C" void diag_stage_end(uint32_t stage, uint32_t begin) {
    const uint32_t d = diag_stage_begin() - begin;
    if (stage >= DIAG_STAGE_COUNT) return;
    const uintptr_t f = bflb_irq_save();
    g_stage[stage].cyc += d;
    ++g_stage[stage].n;
    bflb_irq_restore(f);
}

extern "C" void diag_stage_audio_loop(int inside) { g_in_audio_loop = inside ? 1u : 0u; }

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
    const uint32_t c0 = diag_stage_begin();
    const uint16_t got = __real_tud_audio_n_read(func_id, buffer, bufsize);
    diag_stage_end(DIAG_STAGE_USB_READ, c0);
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
    const uint32_t c0 = diag_stage_begin();
    const int n = __real__Z24speaker_resample_processR16SpeakerResamplerPf(r, out);
    diag_stage_end(DIAG_STAGE_RESAMPLE, c0);
    const uint32_t dt = now_us32() - t0;
    locked([&] { g_st.rs_wall.add(dt); });
    return n;
}

extern "C" opus_int32 __real_opus_encode_float(OpusEncoder *st, const float *pcm, int frame_size,
                                               unsigned char *data, opus_int32 max_data_bytes);
extern "C" opus_int32 __wrap_opus_encode_float(OpusEncoder *st, const float *pcm, int frame_size,
                                               unsigned char *data, opus_int32 max_data_bytes) {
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
            g_stage[DIAG_STAGE_ENCODE].cyc += c1.c[C_CYC] - c0.c[C_CYC];
            ++g_stage[DIAG_STAGE_ENCODE].n;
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
    // Reports sent from inside audio_loop() are the audio ones (0x39/0x36/
    // 0x32); the rest are the host's output reports (main.cpp).
    const uint32_t stage = g_in_audio_loop ? DIAG_STAGE_BT_SEND_AUDIO : DIAG_STAGE_BT_SEND_OTHER;
    const uint32_t c0 = diag_stage_begin();
    __real__Z8bt_writePKht(data, len);
    diag_stage_end(stage, c0);
}


// ------------------------------------------------------------ the report

namespace {
struct CpuLast {
    void *tcb;
    uint64_t c[C_N];
};
CpuLast g_cpu_last[kSlots] __attribute__((section(".wifi_ram.ds5_prof"))); // monitor task only
uint32_t g_cpu_last_switches;
uint32_t g_rep_last_us;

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

// Variant W: functions whose placement the [w-ram] line reads back. Only their
// addresses are taken, so each is declared as a byte array under the function's
// link name: no prototype to agree with, and nothing can call through it.
extern "C" {
extern const char w_trap_handler[] __asm__("freertos_risc_v_trap_handler"); // FreeRTOS portASM.S
extern const char w_switch_context[] __asm__("vTaskSwitchContext");         // tasks.c
extern const char w_queue_receive[] __asm__("xQueueReceive");               // queue.c
extern const char w_interrupt_entry[] __asm__("interrupt_entry");           // the SDK's interrupt dispatch
extern const char w_dcd_int_handler[] __asm__("dcd_int_handler");           // dcd_bl616.c
extern const char w_tud_task_ext[] __asm__("tud_task_ext");                 // TinyUSB usbd.c
extern const char w_fifo_read[] __asm__("tu_fifo_read_n_access_mode");      // TinyUSB tusb_fifo.c
extern const char w_memcpy[] __asm__("__wrap_memcpy");                      // src/ram_mem.c under --wrap
extern const char w_memset[] __asm__("__wrap_memset");
extern const char w_ke_malloc[] __asm__("btble_ke_malloc");                 // controller kernel (copied library)
extern const char w_ke_msg_send[] __asm__("btble_ke_msg_send");
extern const char w_l2cap_send[] __asm__("l2cap_send");                     // BTstack
extern const char w_hci_send_acl[] __asm__("hci_send_acl_packet_buffer");
extern const char w_cosf[] __asm__("cosf");                                 // libm (copied members)
extern const char w_floorf[] __asm__("floorf");
extern const char w_haptics_out[] __asm__("__wrap__ZN13WDL_Resampler11ResampleOutEPfiii");
extern const char w_audio_loop[] __asm__("_Z10audio_loopv");                // src/audio.cpp
int bl616_haptics_decimator_state(void);                                    // haptics_decimate_bl616.cpp
}

namespace {
// "RAM", "flash" or "?": which memory an address is in, as linked.
const char *where(const void *p) {
    const uintptr_t a = reinterpret_cast<uintptr_t>(p);
    if (a >= reinterpret_cast<uintptr_t>(__itcm_start__) && a < reinterpret_cast<uintptr_t>(__itcm_end__)) return "RAM";
    if (a >= 0xA0000000u && a < 0xA0400000u) return "flash";
    return "?";
}

// Once per stream: what variants S, U and W placed in RAM, read back from the
// running image and the scheduler rather than restated from the source.
void print_placement_lines(uint32_t now_ms) {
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
    diag_logf_mon("[w-ram] t=%lu variant W, RAM expected for all: trap handler %s, vTaskSwitchContext %s,"
                  " xQueueReceive %s, interrupt_entry %s, dcd_int_handler %s, tud_task_ext %s, tu_fifo read %s,"
                  " memcpy %s, memset %s, btble_ke_malloc %s, btble_ke_msg_send %s, l2cap_send %s,"
                  " hci_send_acl_packet_buffer %s, cosf %s, floorf %s, haptics decimator %s, audio_loop %s"
                  " | RAM code section %lu B\r\n",
                  (unsigned long) now_ms, where(w_trap_handler), where(w_switch_context), where(w_queue_receive),
                  where(w_interrupt_entry), where(w_dcd_int_handler), where(w_tud_task_ext), where(w_fifo_read),
                  where(w_memcpy), where(w_memset), where(w_ke_malloc), where(w_ke_msg_send), where(w_l2cap_send),
                  where(w_hci_send_acl), where(w_cosf), where(w_floorf), where(w_haptics_out), where(w_audio_loop),
                  (unsigned long) (__itcm_end__ - __itcm_start__));
}

// ------------------------------------------------------- the [w] line
//
// Once a second while a stream is open. Three parts.
//
// Blocks, counted by the queues themselves: "need" is every 512-frame block
// audio_loop() handed to the pcm queue (93.75 a second at 48 kHz), "enc" the
// blocks Opus encoded, "drop" the blocks that never reached the encoder
// (discarded from the head of a full pcm queue, or not accepted by it).
// need - enc - drop is what is still queued or being encoded. opus_lost: an
// encoded block the 2-deep Opus queue had no room for.
//
// Cycles per block: each figure is the cycles spent in that stage during the
// interval, divided by the blocks the interval is worth at 93.75 a second
// (thousands of cycles). The stages are the whole core, so they sum to the
// budget: mcycle's rate times 10.67 ms.
//   main  usb_read    tud_audio_read()
//         hap_pcm     the rest of audio_loop(): haptics, float conversion, the
//                     pcm block copy and queue, building the audio report
//         bt_audio    bt_write() of the audio reports
//         bt_other    bt_write() of the host's output reports
//         other       the rest of the main loop: USB and Bluetooth stacks,
//                     input reports, and the passes with nothing to do
//   wrk   resample, encode, other (queue receive and send, block copies)
//   btc   the Bluetooth controller's task (with the interrupts that hit it)
//   rest  every other task (monitor, timer service, idle)
//   sched between tasks: the context switch and its two trace hooks
// "main other" is where spare time shows up: the main loop polls, so it uses
// whatever is left. Slack is read from main_passes (thousands a second when it
// has time to spare, a few hundred when it does not) and from gap_max_us.
//
// hap_dec: what the haptics wrapper last did (haptics_decimate_bl616.cpp):
// 1 = the whole-number decimator answered, 2 = it passed the call on to WDL,
// 0 = not called yet.
//
// What measuring costs: "sampler" is the timer 0 handler (1003 runs a second),
// its cycles are inside whichever task it interrupted; "sched" above includes
// the trace hooks. Neither exists in the production image.
struct WLast {
    uint64_t stage[DIAG_STAGE_COUNT];
    uint32_t q_pcm_add, q_pcm_fail, q_pcm_disc, q_opus_add, q_opus_fail, q_hap_disc, q_hap_fail;
    uint32_t enc_n, id39, ff_over_bytes, sampler_cyc, sampler_runs, mcycle;
    uint32_t passes, handoff_waits, handoff_timeouts, idle_timeouts;
    bool have;
};
WLast g_w_last;

void print_w_line(uint32_t now_ms, uint32_t el_us, const Stats &s, uint64_t cyc_main, uint64_t cyc_worker,
                  uint64_t cyc_btc, uint64_t cyc_rest) {
    WLast n{};
    locked([&] {
        for (uint32_t i = 0; i < DIAG_STAGE_COUNT; i++) n.stage[i] = g_stage[i].cyc;
    });
    n.q_pcm_add = audio_fifo.diag_adds();
    n.q_pcm_fail = audio_fifo.diag_add_fails();
    n.q_pcm_disc = audio_fifo.diag_discards();
    n.q_opus_add = audio_spk_fifo.diag_adds();
    n.q_opus_fail = audio_spk_fifo.diag_add_fails();
    n.q_hap_disc = haptics_fifo.diag_discards();
    n.q_hap_fail = haptics_fifo.diag_add_fails();
    n.enc_n = s.enc_wall.n - s.enc_fail;
    n.id39 = s.id39;
    n.ff_over_bytes = s.ff_out_over_bytes;
    n.sampler_cyc = diag_cnt.sampler_cycles;
    n.sampler_runs = diag_cnt.sampler_runs;
    n.mcycle = rd_mcycle();
    bl616_sched_stats *g = bl616_sched_stats_get();
    uint32_t gap_max = 0;
    locked([&] {
        n.passes = g->main_passes;
        n.handoff_waits = g->handoff_waits;
        n.handoff_timeouts = g->handoff_timeouts;
        n.idle_timeouts = g->idle_timeouts;
        gap_max = g->main_gap_max_us;
        g->main_gap_max_us = 0;
        g->worker_run_max_us = 0;
    });
    n.have = true;
    const WLast l = g_w_last;
    g_w_last = n;
    if (!l.have || el_us == 0 || el_us > 2000000u) return; // the first line of a stream has no interval

    // Blocks this interval is worth: 93.75 a second, in thousandths.
    const uint64_t blocks_m = static_cast<uint64_t>(el_us) * 9375u / 100000u; // blocks x 1000
    auto per_block = [&](uint64_t cycles) -> unsigned long {
        return blocks_m ? static_cast<unsigned long>(cycles / blocks_m) : 0ul; // (cyc * 1000 / blocks_m) / 1000
    };
    uint64_t st[DIAG_STAGE_COUNT];
    for (uint32_t i = 0; i < DIAG_STAGE_COUNT; i++) st[i] = n.stage[i] - l.stage[i];
    const uint64_t loop = st[DIAG_STAGE_AUDIO_LOOP];
    const uint64_t in_loop = st[DIAG_STAGE_USB_READ] + st[DIAG_STAGE_BT_SEND_AUDIO];
    const uint64_t hap_pcm = loop > in_loop ? loop - in_loop : 0;
    const uint64_t main_known = loop + st[DIAG_STAGE_BT_SEND_OTHER];
    const uint64_t main_other = cyc_main > main_known ? cyc_main - main_known : 0;
    const uint64_t wrk_known = st[DIAG_STAGE_RESAMPLE] + st[DIAG_STAGE_ENCODE];
    const uint64_t wrk_other = cyc_worker > wrk_known ? cyc_worker - wrk_known : 0;
    const uint64_t elapsed = static_cast<uint32_t>(n.mcycle - l.mcycle);
    const uint64_t tasks = cyc_main + cyc_worker + cyc_btc + cyc_rest;
    const uint64_t sched = elapsed > tasks ? elapsed - tasks : 0;

    const uint32_t need = (n.q_pcm_add - l.q_pcm_add) + (n.q_pcm_fail - l.q_pcm_fail);
    const uint32_t drop = (n.q_pcm_disc - l.q_pcm_disc) + (n.q_pcm_fail - l.q_pcm_fail);
    diag_logf_mon("[w] t=%lu ms=%lu need=%lu enc=%lu drop=%lu opus_lost=%lu hap_drop=%lu rep39=%lu usb_over_B=%lu"
                  " | kcyc/block main: usb_read=%lu hap_pcm=%lu bt_audio=%lu bt_other=%lu other=%lu"
                  " | wrk: resample=%lu encode=%lu other=%lu | btc=%lu rest=%lu sched=%lu | sum=%lu budget=%lu"
                  " | main_passes=%lu gap_max_us=%lu wrk_waits=%lu wait_timeouts=%lu | mhz=%lu hap_dec=%d"
                  " | measuring: sampler=%lu kcyc/block in %lu runs\r\n",
                  (unsigned long) now_ms, (unsigned long) ((el_us + 500u) / 1000u), (unsigned long) need,
                  (unsigned long) (n.enc_n - l.enc_n), (unsigned long) drop,
                  (unsigned long) (n.q_opus_fail - l.q_opus_fail),
                  (unsigned long) ((n.q_hap_disc - l.q_hap_disc) + (n.q_hap_fail - l.q_hap_fail)),
                  (unsigned long) (n.id39 - l.id39), (unsigned long) (n.ff_over_bytes - l.ff_over_bytes),
                  per_block(st[DIAG_STAGE_USB_READ]), per_block(hap_pcm), per_block(st[DIAG_STAGE_BT_SEND_AUDIO]),
                  per_block(st[DIAG_STAGE_BT_SEND_OTHER]), per_block(main_other), per_block(st[DIAG_STAGE_RESAMPLE]),
                  per_block(st[DIAG_STAGE_ENCODE]), per_block(wrk_other), per_block(cyc_btc), per_block(cyc_rest),
                  per_block(sched), per_block(tasks + sched), per_block(elapsed),
                  (unsigned long) (n.passes - l.passes), (unsigned long) gap_max,
                  (unsigned long) (n.handoff_waits - l.handoff_waits),
                  (unsigned long) ((n.handoff_timeouts - l.handoff_timeouts) + (n.idle_timeouts - l.idle_timeouts)),
                  (unsigned long) (elapsed / el_us), bl616_haptics_decimator_state(),
                  per_block(static_cast<uint32_t>(n.sampler_cyc - l.sampler_cyc)),
                  (unsigned long) (n.sampler_runs - l.sampler_runs));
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
    if (g_rep_last_us == 0 || el_us > 2000000u) print_placement_lines(now_ms); // a stream (re)opened
    g_rep_last_us = now_us;
    const unsigned el_ms = (el_us + 500) / 1000;

    // Expected per second (src/audio.cpp, 48 kHz x 4 ch x 16 bit in): pcm
    // blocks of 512 frames 93.75; resample 93.75 (480 frames out each); Opus
    // encodes 93.75 of 200 B; 0x39 reports 46.875 (2 haptics + 2 Opus frames).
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
                  " I$ miss %s, D$ read miss %s | usb fifo before read %lu..%lu B, audio_loop max %lu/pass,"
                  " 0x39 interval max %lu us (exp 21333)\r\n",
                  (unsigned long) now_ms, (unsigned long) (s.rs_wall.n - l.rs_wall.n), (unsigned long) min_or_0(s.rs_wall),
                  (unsigned long) avg(s.rs_wall, l.rs_wall), (unsigned long) s.rs_wall.max, (unsigned long) n_enc,
                  (unsigned long) (s.enc_fail - l.enc_fail), (unsigned long) s.enc_len_min,
                  (unsigned long) s.enc_len_max, (unsigned long) min_or_0(s.enc_wall),
                  (unsigned long) avg(s.enc_wall, l.enc_wall), (unsigned long) s.enc_wall.max,
                  (unsigned long) min_or_0(s.enc_cpu), (unsigned long) avg(s.enc_cpu, l.enc_cpu),
                  (unsigned long) s.enc_cpu.max, enc_share_pm / 10, enc_share_pm % 10,
                  (unsigned long) (n_cpu ? e[C_CYC] / n_cpu / 1000u : 0), (unsigned long) (n_cpu ? e[C_INS] / n_cpu / 1000u : 0),
                  ratio2(ipc, sizeof(ipc), e[C_INS], e[C_CYC]), per_kinstr(im, sizeof(im), e[C_IM], e[C_IA], e[C_INS]),
                  per_kinstr(dm, sizeof(dm), e[C_DM], e[C_DA], e[C_INS]), (unsigned long) (s.lvl_seen ? s.lvl_min : 0),
                  (unsigned long) (s.lvl_seen ? s.lvl_max : 0), (unsigned long) s.pump_max,
                  (unsigned long) s.gap39_max_us);

    // CPU per task over the same interval.
    static CpuNow snap[kSlots] __attribute__((section(".wifi_ram.ds5_prof")));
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
    static char buf[900] __attribute__((section(".wifi_ram.ds5_prof")));
    uint64_t sum_cyc = 0, cyc_main = 0, cyc_worker = 0, cyc_btc = 0, cyc_rest = 0;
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
        if (strncmp(names[i], "ds5_main", sizeof(names[i])) == 0) {
            cyc_main += d[C_CYC];
        } else if (strncmp(names[i], "audio_worker", sizeof(names[i])) == 0) {
            cyc_worker += d[C_CYC];
        } else if (strncmp(names[i], "btblecontroller", sizeof(names[i])) == 0) {
            cyc_btc += d[C_CYC];
        } else {
            cyc_rest += d[C_CYC];
        }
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

    print_w_line(now_ms, el_us, s, cyc_main, cyc_worker, cyc_btc, cyc_rest);

    g_last = s;
}
