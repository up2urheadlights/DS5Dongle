// Application entry for the BL616 Haute target, called from main_bl616.c.
//
// The shared firmware keeps a conventional int main() (src/main.cpp) that runs
// the USB/BT service loop and never returns. The SDK's startup calls main()
// before any scheduler exists, while the Bluetooth controller library needs
// FreeRTOS running, so the SDK's main() lands here: bring the board up, run the
// C++ constructors, start FreeRTOS, and give the shared main() a task of its
// own. The build renames the shared one to ds5_shared_main (CMakeLists.txt)
// rather than touching it.

#include <cstdio>

extern "C" {
#include "board.h"
#include "FreeRTOS.h"
#include "task.h"
#include "rfparam_adapter.h"
}

#if DS5_BL616_DIAG_LOG
#include "diag_log.h"
#include "port/port.h"
#include "tusb.h"
#endif

extern int ds5_shared_main();
extern "C" void bl616_dcd_start(void); // src/port/bl616/dcd_bl616.c

// The SDK links with -nostartfiles, so crtbegin's __dso_handle (the key
// __cxa_atexit files static destructors under) is absent. Destructors never
// run on this firmware; the symbol only has to exist.
extern "C" {
void *__dso_handle = &__dso_handle;
}

// The main loop's priority. The audio worker runs one above it (variant S,
// port_bl616.cpp launch_worker), blocks when it has no work, and waits for a
// main-loop pass between items (variant T, worker_sched_bl616.h); the Bluetooth
// controller (configMAX_PRIORITIES - 1), the timer service and the debug
// heartbeat task run above both and preempt.
extern "C" const UBaseType_t g_ds5_main_task_priority = 4;

namespace {
constexpr uint32_t kMainStackWords = 4096; // 16 KB: BTstack callbacks run on it
StackType_t g_main_stack[kMainStackWords];
StaticTask_t g_main_tcb;

void main_task(void *) {
    ds5_shared_main();
    vTaskDelete(nullptr); // not expected to return
}

// The SDK's startup (start.S: SystemInit, start_load, main) copies .data and
// clears .bss but never runs the C++ constructors the linker script collects
// in .preinit_array/.init_array. The shared firmware has non-trivial globals
// (the WDL resampler, std containers, the iostream objects), so run them here,
// after board_init() has set up the heap some of them allocate from.
extern "C" {
extern void (*__preinit_array_start[])(void);
extern void (*__preinit_array_end[])(void);
extern void (*__init_array_start[])(void);
extern void (*__init_array_end[])(void);
}

void run_constructors() {
    for (auto *f = __preinit_array_start; f != __preinit_array_end; ++f) (*f)();
    for (auto *f = __init_array_start; f != __init_array_end; ++f) (*f)();
}
} // namespace

// Called from the Bluetooth transport, on the main task, once BTstack is up:
// the point at which this board's USB controller can be started (it lost the
// port when started before Bluetooth init).
extern "C" void ds5_bl616_bt_ready(void) {
    bl616_dcd_start();
}

#if DS5_BL616_DIAG_LOG
// Variant P: the audio pipeline's state in one line, for the monitor task's
// [aud] lines (diag_log.c). Read only, from the monitor task, while the main
// loop and the audio worker run: each value is a snapshot, not a consistent set.
extern port::Queue audio_fifo, audio_spk_fifo, haptics_fifo, mic_fifo, mic_decode_fifo; // audio.cpp
extern port::Queue send_fifo;                                                          // bt.cpp
extern bool spk_active;                                                                // main.cpp
bool audio_mic_active();                                                               // audio.cpp

extern "C" void bl616_diag_audio_state(char *buf, uint32_t cap) {
    static TaskHandle_t worker = nullptr, main_task = nullptr;
    if (worker == nullptr) worker = xTaskGetHandle("audio_worker");
    if (main_task == nullptr) main_task = xTaskGetHandle("ds5_main");
    tu_fifo_t *out_ff = tud_audio_get_ep_out_ff();
    tu_fifo_t *in_ff = tud_audio_get_ep_in_ff();
    static const char *const states[] = {"running", "ready", "blocked", "suspended", "deleted", "invalid"};
    const eTaskState ws = worker != nullptr ? eTaskGetState(worker) : eInvalid;
    snprintf(buf, cap,
             "spk_active=%d mic_active=%d | usb speaker fifo %u B, mic fifo %u B | queues pcm %u/2 opus %u/2"
             " haptics %u/2 mic %u/8 mic_pcm %u/8 bt_send %u/10 | worker %s, stack never-used %lu B"
             " | main stack never-used %lu B",
             spk_active ? 1 : 0, audio_mic_active() ? 1 : 0,
             out_ff != nullptr ? (unsigned) tu_fifo_count(out_ff) : 0u,
             in_ff != nullptr ? (unsigned) tu_fifo_count(in_ff) : 0u, (unsigned) audio_fifo.level(),
             (unsigned) audio_spk_fifo.level(), (unsigned) haptics_fifo.level(), (unsigned) mic_fifo.level(),
             (unsigned) mic_decode_fifo.level(), (unsigned) send_fifo.level(),
             worker != nullptr ? states[ws <= eDeleted ? ws : 5] : "not found",
             worker != nullptr ? (unsigned long) uxTaskGetStackHighWaterMark(worker) * sizeof(StackType_t) : 0ul,
             main_task != nullptr ? (unsigned long) uxTaskGetStackHighWaterMark(main_task) * sizeof(StackType_t) : 0ul);
}

// Debug build: the hooks write to the log that survives a reset (diag_log.c).
// A malloc failure still returns NULL to the caller, as in production; a stack
// overflow or an assert stops with interrupts masked until the watchdog (or,
// before the main loop has armed it, a software reset) restarts the chip.
extern "C" void vApplicationMallocFailedHook(void) {
    printf("[BL616] malloc failed\r\n");
    TaskHandle_t t = xTaskGetCurrentTaskHandle();
    diag_logf("[diag] malloc failed in task %s\r\n",
              xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED || t == nullptr ? "(none)" : pcTaskGetName(t));
}

extern "C" void vApplicationStackOverflowHook(TaskHandle_t, char *name) {
    diag_fatal(DIAG_RESET_STACK, "stack overflow in task %s\r\n", name);
}

// Replaces the SDK's weak vAssertCalled (abort()). configASSERT has already
// printed the file, function, line and expression (FreeRTOSConfig.h); those
// lines reach the log through the console copy.
extern "C" void vAssertCalled(void) {
    diag_fatal(DIAG_RESET_ASSERT, "FreeRTOS assert (location in the lines above)\r\n");
}
#else
extern "C" void vApplicationMallocFailedHook(void) {
    printf("[BL616] malloc failed\r\n");
}

extern "C" void vApplicationStackOverflowHook(TaskHandle_t, char *name) {
    printf("[BL616] stack overflow in task %s\r\n", name);
    while (true) {
    }
}
#endif

extern "C" int ds5_bl616_entry(void) {
    board_init();
    printf("\r\n[BL616] DS5Dongle for Haute Adapter 4DS, build " DS5_FIRMWARE_VERSION "\r\n");
    run_constructors();

#if DS5_BL616_DIAG_LOG
    // The monitor (heartbeat, counters, main-loop stall check) runs at the
    // Bluetooth controller's priority so it time-slices with it rather than
    // starving if that task spins.
    diag_log_start_heartbeat(configMAX_PRIORITIES - 1);
#endif

    // RF calibration, before the scheduler and before the controller starts,
    // as Bouffalo's own Bluetooth bring-up orders it.
    const int rf_rc = rfparam_init(0, nullptr, 0);
    printf("[BL616] rfparam_init rc=%d\r\n", rf_rc);
    if (rf_rc != 0) {
        // Without RF calibration the radio is unusable. Start nothing else, but
        // keep the scheduler (and in a debug build the log port) running so the
        // failure can be read.
        printf("[BL616] RF init failed; Bluetooth not started\r\n");
    } else {
        xTaskCreateStatic(main_task, "ds5_main", kMainStackWords, nullptr,
                          g_ds5_main_task_priority, g_main_stack, &g_main_tcb);
    }

    vTaskStartScheduler();
    while (true) {
    }
}
