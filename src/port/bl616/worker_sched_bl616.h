#pragma once

// BL616 (one core): how the audio worker and the main loop share the CPU.
// Implemented in port_bl616.cpp; called from port_queue_impl.h,
// port_time_impl.h and bt_transport_bl616.cpp. Shared code is not involved.
//
// The worker runs one priority above the main loop, so an Opus encode is not
// time-sliced (variant S). Variant T adds the handoff that keeps it from
// holding the core while it has work:
//
// - Idle, the worker BLOCKS on a semaphore that the producers give when they
//   add to a queue the worker consumes (Queue::try_add), with a 10 ms timeout
//   as a safety net. S polled with a one-tick vTaskDelay instead.
// - Busy, the worker takes ONE item (one pcm block or one mic packet), then,
//   before the next, blocks until the main loop has started two passes since
//   (bt_transport_poll calls bl616_main_pass once a pass), i.e. it has run at
//   least one whole pass. If the main loop makes no pass within 20 ms the
//   worker goes on anyway, so a slow main loop cannot stop the audio either.

#include <cstdint>

extern "C" {

// True on the audio worker task (never in an interrupt).
bool bl616_on_worker(void);

// The worker is about to take an item from a queue it consumes.
void bl616_worker_before_item(void);

// The worker has nothing to do: block until work arrives (or 10 ms).
void bl616_worker_idle_wait(void);

// A producer added to a queue the worker consumes. Task or interrupt.
void bl616_worker_work_added(void);

// Once per main-loop pass, on the main task.
void bl616_main_pass(void);

// Debug build: what the scheduling did, counted since boot; read by the
// monitor (diag_audio.cpp). The *_max fields are exchanged with 0 by the reader.
struct bl616_sched_stats {
    volatile uint32_t main_passes;
    volatile uint32_t main_gap_max_us;    // longest time between two passes
    volatile uint32_t items;              // items the worker took
    volatile uint32_t idle_waits;         // times it blocked with nothing to do
    volatile uint32_t idle_woken_by_work; // ... and was woken by a producer
    volatile uint32_t idle_timeouts;      // ... and woke at the 10 ms timeout
    volatile uint32_t handoff_waits;      // times it blocked between two items
    volatile uint32_t handoff_timeouts;   // ... and went on after 20 ms without two passes
    volatile uint32_t worker_run_max_us;  // longest it ran between two blocks
    volatile uint32_t worker_state;       // 0 not started, 1 idle wait, 2 handoff wait, 3 running
};
struct bl616_sched_stats *bl616_sched_stats_get(void);
}
