#pragma once

#include <cstdint>

extern "C" {
#include "bflb_mtimer.h"
#include "FreeRTOS.h"
#include "task.h"
}

namespace port {

inline uint64_t now_us() { return bflb_mtimer_get_time_us(); }
inline uint32_t now_us32() { return static_cast<uint32_t>(bflb_mtimer_get_time_us()); }
inline uint32_t now_ms() { return static_cast<uint32_t>(bflb_mtimer_get_time_us() / 1000); }

inline void delay_ms(uint32_t ms) {
    // Before the scheduler runs (or with it suspended) a task delay is not
    // available; busy-wait then, as the Pico build always does.
    if (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) {
        bflb_mtimer_delay_ms(ms);
        return;
    }
    const uint32_t tick_ms = portTICK_PERIOD_MS;
    if (ms >= tick_ms) {
        vTaskDelay(ms / tick_ms);
        ms %= tick_ms;
    }
    if (ms) bflb_mtimer_delay_us(ms * 1000);
}

// The audio worker's task (port_bl616.cpp launch_worker), null until it starts.
extern "C" TaskHandle_t g_ds5_worker_task;

// Single core. The audio worker runs one priority above the main loop
// (variant S), and its only wait is the 10 us idle wait in core1_entry()
// (src/audio.cpp) when neither queue has work. A spin there, or a yield, would
// never hand the core down to the main loop, so on the worker the wait blocks
// until the next 1 ms tick instead. A pcm block arrives every 10.67 ms and a
// mic packet every 10 ms, so a tick of latency is free.
// Anywhere else, spin, then yield so an equal-priority task gets the core.
inline void delay_us(uint32_t us) {
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        if (g_ds5_worker_task != nullptr && xTaskGetCurrentTaskHandle() == g_ds5_worker_task) {
            vTaskDelay(1);
            return;
        }
        bflb_mtimer_delay_us(us);
        taskYIELD();
        return;
    }
    bflb_mtimer_delay_us(us);
}

inline void spin_hint() { __asm__ __volatile__("nop"); }

} // namespace port
