#pragma once

#include <cstddef>
#include <cstdlib>

extern "C" {
#include "FreeRTOS.h"
#include "queue.h"
}

#include "worker_sched_bl616.h"

namespace port {

// Same shape as the ESP32-S31 backend: a FreeRTOS queue, with the ISR-safe
// variant chosen at runtime because pico_util queues are callable from either
// context, and a scratch slot so a null destination means "discard oldest"
// (FreeRTOS asserts on a null buffer). See esp32s31/port_queue_impl.h.
//
// Variant T, one core: a queue the audio worker reads from (it is the only
// task that calls level() or try_remove() on audio_fifo and mic_fifo from the
// worker; the first such call marks the queue) wakes the worker when something
// is added, and the worker waits for a main-loop pass before each item after
// the first (worker_sched_bl616.h). Queues the worker only writes (the Opus
// and mic PCM queues, read by the main loop) are untouched.
class Queue {
public:
    void init(size_t element_size, size_t count) {
        q_ = xQueueCreate(count, element_size);
        configASSERT(q_ != nullptr);
        scratch_ = malloc(element_size);
        configASSERT(scratch_ != nullptr);
    }

    bool try_add(const void *src) {
        bool ok;
        if (xPortIsInsideInterrupt()) {
            BaseType_t woken = pdFALSE;
            ok = xQueueSendFromISR(q_, src, &woken) == pdTRUE;
            portYIELD_FROM_ISR(woken);
        } else {
            ok = xQueueSend(q_, src, 0) == pdTRUE;
        }
        if (ok && worker_reads_) bl616_worker_work_added();
#if DS5_BL616_DIAG_LOG
        if (ok) {
            ++diag_adds_;
        } else {
            ++diag_add_fails_;
        }
#endif
        return ok;
    }

    bool try_remove(void *dst) {
        void *dest = (dst != nullptr) ? dst : scratch_;
        if (xPortIsInsideInterrupt()) {
            BaseType_t woken = pdFALSE;
            const BaseType_t ok = xQueueReceiveFromISR(q_, dest, &woken);
            portYIELD_FROM_ISR(woken);
            return ok == pdTRUE;
        }
        // A null destination is "drop the oldest" (the worker does that to the
        // mic PCM queue it fills): not work, so no handoff.
        if (dst != nullptr && bl616_on_worker()) {
            worker_reads_ = true;
            // Only an item actually waiting counts as work taken.
            if (uxQueueMessagesWaiting(q_) == 0) return false;
            bl616_worker_before_item();
        }
#if DS5_BL616_DIAG_LOG
        const bool got = xQueueReceive(q_, dest, 0) == pdTRUE;
        if (got && dst == nullptr) ++diag_discards_;
        return got;
#else
        return xQueueReceive(q_, dest, 0) == pdTRUE;
#endif
    }

    size_t level() {
        if (xPortIsInsideInterrupt()) return uxQueueMessagesWaitingFromISR(q_);
        if (!worker_reads_ && bl616_on_worker()) worker_reads_ = true;
        return uxQueueMessagesWaiting(q_);
    }

    bool is_full() { return uxQueueSpacesAvailable(q_) == 0; }
    bool is_empty() { return level() == 0; }

#if DS5_BL616_DIAG_LOG
    // Debug build (variant W): what happened to this queue since boot, for the
    // [w] line. A producer that finds the queue full discards the oldest item
    // (try_remove(nullptr)) and adds the new one: each discard is one item
    // lost. Each counter has one writer task; the monitor only reads.
    uint32_t diag_adds() const { return diag_adds_; }
    uint32_t diag_add_fails() const { return diag_add_fails_; }
    uint32_t diag_discards() const { return diag_discards_; }
#endif

private:
    QueueHandle_t q_ = nullptr;
    void *scratch_ = nullptr;
    volatile bool worker_reads_ = false;
#if DS5_BL616_DIAG_LOG
    volatile uint32_t diag_adds_ = 0;
    volatile uint32_t diag_add_fails_ = 0;
    volatile uint32_t diag_discards_ = 0;
#endif
};

} // namespace port
