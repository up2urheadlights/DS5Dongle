// An in-memory stand-in for the BL616 boot ROM on this adapter, for the unit
// tests and --self-test. It speaks the same framing, answers boot info with
// the bytes the real adapter returned, erases whole 4 KB sectors, programs
// flash the way NOR does (bits only go 1 -> 0), and can inject the faults seen
// or feared on hardware: a failed handshake, a corrupted read, a lost reply.
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <vector>

#include "transport.h"

namespace haute {

struct SimOptions {
    int fail_handshakes = 0;      // ignore this many handshakes first
    int corrupt_read_at = -1;     // flip a bit in the Nth flash read reply (0-based)
    int drop_reply_at = -1;       // send no reply to the Nth command (0-based)
    bool secure_boot = false;     // report signature checking in boot info
    uint8_t capacity_id = 0x16;   // JEDEC capacity byte (0x16 = 4 MB)
};

class SimulatedRom : public Transport {
public:
    explicit SimulatedRom(std::vector<uint8_t> flash, SimOptions opt = {});

    void write(std::span<const uint8_t> data) override;
    size_t read(uint8_t* buf, size_t n, uint32_t timeout_ms) override;
    void purge() override { out_.clear(); }
    void set_dtr(bool) override {}
    void set_rts(bool) override {}
    void sleep_ms(uint32_t) override {}

    const std::vector<uint8_t>& flash() const { return flash_; }
    uint32_t count(uint8_t cmd) const { return counts_[cmd]; }
    // Lowest and highest+1 address any erase or write changed; equal if none.
    uint32_t touched_begin() const { return touched_begin_; }
    uint32_t touched_end() const { return touched_end_; }
    uint32_t unknown_commands() const { return unknown_; }
    uint32_t bad_checksums() const { return bad_checksums_; }

private:
    void process();
    void reply_ok() { out_.push_back('O'); out_.push_back('K'); }
    void reply_fail(uint16_t code);
    void reply_data(const std::vector<uint8_t>& d);
    void touch(uint32_t begin, uint32_t end);

    std::vector<uint8_t> flash_;
    SimOptions opt_;
    bool handshaken_ = false;
    std::vector<uint8_t> in_;
    std::deque<uint8_t> out_;
    std::array<uint32_t, 256> counts_{};
    int commands_ = 0;
    int reads_ = 0;
    uint32_t touched_begin_ = 0, touched_end_ = 0;
    uint32_t unknown_ = 0, bad_checksums_ = 0;
};

}  // namespace haute
