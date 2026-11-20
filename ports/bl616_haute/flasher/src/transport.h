// The byte pipe to the ROM: the real serial port (serial_port.cpp) or the
// simulated ROM the tests and --self-test use (simulated_rom.cpp).
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <stdexcept>

namespace haute {

class IoError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

class Transport {
public:
    virtual ~Transport() = default;
    // Throws IoError if the port is gone.
    virtual void write(std::span<const uint8_t> data) = 0;
    // Reads up to n bytes, returning when n have arrived or timeout_ms has
    // passed in total. Returns the number read (fewer on timeout).
    virtual size_t read(uint8_t* buf, size_t n, uint32_t timeout_ms) = 0;
    // Drops anything received and not yet read.
    virtual void purge() = 0;
    virtual void set_dtr(bool on) = 0;
    virtual void set_rts(bool on) = 0;
    virtual void sleep_ms(uint32_t ms) = 0;
};

}  // namespace haute
