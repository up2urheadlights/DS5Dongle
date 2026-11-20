// One ISP session with the BL616 boot ROM, command by command.
#pragma once

#include <cstdint>
#include <functional>
#include <span>
#include <string>
#include <vector>

#include "isp_protocol.h"
#include "transport.h"

namespace haute {

class IspError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

using Progress = std::function<void(uint64_t done, uint64_t total)>;

class RomClient {
public:
    // Payload sizes bflb-mcu-tool uses with this ROM (tx_size 2056 = 8 bytes of
    // frame and address + 2048 of data).
    static constexpr uint32_t kChunk = 2048;

    explicit RomClient(Transport& t) : t_(t) {}

    // The handshake BLFlashCommand performs (measured to work on this adapter):
    // the modem-line sequence, a buffer clean, 6 ms worth of 0x55 at 2 Mbaud
    // (1200 bytes), and an "OK" back. Returns false if no OK came.
    bool handshake();
    // True if the ROM already answers commands (a session left open).
    bool already_in_command_mode();

    BootInfo get_boot_info();
    // Sets the ROM's idle timeout to 10 s, as bflb-mcu-tool does after its
    // handshake. Returns false if the ROM refused (not fatal).
    bool set_isp_timeout(const BootInfo& info);
    void flash_set_para(uint32_t word, std::span<const uint8_t> para);
    // Returns the 4 reply bytes: manufacturer, type, capacity, validity.
    std::vector<uint8_t> read_jedec_id();

    // Erase and write are refused outside [begin, end). The window starts
    // empty, so nothing can be erased or written until a caller opens one.
    void set_write_window(uint32_t begin, uint32_t end);
    void erase(uint32_t start, uint32_t end_inclusive);
    void write(uint32_t addr, std::span<const uint8_t> data, const Progress& progress = {});
    void write_check();
    std::vector<uint8_t> read(uint32_t addr, uint32_t len, const Progress& progress = {});

    uint64_t retries() const { return retries_; }

private:
    void send(uint8_t cmd, std::span<const uint8_t> payload);
    // Reads the 2-byte status. Pending ("PD") replies are waited through for
    // up to pending_ms. Throws IspError on FL, garbage or timeout.
    void expect_ok(uint32_t timeout_ms, uint32_t pending_ms = 0);
    std::vector<uint8_t> expect_data(uint32_t timeout_ms);
    // Runs one command with up to 3 retries; the ROM's replies are drained
    // between attempts.
    void command_ack(uint8_t cmd, std::span<const uint8_t> payload, uint32_t timeout_ms,
                     uint32_t pending_ms = 0);
    std::vector<uint8_t> command_data(uint8_t cmd, std::span<const uint8_t> payload,
                                      uint32_t timeout_ms, size_t expect_len);
    void check_window(uint32_t start, uint64_t end_exclusive) const;
    void resync();

    Transport& t_;
    uint32_t win_begin_ = 0, win_end_ = 0;
    uint64_t retries_ = 0;
};

}  // namespace haute
