// The ROM's USB serial port, through the Win32 COM API.
#pragma once

#include <string>
#include <vector>

#include "transport.h"

namespace haute {

class SerialPort : public Transport {
public:
    // Opens e.g. "COM4" at 2,000,000 baud, 8N1, no flow control. Throws IoError.
    explicit SerialPort(const std::wstring& name);
    ~SerialPort() override;
    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    void write(std::span<const uint8_t> data) override;
    size_t read(uint8_t* buf, size_t n, uint32_t timeout_ms) override;
    void purge() override;
    void set_dtr(bool on) override;
    void set_rts(bool on) override;
    void sleep_ms(uint32_t ms) override;

private:
    void* h_ = nullptr;
    uint32_t cur_timeout_ = 0xFFFFFFFF;
};

// A serial port of the BL616 boot ROM: USB VID 0x349B, PID 0x6160 (measured on
// this adapter: "USB Serial Device (COM4)", USB\VID_349B&PID_6160).
struct RomPort {
    std::wstring com;           // "COM4"
    std::wstring description;   // Device Manager's friendly name
};
inline constexpr unsigned kRomVid = 0x349B;
inline constexpr unsigned kRomPid = 0x6160;

// Present ports whose USB hardware id carries the ROM's VID and PID. Looks up
// the Ports class through SetupAPI; needs no admin rights.
std::vector<RomPort> find_rom_ports();

// True if a hardware id string names the ROM's VID and PID.
bool hardware_id_matches(const std::wstring& id);

}  // namespace haute
