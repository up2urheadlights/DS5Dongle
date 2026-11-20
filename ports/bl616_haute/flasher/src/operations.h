// The flasher's jobs, built on RomClient, with no console code so the tests
// and --self-test run them against the simulated ROM.
#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "image.h"
#include "rom_client.h"

namespace haute {

class Reporter {
public:
    virtual ~Reporter() = default;
    virtual void line(const std::string& text) = 0;
    virtual void progress(const char* label, uint64_t done, uint64_t total) = 0;
};

// No handshake: worth asking the user to replug and trying again.
class HandshakeError : public IspError {
public:
    using IspError::IspError;
};
// The adapter is not one this tool may write (secure boot, wrong flash...).
class RefusedError : public IspError {
public:
    using IspError::IspError;
};

struct DeviceInfo {
    BootInfo boot;
    uint8_t jedec[4] = {};
    uint32_t flash_size = 0;
};

// Handshake (up to 3 tries), boot info, the ROM's idle timeout and the flash
// set-up exactly as BLFlashCommand does it on this adapter. Refuses a chip
// that checks signatures or expects encrypted flash, and any flash that is
// not the 4 MB the layout assumes.
DeviceInfo connect(RomClient& rom, Reporter& rep);

// Reads the whole flash until two consecutive reads agree (at most 4 reads).
std::vector<uint8_t> backup_flash(RomClient& rom, uint32_t size, Reporter& rep);

// Writes a checked merged image: erases exactly [0, padded end), writes it,
// reads the whole flash back and compares it region by region, the rest of
// the flash against the backup.
std::vector<RegionResult> flash_image(RomClient& rom, std::span<const uint8_t> image,
                                      std::span<const uint8_t> backup, Reporter& rep);

// Writes a full 4 MB backup back and compares the whole flash with it.
std::vector<RegionResult> restore_image(RomClient& rom, std::span<const uint8_t> data, Reporter& rep);

}  // namespace haute
