// The Haute42 Adapter 4DS flash layout, the checks the embedded image must
// pass before anything is written, and the region-by-region read-back check.
#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace haute {

namespace layout {
inline constexpr uint32_t kFlashSize = 0x400000;  // GD25Q32, JEDEC c86016 (measured)
inline constexpr uint32_t kSector = 0x1000;
inline constexpr uint32_t kBoot2 = 0x0;
inline constexpr uint32_t kPartition1 = 0xE000;
inline constexpr uint32_t kPartition2 = 0xF000;
inline constexpr uint32_t kFirmware = 0x10000;
// src/port/bl616/board_haute.h: BTstack's bond banks and the config record.
// A normal flash must end before this, so pairings and settings survive.
inline constexpr uint32_t kBondStore = 0x378000;
inline constexpr uint32_t kConfigEnd = 0x37D000;
}  // namespace layout

uint32_t crc32(std::span<const uint8_t> data);

struct PartitionEntry {
    uint8_t type = 0;
    std::string name;
    uint32_t addr0 = 0, addr1 = 0, maxlen0 = 0, maxlen1 = 0;
};

// Bouffalo partition table ("BFPT"): 16-byte header (magic, entry count at 6,
// CRC-32 of bytes 0-11 at 12), 36-byte entries, then the CRC-32 of the entries.
bool parse_partition_table(std::span<const uint8_t> page, std::vector<PartitionEntry>& out,
                           std::string& error);

struct ImageReport {
    bool ok = false;
    std::vector<std::string> problems;
    uint32_t size = 0;
    uint32_t padded_end = 0;  // size rounded up to a 4 KB sector: what gets erased
    uint32_t firmware_size = 0;
    std::vector<PartitionEntry> partitions;
};

// Every check on a merged image (boot2 @0x0, partition table @0xE000 and
// @0xF000, firmware @0x10000): headers, both table copies identical and valid,
// the firmware inside the table's FW slot, and the whole erase range below the
// bond store.
ImageReport check_merged_image(std::span<const uint8_t> image);

// The image padded with 0xFF to padded_end.
std::vector<uint8_t> pad_to_sector(std::span<const uint8_t> image);

struct RegionResult {
    std::string name;
    uint32_t start = 0, end = 0;  // [start, end)
    bool ok = false;
    uint32_t first_bad = 0;  // valid when !ok
};

// After a normal flash: boot2, both tables and the firmware must equal the
// padded image, and everything from padded_end to the end of the flash must
// equal the backup taken before writing (proves nothing else was touched).
std::vector<RegionResult> verify_flash(std::span<const uint8_t> readback,
                                       std::span<const uint8_t> padded_image,
                                       std::span<const uint8_t> backup);

// After a restore: the whole flash must equal the file, reported by region.
std::vector<RegionResult> verify_restore(std::span<const uint8_t> readback,
                                         std::span<const uint8_t> expected);

bool all_ok(const std::vector<RegionResult>& r);

// A backup that can be written back: exactly the flash size.
bool check_backup_file(std::span<const uint8_t> data, std::string& error);

}  // namespace haute
