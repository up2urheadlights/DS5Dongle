// BL616 ROM ISP protocol: framing, checksums and the replies the ROM sends.
//
// Sources (permissive only): Bouffalo's own bflb-mcu-tool 1.10.0 (MIT,
// https://pypi.org/project/bflb-mcu-tool/), libs/bflb_eflash_loader.py,
// bflb_img_loader.py and bflb_interface_uart.py; and the logs of Bouffalo's
// BLFlashCommand reading this adapter. No GPL source was consulted.
//
// A command frame is
//   cmd (1) | checksum (1) | payload length (2, little endian) | payload
// with checksum = (length low + length high + every payload byte) & 0xFF.
// The ROM answers "OK", "PD" (still busy, used by erase) or "FL" followed by a
// 2-byte little-endian error code. Commands that return data answer "OK",
// then a 2-byte little-endian length, then the data.
#pragma once

#include <cstdint>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

namespace haute {

// Every command this program can send. Anything else (eFuse 0x40-0x43 and
// 0x80/0x81, chip erase 0x3C, reset, clock set, image load) is refused by
// build_frame(), so no code path can emit it by mistake.
enum Cmd : uint8_t {
    kGetBootInfo = 0x10,
    kSetIspTimeout = 0x23,  // BL616 revisions after A0 (bflb_img_loader.py)
    kFlashErase = 0x30,     // start, end (inclusive)
    kFlashWrite = 0x31,     // address + data
    kFlashRead = 0x32,      // address, length -> data
    kFlashReadJedecId = 0x36,
    kFlashWriteCheck = 0x3A,
    kFlashSetPara = 0x3B,
    kMemoryWrite = 0x50,  // ONLY the ROM's ISP-timeout word on A0 (see below)
};

// The one RAM word the ROM's ISP timeout lives in on BL616 A0, and the value
// bflb-mcu-tool writes there after the handshake (10 s timeout, 0x2710 ms).
inline constexpr uint32_t kA0IspTimeoutAddr = 0x6102DF04u;
inline constexpr uint32_t kA0IspTimeout10s = 0x27101200u;

class ProtocolError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

bool command_allowed(uint8_t cmd);
uint8_t frame_checksum(std::span<const uint8_t> payload);

// Throws ProtocolError for a command outside the list above, a memory write
// to any address but kA0IspTimeoutAddr, or a payload over 65535 bytes.
std::vector<uint8_t> build_frame(uint8_t cmd, std::span<const uint8_t> payload);

enum class AckKind { Ok, Pending, Fail, Garbage };
AckKind classify_ack(uint8_t a, uint8_t b);

void put_le32(std::vector<uint8_t>& out, uint32_t v);
uint32_t get_le32(const uint8_t* p);
uint16_t get_le16(const uint8_t* p);

// get_boot_info's reply. Layout from bflb-mcu-tool and the measured reply of
// this adapter (24 bytes, 01 00 16 06 | 00 00 01 00 | 27 92 80 01 | 09 79 69
// a8 88 74 | ...).
struct BootInfo {
    uint8_t rom_version[4] = {};
    uint8_t sign_type = 0;     // non-zero: the ROM checks image signatures
    uint8_t encrypt_type = 0;  // non-zero: the ROM expects encrypted flash
    uint32_t sw_usage = 0;
    uint8_t flash_pin = 0;  // (sw_usage >> 14) & 0x3F
    uint8_t chip_id[6] = {};  // printed most significant first
    bool is_a0 = false;       // rom_version[0] == 0x01
    std::string chip_id_hex() const;
};
bool parse_boot_info(std::span<const uint8_t> data, BootInfo& out, std::string& error);

// flash_set_para's first word: pin | clock cfg << 8 | io mode << 16 | delay << 24.
// The values are the ones Bouffalo's BL616 eflash_loader_cfg.conf uses
// (clock cfg 0x41, io mode 1 = DO, clock delay 1); with the pin this adapter's
// boot info gives (0x02) that is the measured 0x01014102.
uint32_t flash_set_word(uint8_t pin);

// JEDEC id reply: manufacturer, type, capacity, then a validity byte (0x80 =
// not identified). Size from the capacity byte, as bflb-mcu-tool computes it.
uint32_t flash_size_from_capacity(uint8_t capacity_id);

// The SPI flash parameter block bflb-mcu-tool sends with the second
// flash_set_para (the SDK's chips/bl616/efuse_bootheader/flash_para.bin,
// Apache-2.0, 84 bytes; the default it used for this adapter's GD25Q32).
std::span<const uint8_t> default_flash_para();

}  // namespace haute
