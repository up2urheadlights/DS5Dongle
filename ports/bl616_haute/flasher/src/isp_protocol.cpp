#include "isp_protocol.h"

#include <cstdio>

namespace haute {

bool command_allowed(uint8_t cmd) {
    switch (cmd) {
        case kGetBootInfo:
        case kSetIspTimeout:
        case kFlashErase:
        case kFlashWrite:
        case kFlashRead:
        case kFlashReadJedecId:
        case kFlashWriteCheck:
        case kFlashSetPara:
        case kMemoryWrite:
            return true;
        default:
            return false;
    }
}

uint8_t frame_checksum(std::span<const uint8_t> payload) {
    const size_t len = payload.size();
    uint32_t sum = (len & 0xFF) + ((len >> 8) & 0xFF);
    for (uint8_t b : payload) sum += b;
    return static_cast<uint8_t>(sum & 0xFF);
}

std::vector<uint8_t> build_frame(uint8_t cmd, std::span<const uint8_t> payload) {
    if (!command_allowed(cmd)) {
        char msg[64];
        std::snprintf(msg, sizeof msg, "command 0x%02X is not allowed", cmd);
        throw ProtocolError(msg);
    }
    if (payload.size() > 0xFFFF) throw ProtocolError("payload too long");
    if (cmd == kMemoryWrite) {
        if (payload.size() != 8 || get_le32(payload.data()) != kA0IspTimeoutAddr) {
            throw ProtocolError("memory write is allowed only to the ROM's ISP timeout word");
        }
    }
    std::vector<uint8_t> f;
    f.reserve(4 + payload.size());
    f.push_back(cmd);
    f.push_back(frame_checksum(payload));
    f.push_back(static_cast<uint8_t>(payload.size() & 0xFF));
    f.push_back(static_cast<uint8_t>(payload.size() >> 8));
    f.insert(f.end(), payload.begin(), payload.end());
    return f;
}

AckKind classify_ack(uint8_t a, uint8_t b) {
    if (a == 'O' && b == 'K') return AckKind::Ok;
    if (a == 'P' && b == 'D') return AckKind::Pending;
    if (a == 'F' && b == 'L') return AckKind::Fail;
    return AckKind::Garbage;
}

void put_le32(std::vector<uint8_t>& out, uint32_t v) {
    for (int i = 0; i < 4; ++i) out.push_back(static_cast<uint8_t>(v >> (8 * i)));
}

uint32_t get_le32(const uint8_t* p) {
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

uint16_t get_le16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }

std::string BootInfo::chip_id_hex() const {
    char s[13];
    std::snprintf(s, sizeof s, "%02x%02x%02x%02x%02x%02x", chip_id[0], chip_id[1], chip_id[2],
                  chip_id[3], chip_id[4], chip_id[5]);
    return s;
}

bool parse_boot_info(std::span<const uint8_t> d, BootInfo& out, std::string& error) {
    if (d.size() < 18) {
        error = "boot info reply is " + std::to_string(d.size()) + " bytes, expected at least 18";
        return false;
    }
    BootInfo b;
    for (int i = 0; i < 4; ++i) b.rom_version[i] = d[i];
    b.sign_type = d[4];
    b.encrypt_type = d[5];
    b.sw_usage = get_le32(&d[8]);
    b.flash_pin = static_cast<uint8_t>((b.sw_usage >> 14) & 0x3F);
    for (int i = 0; i < 6; ++i) b.chip_id[i] = d[17 - i];
    b.is_a0 = d[0] == 0x01;
    out = b;
    return true;
}

uint32_t flash_set_word(uint8_t pin) {
    constexpr uint32_t kClockCfg = 0x41, kIoMode = 0x01, kClockDelay = 0x01;
    return uint32_t(pin) | (kClockCfg << 8) | (kIoMode << 16) | (kClockDelay << 24);
}

uint32_t flash_size_from_capacity(uint8_t capacity_id) {
    if (capacity_id == 0) return 0;
    const int level = (capacity_id & 0x1F) - 0x13;
    if (level < 0 || level > 12) return 0;
    return (1u << level) * 512u * 1024u;
}

std::span<const uint8_t> default_flash_para() {
    // Bouffalo SDK (bl_mcu_sdk, Apache-2.0)
    // tools/bflb_tools/bouffalo_flash_cube/chips/bl616/efuse_bootheader/flash_para.bin
    // SHA-256 002c41f38bb652bdaf89136183aaef70ae11abbf85f554a59d7242748f32e1e0
    static const uint8_t kPara[84] = {
        0x04, 0x01, 0x00, 0x00, 0x66, 0x99, 0xff, 0x03, 0x9f, 0x00, 0xb7, 0xe9,
        0x04, 0xc8, 0x00, 0x01, 0xc7, 0x20, 0x52, 0xd8, 0x06, 0x02, 0x32, 0x00,
        0x0b, 0x01, 0x0b, 0x01, 0x3b, 0x01, 0xbb, 0x00, 0x6b, 0x01, 0xeb, 0x02,
        0xeb, 0x02, 0x02, 0x50, 0x00, 0x01, 0x00, 0x01, 0x01, 0x00, 0x02, 0x01,
        0x02, 0x01, 0xab, 0x01, 0x05, 0x35, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00,
        0x38, 0xff, 0xa0, 0xff, 0x77, 0x03, 0x02, 0x40, 0x77, 0x03, 0x02, 0xf0,
        0x2c, 0x01, 0xb0, 0x04, 0xb0, 0x04, 0x05, 0x00, 0xe8, 0x80, 0x14, 0x00};
    return kPara;
}

}  // namespace haute
