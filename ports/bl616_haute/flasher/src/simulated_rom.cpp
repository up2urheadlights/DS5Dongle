#include "simulated_rom.h"

#include <algorithm>

#include "isp_protocol.h"

namespace haute {
namespace {

// get_boot_info as this adapter answered it (BLFlashCommand log, 2026-11-17).
const uint8_t kBootInfo[24] = {0x01, 0x00, 0x16, 0x06, 0x00, 0x00, 0x01, 0x00,
                               0x27, 0x92, 0x80, 0x01, 0x09, 0x79, 0x69, 0xa8,
                               0x88, 0x74, 0x1c, 0x00, 0x0f, 0x75, 0x80, 0x10};

}  // namespace

SimulatedRom::SimulatedRom(std::vector<uint8_t> flash, SimOptions opt)
    : flash_(std::move(flash)), opt_(opt) {}

void SimulatedRom::write(std::span<const uint8_t> data) {
    if (!handshaken_) {
        // Waiting for the handshake: anything but a run of 0x55 is ignored.
        const auto n = std::count(data.begin(), data.end(), uint8_t{0x55});
        if (n >= 64) {
            if (opt_.fail_handshakes > 0) {
                --opt_.fail_handshakes;
            } else {
                handshaken_ = true;
                reply_ok();
            }
        }
        return;
    }
    in_.insert(in_.end(), data.begin(), data.end());
    process();
}

size_t SimulatedRom::read(uint8_t* buf, size_t n, uint32_t) {
    const size_t k = std::min(n, out_.size());
    for (size_t i = 0; i < k; ++i) {
        buf[i] = out_.front();
        out_.pop_front();
    }
    return k;
}

void SimulatedRom::reply_fail(uint16_t code) {
    out_.push_back('F');
    out_.push_back('L');
    out_.push_back(static_cast<uint8_t>(code));
    out_.push_back(static_cast<uint8_t>(code >> 8));
}

void SimulatedRom::reply_data(const std::vector<uint8_t>& d) {
    reply_ok();
    out_.push_back(static_cast<uint8_t>(d.size()));
    out_.push_back(static_cast<uint8_t>(d.size() >> 8));
    out_.insert(out_.end(), d.begin(), d.end());
}

void SimulatedRom::touch(uint32_t begin, uint32_t end) {
    if (touched_begin_ == touched_end_) {
        touched_begin_ = begin;
        touched_end_ = end;
    } else {
        touched_begin_ = std::min(touched_begin_, begin);
        touched_end_ = std::max(touched_end_, end);
    }
}

void SimulatedRom::process() {
    while (in_.size() >= 4) {
        const uint16_t len = get_le16(&in_[2]);
        if (in_.size() < 4u + len) return;
        const uint8_t cmd = in_[0];
        const uint8_t chk = in_[1];
        std::vector<uint8_t> p(in_.begin() + 4, in_.begin() + 4 + len);
        in_.erase(in_.begin(), in_.begin() + 4 + len);
        ++counts_[cmd];
        const int index = commands_++;
        if (index == opt_.drop_reply_at) continue;
        if (chk != frame_checksum(p)) {
            ++bad_checksums_;
            reply_fail(0x0004);
            continue;
        }
        const uint32_t size = static_cast<uint32_t>(flash_.size());
        switch (cmd) {
            case kGetBootInfo: {
                std::vector<uint8_t> d(kBootInfo, kBootInfo + sizeof kBootInfo);
                if (opt_.secure_boot) d[4] = 1;
                reply_data(d);
                break;
            }
            case kMemoryWrite:
                if (len == 8 && get_le32(&p[0]) == kA0IspTimeoutAddr) reply_ok();
                else reply_fail(0x0001);
                break;
            case kSetIspTimeout:
            case kFlashSetPara:
            case kFlashWriteCheck:
                reply_ok();
                break;
            case kFlashReadJedecId:
                reply_data({0xc8, 0x60, opt_.capacity_id, 0x00});
                break;
            case kFlashErase: {
                if (len != 8) { reply_fail(0x0001); break; }
                const uint32_t s = get_le32(&p[0]), e = get_le32(&p[4]);
                if (e < s || e >= size) { reply_fail(0x0002); break; }
                // Whole sectors, as NOR flash erases.
                const uint32_t b = s / 0x1000 * 0x1000, x = (e / 0x1000 + 1) * 0x1000;
                std::fill(flash_.begin() + b, flash_.begin() + x, uint8_t{0xFF});
                touch(b, x);
                out_.push_back('P');
                out_.push_back('D');
                reply_ok();
                break;
            }
            case kFlashWrite: {
                if (len < 5) { reply_fail(0x0001); break; }
                const uint32_t a = get_le32(&p[0]);
                const uint32_t n = len - 4;
                if (uint64_t(a) + n > size) { reply_fail(0x0002); break; }
                for (uint32_t i = 0; i < n; ++i) flash_[a + i] &= p[4 + i];
                touch(a, a + n);
                reply_ok();
                break;
            }
            case kFlashRead: {
                if (len != 8) { reply_fail(0x0001); break; }
                const uint32_t a = get_le32(&p[0]), n = get_le32(&p[4]);
                if (uint64_t(a) + n > size || n > 0xFFFF) { reply_fail(0x0002); break; }
                std::vector<uint8_t> d(flash_.begin() + a, flash_.begin() + a + n);
                if (reads_++ == opt_.corrupt_read_at && !d.empty()) d[d.size() / 2] ^= 0x10;
                reply_data(d);
                break;
            }
            default:
                ++unknown_;
                reply_fail(0x0102);
                break;
        }
    }
}

}  // namespace haute
