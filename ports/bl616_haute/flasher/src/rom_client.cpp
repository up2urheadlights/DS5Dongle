#include "rom_client.h"

#include <algorithm>
#include <chrono>
#include <cstdio>

namespace haute {
namespace {

constexpr uint32_t kReplyTimeoutMs = 2000;     // eflash_loader_cfg.conf host_rx_timeout
constexpr uint32_t kEraseTimeoutMs = 100000;   // eflash_loader_cfg.conf erase_time_out
constexpr uint32_t kErasePendingMs = 120000;   // all "PD" replies together
constexpr int kAttempts = 4;                   // 1 + checksum_err_retry (3)

std::string hex16(uint16_t v) {
    char s[8];
    std::snprintf(s, sizeof s, "%04X", v);
    return s;
}

}  // namespace

bool RomClient::handshake() {
    // BLFlashCommand with this adapter's eflash_loader_cfg.conf (cutoff_time 50,
    // do_reset true, reset_hold_time 50, shake_hand_delay 100): the modem lines
    // do nothing on the ROM's USB serial port, but the timing is kept as
    // measured. Lines start asserted, as a freshly opened pyserial port's are.
    t_.set_dtr(true);
    t_.set_rts(true);
    t_.sleep_ms(200);
    t_.set_rts(false);
    t_.sleep_ms(50);
    t_.set_rts(true);
    t_.set_dtr(true);
    t_.sleep_ms(50);
    t_.set_dtr(false);
    t_.sleep_ms(100);
    t_.set_rts(false);
    t_.sleep_ms(200);
    for (int i = 0; i < 2; ++i) {
        t_.set_rts(true);
        t_.sleep_ms(50);
        t_.set_rts(false);
        t_.sleep_ms(100);
        t_.set_rts(true);
        t_.sleep_ms(50);
        t_.set_rts(false);
        t_.sleep_ms(100);
    }
    // Clean the buffer, then 0.006 s * 2,000,000 baud / 10 = 1200 sync bytes.
    uint8_t junk[512];
    for (int i = 0; i < 64 && t_.read(junk, sizeof junk, 100) > 0; ++i) {
    }
    t_.purge();
    const std::vector<uint8_t> sync(1200, 0x55);
    t_.write(sync);
    uint8_t ack[1000];
    const size_t n = t_.read(ack, sizeof ack, 100);
    bool ok = false;
    for (size_t i = 0; i < n; ++i) {
        if (ack[i] == 'O' || ack[i] == 'K') ok = true;
    }
    if (!ok) return false;
    // bflb-mcu-tool waits 30 ms after the OK and 0.5 s before get_boot_info;
    // anything the ROM sent meanwhile (more OKs) is dropped here.
    t_.sleep_ms(530);
    for (int i = 0; i < 64 && t_.read(junk, sizeof junk, 20) > 0; ++i) {
    }
    t_.purge();
    return true;
}

bool RomClient::already_in_command_mode() {
    // bflb-mcu-tool tries get_boot_info with a 100 ms timeout before it
    // handshakes. A ROM still waiting for its handshake ignores these bytes.
    send(kGetBootInfo, {});
    uint8_t st[2];
    if (t_.read(st, 2, 100) != 2 || classify_ack(st[0], st[1]) != AckKind::Ok) {
        resync();
        return false;
    }
    uint8_t len[2];
    if (t_.read(len, 2, 100) != 2) {
        resync();
        return false;
    }
    std::vector<uint8_t> d(get_le16(len));
    const bool ok = t_.read(d.data(), d.size(), 200) == d.size();
    resync();
    return ok;
}

void RomClient::send(uint8_t cmd, std::span<const uint8_t> payload) {
    t_.write(build_frame(cmd, payload));
}

void RomClient::resync() {
    uint8_t junk[512];
    t_.sleep_ms(20);
    for (int i = 0; i < 64 && t_.read(junk, sizeof junk, 20) > 0; ++i) {
    }
    t_.purge();
}

void RomClient::expect_ok(uint32_t timeout_ms, uint32_t pending_ms) {
    const auto start = std::chrono::steady_clock::now();
    for (;;) {
        uint8_t st[2];
        if (t_.read(st, 2, timeout_ms) != 2) throw IspError("no reply from the adapter");
        switch (classify_ack(st[0], st[1])) {
            case AckKind::Ok:
                return;
            case AckKind::Pending:
                // Each PD means the ROM is still busy (erase); keep waiting,
                // for pending_ms in all.
                if (pending_ms == 0 ||
                    std::chrono::steady_clock::now() - start > std::chrono::milliseconds(pending_ms)) {
                    throw IspError("the adapter stayed busy too long");
                }
                continue;
            case AckKind::Fail: {
                uint8_t code[2] = {0, 0};
                t_.read(code, 2, 200);
                throw IspError("adapter reported error 0x" + hex16(get_le16(code)));
            }
            case AckKind::Garbage:
                throw IspError("unexpected reply from the adapter");
        }
    }
}

std::vector<uint8_t> RomClient::expect_data(uint32_t timeout_ms) {
    expect_ok(timeout_ms);
    uint8_t len[2];
    // bflb-mcu-tool skips any further "OK" before the length.
    for (int i = 0;; ++i) {
        if (t_.read(len, 2, timeout_ms) != 2) throw IspError("reply length missing");
        if (!(len[0] == 'O' && len[1] == 'K')) break;
        if (i > 8) throw IspError("reply length missing");
    }
    std::vector<uint8_t> d(get_le16(len));
    if (t_.read(d.data(), d.size(), timeout_ms) != d.size()) throw IspError("reply data cut short");
    return d;
}

void RomClient::command_ack(uint8_t cmd, std::span<const uint8_t> payload, uint32_t timeout_ms,
                            uint32_t pending_ms) {
    for (int attempt = 1;; ++attempt) {
        send(cmd, payload);
        try {
            expect_ok(timeout_ms, pending_ms);
            return;
        } catch (const IspError&) {
            if (attempt >= kAttempts) throw;
            ++retries_;
            resync();
        }
    }
}

std::vector<uint8_t> RomClient::command_data(uint8_t cmd, std::span<const uint8_t> payload,
                                             uint32_t timeout_ms, size_t expect_len) {
    for (int attempt = 1;; ++attempt) {
        send(cmd, payload);
        try {
            auto d = expect_data(timeout_ms);
            if (expect_len && d.size() != expect_len) throw IspError("reply has the wrong length");
            return d;
        } catch (const IspError&) {
            if (attempt >= kAttempts) throw;
            ++retries_;
            resync();
        }
    }
}

BootInfo RomClient::get_boot_info() {
    auto d = command_data(kGetBootInfo, {}, kReplyTimeoutMs, 0);
    BootInfo info;
    std::string err;
    if (!parse_boot_info(d, info, err)) throw IspError(err);
    return info;
}

bool RomClient::set_isp_timeout(const BootInfo& info) {
    std::vector<uint8_t> p;
    uint8_t cmd;
    if (info.is_a0) {
        cmd = kMemoryWrite;
        put_le32(p, kA0IspTimeoutAddr);
        put_le32(p, kA0IspTimeout10s);
    } else {
        cmd = kSetIspTimeout;
        put_le32(p, 10000);
    }
    try {
        command_ack(cmd, p, kReplyTimeoutMs);
        return true;
    } catch (const IspError&) {
        resync();
        return false;
    }
}

void RomClient::flash_set_para(uint32_t word, std::span<const uint8_t> para) {
    std::vector<uint8_t> p;
    put_le32(p, word);
    p.insert(p.end(), para.begin(), para.end());
    command_ack(kFlashSetPara, p, kReplyTimeoutMs);
}

std::vector<uint8_t> RomClient::read_jedec_id() {
    auto d = command_data(kFlashReadJedecId, {}, kReplyTimeoutMs, 0);
    if (d.size() < 4) throw IspError("JEDEC id reply too short");
    d.resize(4);
    return d;
}

void RomClient::set_write_window(uint32_t begin, uint32_t end) {
    win_begin_ = begin;
    win_end_ = end;
}

void RomClient::check_window(uint32_t start, uint64_t end_exclusive) const {
    if (start < win_begin_ || end_exclusive > win_end_ || end_exclusive <= start) {
        char msg[128];
        std::snprintf(msg, sizeof msg,
                      "refused: 0x%06X-0x%06llX is outside the allowed range 0x%06X-0x%06X", start,
                      static_cast<unsigned long long>(end_exclusive), win_begin_, win_end_);
        throw IspError(msg);
    }
}

void RomClient::erase(uint32_t start, uint32_t end_inclusive) {
    check_window(start, uint64_t(end_inclusive) + 1);
    std::vector<uint8_t> p;
    put_le32(p, start);
    put_le32(p, end_inclusive);
    command_ack(kFlashErase, p, kEraseTimeoutMs, kErasePendingMs);
}

void RomClient::write(uint32_t addr, std::span<const uint8_t> data, const Progress& progress) {
    check_window(addr, uint64_t(addr) + data.size());
    for (size_t off = 0; off < data.size(); off += kChunk) {
        const size_t n = std::min<size_t>(kChunk, data.size() - off);
        auto chunk = data.subspan(off, n);
        // Erased flash already reads 0xFF; programming 0xFF changes nothing, so
        // an all-0xFF chunk is skipped. The read-back still checks it.
        const bool blank = std::all_of(chunk.begin(), chunk.end(), [](uint8_t b) { return b == 0xFF; });
        if (!blank) {
            std::vector<uint8_t> p;
            p.reserve(4 + n);
            put_le32(p, addr + static_cast<uint32_t>(off));
            p.insert(p.end(), chunk.begin(), chunk.end());
            command_ack(kFlashWrite, p, kReplyTimeoutMs);
        }
        if (progress) progress(off + n, data.size());
    }
}

void RomClient::write_check() { command_ack(kFlashWriteCheck, {}, kReplyTimeoutMs); }

std::vector<uint8_t> RomClient::read(uint32_t addr, uint32_t len, const Progress& progress) {
    std::vector<uint8_t> out;
    out.reserve(len);
    for (uint32_t off = 0; off < len; off += kChunk) {
        const uint32_t n = std::min(kChunk, len - off);
        std::vector<uint8_t> p;
        put_le32(p, addr + off);
        put_le32(p, n);
        auto d = command_data(kFlashRead, p, kReplyTimeoutMs, n);
        out.insert(out.end(), d.begin(), d.end());
        if (progress) progress(off + n, len);
    }
    return out;
}

}  // namespace haute
