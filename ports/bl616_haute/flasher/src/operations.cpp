#include "operations.h"

#include <cstdio>

namespace haute {
namespace {

// Closes the erase/write window on every way out of a write job.
struct WindowGuard {
    RomClient& rom;
    WindowGuard(RomClient& r, uint32_t begin, uint32_t end) : rom(r) { rom.set_write_window(begin, end); }
    ~WindowGuard() { rom.set_write_window(0, 0); }
};

std::string hex(uint32_t v) {
    char s[16];
    std::snprintf(s, sizeof s, "0x%06X", v);
    return s;
}

}  // namespace

DeviceInfo connect(RomClient& rom, Reporter& rep) {
    DeviceInfo info;
    if (!rom.already_in_command_mode()) {
        bool ok = false;
        for (int i = 1; i <= 3 && !ok; ++i) {
            ok = rom.handshake();
            if (!ok && i < 3) rep.line("  No answer yet, trying again...");
        }
        if (!ok) throw HandshakeError("the adapter did not answer the handshake");
    }
    info.boot = rom.get_boot_info();
    rep.line("  Connected. Chip id " + info.boot.chip_id_hex() + (info.boot.is_a0 ? ", BL616 rev A0" : ""));
    if (info.boot.sign_type != 0 || info.boot.encrypt_type != 0) {
        throw RefusedError("this chip is set to require signed or encrypted firmware; this tool "
                           "will not write it");
    }
    if (!rom.set_isp_timeout(info.boot)) rep.line("  (the adapter kept its own idle timeout)");

    const uint32_t word = flash_set_word(info.boot.flash_pin);
    rom.flash_set_para(word, {});
    const auto id = rom.read_jedec_id();
    for (int i = 0; i < 4; ++i) info.jedec[i] = id[i];
    info.flash_size = flash_size_from_capacity(id[2]);
    char idtext[64];
    std::snprintf(idtext, sizeof idtext, "  Flash chip %02x%02x%02x, %u KB", id[0], id[1], id[2],
                  info.flash_size / 1024);
    rep.line(idtext);
    if (id[3] == 0x80) throw RefusedError("the flash chip was not identified");
    if (info.flash_size != layout::kFlashSize) {
        throw RefusedError("the flash is not 4 MB; this tool is only for the Haute42 Adapter 4DS");
    }
    const auto para = default_flash_para();
    if (para[13] != 0xFF) rom.flash_set_para(word, para);
    return info;
}

std::vector<uint8_t> backup_flash(RomClient& rom, uint32_t size, Reporter& rep) {
    std::vector<uint8_t> prev;
    for (int pass = 1; pass <= 4; ++pass) {
        const char* label = pass == 1 ? "Reading" : "Reading again to check";
        auto cur = rom.read(0, size, [&](uint64_t d, uint64_t t) { rep.progress(label, d, t); });
        if (!prev.empty()) {
            if (cur == prev) return cur;
            rep.line("  The two reads differ; reading once more.");
        }
        prev = std::move(cur);
    }
    throw IspError("the flash read back differently every time");
}

std::vector<RegionResult> flash_image(RomClient& rom, std::span<const uint8_t> image,
                                      std::span<const uint8_t> backup, Reporter& rep) {
    const ImageReport report = check_merged_image(image);
    if (!report.ok) throw RefusedError("the firmware image failed its checks: " + report.problems.front());
    if (backup.size() != layout::kFlashSize) throw RefusedError("no valid backup was taken");
    const auto padded = pad_to_sector(image);
    const uint32_t end = static_cast<uint32_t>(padded.size());
    // Asserted again here, independent of check_merged_image().
    if (end != report.padded_end || end > layout::kBondStore) {
        throw RefusedError("refused: the write would reach " + hex(end));
    }
    {
        WindowGuard w(rom, 0, end);
        rep.line("  Erasing " + hex(0) + "-" + hex(end - 1) + " (" + std::to_string(end / 1024) + " KB)...");
        rom.erase(0, end - 1);
        rom.write(0, padded, [&](uint64_t d, uint64_t t) { rep.progress("Writing", d, t); });
        rom.write_check();
    }
    auto rb = rom.read(0, layout::kFlashSize,
                       [&](uint64_t d, uint64_t t) { rep.progress("Reading back to verify", d, t); });
    return verify_flash(rb, padded, backup);
}

std::vector<RegionResult> restore_image(RomClient& rom, std::span<const uint8_t> data, Reporter& rep) {
    std::string err;
    if (!check_backup_file(data, err)) throw RefusedError(err);
    {
        WindowGuard w(rom, 0, layout::kFlashSize);
        rep.line("  Erasing the whole flash (this can take a minute)...");
        rom.erase(0, layout::kFlashSize - 1);
        rom.write(0, data, [&](uint64_t d, uint64_t t) { rep.progress("Writing", d, t); });
        rom.write_check();
    }
    auto rb = rom.read(0, layout::kFlashSize,
                       [&](uint64_t d, uint64_t t) { rep.progress("Reading back to verify", d, t); });
    return verify_restore(rb, data);
}

}  // namespace haute
