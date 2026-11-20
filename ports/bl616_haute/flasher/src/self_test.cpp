#include "self_test.h"

#include <algorithm>
#include <cstdio>

#include "simulated_rom.h"

namespace haute {
namespace {

// A stand-in for the adapter's original flash: deterministic, no 0xFF runs.
std::vector<uint8_t> fake_vendor_flash() {
    std::vector<uint8_t> f(layout::kFlashSize);
    uint32_t x = 0x12345678u;
    for (auto& b : f) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        b = static_cast<uint8_t>(x & 0x7F);
    }
    return f;
}

std::string hex(uint32_t v) {
    char s[16];
    std::snprintf(s, sizeof s, "0x%06X", v);
    return s;
}

bool check(Reporter& rep, bool ok, const std::string& what) {
    rep.line(std::string(ok ? "  ok    " : "  FAIL  ") + what);
    return ok;
}

}  // namespace

bool run_self_test(std::span<const uint8_t> image, Reporter& rep) {
    bool all = true;
    const ImageReport r = check_merged_image(image);
    for (const auto& p : r.problems) rep.line("  problem: " + p);
    all &= check(rep, r.ok, "embedded image passes every layout check");
    if (!r.ok) return false;
    for (const auto& e : r.partitions) {
        rep.line("        partition " + e.name + " at " + hex(e.addr0) + ", " + std::to_string(e.maxlen0) + " bytes");
    }
    all &= check(rep, r.padded_end <= layout::kBondStore,
                 "write range 0x000000-" + hex(r.padded_end) + " ends before the pairing store at " +
                     hex(layout::kBondStore));

    const auto original = fake_vendor_flash();
    SimOptions opt;
    opt.fail_handshakes = 1;
    opt.corrupt_read_at = 5;
    opt.drop_reply_at = 40;
    SimulatedRom sim(original, opt);
    RomClient rom(sim);
    try {
        const DeviceInfo info = connect(rom, rep);
        all &= check(rep, info.flash_size == layout::kFlashSize, "connect: 4 MB flash, after one failed handshake");
        const auto backup = backup_flash(rom, info.flash_size, rep);
        all &= check(rep, backup == original, "backup equals the flash, despite one corrupted read");
        const auto regions = flash_image(rom, image, backup, rep);
        for (const auto& g : regions) {
            all &= check(rep, g.ok, "verify " + g.name + " " + hex(g.start) + "-" + hex(g.end));
        }
        all &= check(rep, sim.touched_begin() == 0 && sim.touched_end() == r.padded_end,
                     "erase and write touched only 0x000000-" + hex(sim.touched_end()));
        all &= check(rep, std::equal(original.begin() + r.padded_end, original.end(), sim.flash().begin() + r.padded_end),
                     "every byte from " + hex(r.padded_end) + " on is unchanged");
        const auto restored = restore_image(rom, backup, rep);
        all &= check(rep, all_ok(restored) && sim.flash() == original, "restore puts the original flash back");
    } catch (const std::exception& e) {
        all &= check(rep, false, std::string("simulated session threw: ") + e.what());
    }
    all &= check(rep, sim.unknown_commands() == 0 && sim.bad_checksums() == 0,
                 "no unknown command and no bad checksum reached the ROM");
    const uint8_t forbidden[] = {0x3C, 0x40, 0x41, 0x42, 0x43, 0x80, 0x81, 0x21, 0x22};
    uint32_t sent = 0;
    for (uint8_t c : forbidden) sent += sim.count(c);
    all &= check(rep, sent == 0, "no eFuse, chip-erase, reset or clock command was sent");
    return all;
}

}  // namespace haute
