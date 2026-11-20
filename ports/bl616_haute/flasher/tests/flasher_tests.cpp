// Unit tests: protocol framing and checksums, boot info parsing against the
// adapter's measured reply, the image and region checks, and whole sessions
// against the simulated ROM (including the refusals). No serial port is opened.
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

#include "image.h"
#include "isp_protocol.h"
#include "operations.h"
#include "rom_client.h"
#include "serial_port.h"
#include "sha256.h"
#include "simulated_rom.h"

using namespace haute;

namespace {

int g_failed = 0;
int g_checks = 0;

#define CHECK(cond)                                                              \
    do {                                                                         \
        ++g_checks;                                                              \
        if (!(cond)) {                                                           \
            ++g_failed;                                                          \
            std::printf("  FAILED %s:%d: %s\n", __FILE__, __LINE__, #cond);      \
        }                                                                        \
    } while (0)

template <class E, class F>
bool throws(F&& f) {
    try {
        f();
    } catch (const E&) {
        return true;
    } catch (...) {
        return false;
    }
    return false;
}

class NullReporter : public Reporter {
public:
    void line(const std::string&) override {}
    void progress(const char*, uint64_t, uint64_t) override {}
};

void put32(std::vector<uint8_t>& v, size_t at, uint32_t x) {
    for (int i = 0; i < 4; ++i) v[at + i] = static_cast<uint8_t>(x >> (8 * i));
}

// A partition table page like the SDK's: Boot2, FW (A/B), media.
std::vector<uint8_t> make_table(uint32_t fw_maxlen = 0x200000, uint32_t media = layout::kBondStore) {
    std::vector<uint8_t> p(0x1000, 0xFF);
    const uint32_t count = 3;
    std::memcpy(&p[0], "BFPT", 4);
    p[4] = 0; p[5] = 0; p[6] = count; p[7] = 0;
    put32(p, 8, 0);
    put32(p, 12, crc32(std::span(p).subspan(0, 12)));
    struct E { uint8_t type; const char* name; uint32_t a0, a1, l0, l1; };
    const E es[count] = {{16, "Boot2", 0, 0, 0xE000, 0},
                         {0, "FW", 0x10000, 0x210000, fw_maxlen, 0x168000},
                         {2, "media", media, 0, 0x71000, 0}};
    for (uint32_t i = 0; i < count; ++i) {
        uint8_t* e = &p[16 + 36 * i];
        std::memset(e, 0, 36);
        e[0] = es[i].type;
        std::memcpy(e + 3, es[i].name, std::strlen(es[i].name));
        for (int k = 0; k < 4; ++k) {
            e[12 + k] = static_cast<uint8_t>(es[i].a0 >> (8 * k));
            e[16 + k] = static_cast<uint8_t>(es[i].a1 >> (8 * k));
            e[20 + k] = static_cast<uint8_t>(es[i].l0 >> (8 * k));
            e[24 + k] = static_cast<uint8_t>(es[i].l1 >> (8 * k));
        }
    }
    put32(p, 16 + 36 * count, crc32(std::span(p).subspan(16, 36 * count)));
    return p;
}

std::vector<uint8_t> make_image(uint32_t fw_len = 0x12345, uint32_t fw_maxlen = 0x200000) {
    std::vector<uint8_t> img(layout::kFirmware + fw_len, 0xFF);
    std::memcpy(&img[0], "BFNP", 4);
    for (uint32_t i = 4; i < 0x3000; ++i) img[i] = static_cast<uint8_t>(i * 7);
    const auto t = make_table(fw_maxlen);
    std::copy(t.begin(), t.end(), img.begin() + layout::kPartition1);
    std::copy(t.begin(), t.end(), img.begin() + layout::kPartition2);
    std::memcpy(&img[layout::kFirmware], "BFNP", 4);
    for (uint32_t i = 4; i < fw_len; ++i) img[layout::kFirmware + i] = static_cast<uint8_t>((i * 13) ^ (i >> 8));
    return img;
}

std::vector<uint8_t> vendor_flash() {
    std::vector<uint8_t> f(layout::kFlashSize);
    for (size_t i = 0; i < f.size(); ++i) f[i] = static_cast<uint8_t>((i * 31) ^ (i >> 11) ^ 0x5A);
    return f;
}

void test_framing() {
    const uint8_t para[] = {0x02, 0x41, 0x01, 0x01};
    const std::vector<uint8_t> want = {0x3B, 0x49, 0x04, 0x00, 0x02, 0x41, 0x01, 0x01};
    CHECK(build_frame(kFlashSetPara, para) == want);
    CHECK(build_frame(kGetBootInfo, {}) == (std::vector<uint8_t>{0x10, 0x00, 0x00, 0x00}));
    std::vector<uint8_t> mw;
    put_le32(mw, kA0IspTimeoutAddr);
    put_le32(mw, kA0IspTimeout10s);
    CHECK(build_frame(kMemoryWrite, mw) ==
          (std::vector<uint8_t>{0x50, 0x97, 0x08, 0x00, 0x04, 0xDF, 0x02, 0x61, 0x00, 0x12, 0x10, 0x27}));
    // Length bytes count toward the checksum: 2052-byte payload of zeros.
    std::vector<uint8_t> big(2052, 0);
    CHECK(frame_checksum(big) == ((0x04 + 0x08) & 0xFF));
    CHECK(build_frame(kFlashWrite, big).size() == 2056);
}

void test_refusals() {
    const uint8_t refused[] = {0x40, 0x41, 0x42, 0x43, 0x80, 0x81, 0x3C, 0x21, 0x22, 0x11, 0x1A, 0x33, 0x3F, 0x00, 0x55};
    for (uint8_t c : refused) {
        CHECK(!command_allowed(c));
        CHECK(throws<ProtocolError>([&] { build_frame(c, {}); }));
    }
    std::vector<uint8_t> mw;
    put_le32(mw, 0x20000000);
    put_le32(mw, 0);
    CHECK(throws<ProtocolError>([&] { build_frame(kMemoryWrite, mw); }));
    std::vector<uint8_t> huge(70000, 0);
    CHECK(throws<ProtocolError>([&] { build_frame(kFlashWrite, huge); }));
}

void test_acks_and_bootinfo() {
    CHECK(classify_ack('O', 'K') == AckKind::Ok);
    CHECK(classify_ack('P', 'D') == AckKind::Pending);
    CHECK(classify_ack('F', 'L') == AckKind::Fail);
    CHECK(classify_ack('K', 'O') == AckKind::Garbage);

    // MEASURED reply of this adapter (BLFlashCommand log 2026-11-17).
    const uint8_t d[24] = {0x01, 0x00, 0x16, 0x06, 0x00, 0x00, 0x01, 0x00, 0x27, 0x92, 0x80, 0x01,
                           0x09, 0x79, 0x69, 0xa8, 0x88, 0x74, 0x1c, 0x00, 0x0f, 0x75, 0x80, 0x10};
    BootInfo b;
    std::string err;
    CHECK(parse_boot_info(d, b, err));
    CHECK(b.flash_pin == 0x02);           // log: "Get flash pin cfg from bootinfo: 0x02"
    CHECK(b.chip_id_hex() == "7488a8697909");  // log: "chip id is 7488a8697909"
    CHECK(b.is_a0);
    CHECK(b.sign_type == 0 && b.encrypt_type == 0);
    CHECK(flash_set_word(b.flash_pin) == 0x01014102u);  // log: "Set flash cfg to 1014102"
    CHECK(!parse_boot_info(std::span(d, 10), b, err));

    CHECK(flash_size_from_capacity(0x16) == 0x400000);  // log: c86016 -> 0x00400000
    CHECK(flash_size_from_capacity(0x15) == 0x200000);
    CHECK(flash_size_from_capacity(0) == 0);
    CHECK(default_flash_para().size() == 84 && default_flash_para()[13] == 0xC8);
}

void test_hashes() {
    const uint8_t abc[] = {'a', 'b', 'c'};
    CHECK(sha256_hex(abc) == "BA7816BF8F01CFEA414140DE5DAE2223B00361A396177A9CB410FF61F20015AD");
    const uint8_t digits[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(crc32(digits) == 0xCBF43926u);
}

void test_port_match() {
    CHECK(hardware_id_matches(L"USB\\VID_349B&PID_6160&REV_0100"));
    CHECK(hardware_id_matches(L"usb\\vid_349b&pid_6160"));
    CHECK(!hardware_id_matches(L"USB\\VID_1234&PID_6160"));
    CHECK(!hardware_id_matches(L"USB\\VID_349B&PID_6161"));
}

void test_image_checks() {
    auto img = make_image();
    auto r = check_merged_image(img);
    CHECK(r.ok);
    CHECK(r.padded_end == 0x23000);
    CHECK(r.partitions.size() == 3);
    CHECK(pad_to_sector(img).size() == 0x23000);
    CHECK(pad_to_sector(img).back() == 0xFF);

    // Larger than the flash.
    std::vector<uint8_t> big(layout::kFlashSize + 1, 0xFF);
    CHECK(!check_merged_image(big).ok);
    // Firmware larger than its FW slot.
    CHECK(!check_merged_image(make_image(0x200001)).ok);
    // Fits a (bigger) slot but would erase into the pairing store.
    CHECK(!check_merged_image(make_image(layout::kBondStore - layout::kFirmware + 1, 0x3F0000)).ok);
    CHECK(check_merged_image(make_image(layout::kBondStore - layout::kFirmware, 0x3F0000)).ok);
    // Damaged tables.
    auto bad = make_image();
    bad[layout::kPartition1 + 20] ^= 1;
    bad[layout::kPartition2 + 20] ^= 1;
    CHECK(!check_merged_image(bad).ok);
    auto differ = make_image();
    differ[layout::kPartition2 + 0x800] = 0;
    CHECK(!check_merged_image(differ).ok);
    auto nofw = make_image();
    nofw[layout::kFirmware] = 0;
    CHECK(!check_merged_image(nofw).ok);
    // media elsewhere than board_haute.h's bond store.
    auto moved = make_image();
    const auto t = make_table(0x200000, 0x380000);
    std::copy(t.begin(), t.end(), moved.begin() + layout::kPartition1);
    std::copy(t.begin(), t.end(), moved.begin() + layout::kPartition2);
    CHECK(!check_merged_image(moved).ok);

    std::string err;
    CHECK(check_backup_file(std::vector<uint8_t>(layout::kFlashSize), err));
    CHECK(!check_backup_file(std::vector<uint8_t>(layout::kFlashSize - 1), err));
    CHECK(!check_backup_file(std::vector<uint8_t>(layout::kFlashSize + 1), err));
}

void test_region_verify() {
    const auto padded = pad_to_sector(make_image());
    const auto backup = vendor_flash();
    std::vector<uint8_t> rb = backup;
    std::copy(padded.begin(), padded.end(), rb.begin());
    CHECK(all_ok(verify_flash(rb, padded, backup)));
    auto outside = rb;
    outside[0x378010] ^= 1;  // a pairing byte changed
    auto v = verify_flash(outside, padded, backup);
    CHECK(!all_ok(v) && !v.back().ok && v.back().first_bad == 0x378010);
    auto inside = rb;
    inside[0x10004] ^= 1;
    v = verify_flash(inside, padded, backup);
    CHECK(!all_ok(v) && !v[3].ok && v[3].first_bad == 0x10004);
    auto table = rb;
    table[0xF000] ^= 1;
    CHECK(!verify_flash(table, padded, backup)[2].ok);
    CHECK(!all_ok(verify_flash(std::span(rb).subspan(0, 100), padded, backup)));
    CHECK(all_ok(verify_restore(backup, backup)));
    auto r2 = backup;
    r2[layout::kFlashSize - 1] ^= 1;
    CHECK(!all_ok(verify_restore(r2, backup)));
}

void test_sessions() {
    NullReporter rep;
    const auto img = make_image();
    const auto padded_end = check_merged_image(img).padded_end;
    const auto original = vendor_flash();

    {  // Normal flash, with every fault the self-test injects.
        SimOptions o;
        o.fail_handshakes = 2;
        o.corrupt_read_at = 3;
        o.drop_reply_at = 25;
        SimulatedRom sim(original, o);
        RomClient rom(sim);
        const auto info = connect(rom, rep);
        CHECK(info.flash_size == layout::kFlashSize);
        CHECK(sim.count(kFlashSetPara) == 2);
        CHECK(sim.count(kMemoryWrite) == 1);
        const auto backup = backup_flash(rom, info.flash_size, rep);
        CHECK(backup == original);
        const auto regions = flash_image(rom, img, backup, rep);
        CHECK(all_ok(regions));
        CHECK(sim.touched_begin() == 0 && sim.touched_end() == padded_end);
        CHECK(std::equal(original.begin() + padded_end, original.end(), sim.flash().begin() + padded_end));
        CHECK(std::equal(img.begin(), img.end(), sim.flash().begin()));
        CHECK(sim.count(kFlashErase) == 1);
        CHECK(sim.unknown_commands() == 0 && sim.bad_checksums() == 0);
        // The write window closed when flash_image returned.
        CHECK(throws<IspError>([&] { rom.erase(0, 0xFFF); }));
        // Restore the backup.
        CHECK(all_ok(restore_image(rom, backup, rep)));
        CHECK(sim.flash() == original);
    }
    {  // Erase/write refused outside the window; nothing reaches the ROM.
        SimulatedRom sim(original);
        RomClient rom(sim);
        connect(rom, rep);
        CHECK(throws<IspError>([&] { rom.erase(0, 0xFFF); }));
        rom.set_write_window(0, 0x2000);
        CHECK(throws<IspError>([&] { rom.erase(0, 0x2000); }));
        const std::vector<uint8_t> d(0x100, 0);
        CHECK(throws<IspError>([&] { rom.write(0x1F80, d); }));
        CHECK(sim.count(kFlashErase) == 0 && sim.count(kFlashWrite) == 0);
        CHECK(sim.flash() == original);
    }
    {  // Secure boot: refused before anything is written.
        SimOptions o;
        o.secure_boot = true;
        SimulatedRom sim(original, o);
        RomClient rom(sim);
        CHECK(throws<RefusedError>([&] { connect(rom, rep); }));
        CHECK(sim.flash() == original);
    }
    {  // A 2 MB flash is not this adapter.
        SimOptions o;
        o.capacity_id = 0x15;
        SimulatedRom sim(original, o);
        RomClient rom(sim);
        CHECK(throws<RefusedError>([&] { connect(rom, rep); }));
    }
    {  // No handshake at all.
        SimOptions o;
        o.fail_handshakes = 1000;
        SimulatedRom sim(original, o);
        RomClient rom(sim);
        CHECK(throws<HandshakeError>([&] { connect(rom, rep); }));
    }
    {  // A bad image or a short backup is refused by flash_image itself.
        SimulatedRom sim(original);
        RomClient rom(sim);
        connect(rom, rep);
        auto bad = img;
        bad[layout::kPartition2 + 30] ^= 1;
        CHECK(throws<RefusedError>([&] { flash_image(rom, bad, original, rep); }));
        CHECK(throws<RefusedError>([&] { flash_image(rom, img, std::span(original).subspan(0, 10), rep); }));
        CHECK(throws<RefusedError>([&] { restore_image(rom, std::span(original).subspan(0, 10), rep); }));
        CHECK(sim.count(kFlashErase) == 0 && sim.count(kFlashWrite) == 0);
    }
}

}  // namespace

int main() {
    const std::pair<const char*, void (*)()> tests[] = {
        {"framing", test_framing},           {"refusals", test_refusals},
        {"acks and boot info", test_acks_and_bootinfo}, {"hashes", test_hashes},
        {"port match", test_port_match},     {"image checks", test_image_checks},
        {"region verify", test_region_verify}, {"sessions", test_sessions},
    };
    for (const auto& [name, fn] : tests) {
        const int before = g_failed;
        fn();
        std::printf("%s %s\n", g_failed == before ? "ok  " : "FAIL", name);
    }
    std::printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
