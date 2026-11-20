// DS5Dongle flasher for the Haute42 Adapter 4DS: a guided console wizard that
// backs the adapter up, writes the embedded firmware through the BL616 boot
// ROM and checks every region. See the Flash section of ports/bl616_haute/README.md.
#include <windows.h>
#include <shlobj.h>

#include <algorithm>
#include <chrono>
#include <iterator>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <memory>
#include <optional>
#include <thread>

#include "build_info.h"
#include "console.h"
#include "image.h"
#include "operations.h"
#include "self_test.h"
#include "serial_port.h"
#include "sha256.h"

using namespace haute;

namespace {

constexpr int kResourceImage = 101;

std::span<const uint8_t> embedded_image() {
    HRSRC r = FindResourceW(nullptr, MAKEINTRESOURCEW(kResourceImage), RT_RCDATA);
    if (!r) return {};
    HGLOBAL g = LoadResource(nullptr, r);
    const void* p = g ? LockResource(g) : nullptr;
    if (!p) return {};
    return {static_cast<const uint8_t*>(p), SizeofResource(nullptr, r)};
}

std::wstring exe_dir() {
    wchar_t buf[MAX_PATH * 4];
    const DWORD n = GetModuleFileNameW(nullptr, buf, static_cast<DWORD>(std::size(buf)));
    std::wstring p(buf, n);
    const auto slash = p.find_last_of(L"\\/");
    return slash == std::wstring::npos ? L"." : p.substr(0, slash);
}

std::wstring documents_dir() {
    PWSTR p = nullptr;
    std::wstring out;
    if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_Documents, 0, nullptr, &p))) out = p;
    CoTaskMemFree(p);
    return out;
}

std::wstring timestamp() {
    const std::time_t now = std::time(nullptr);
    std::tm tm{};
    localtime_s(&tm, &now);
    wchar_t s[32];
    std::wcsftime(s, std::size(s), L"%Y%m%d-%H%M%S", &tm);
    return s;
}

std::wstring file_name_of(const std::wstring& path) {
    const auto slash = path.find_last_of(L"\\/");
    return slash == std::wstring::npos ? path : path.substr(slash + 1);
}

std::string with_commas(uint64_t v) {
    std::string s = std::to_string(v);
    for (int i = static_cast<int>(s.size()) - 3; i > 0; i -= 3) s.insert(static_cast<size_t>(i), ",");
    return s;
}

bool read_file(const std::wstring& path, std::vector<uint8_t>& out) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    out.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
    return true;
}

// Writes data, reads it back from disk and compares the SHA-256, then writes
// "<hash> *<name>" beside it as <file>.sha256.
bool save_verified(const std::wstring& path, std::span<const uint8_t> data, std::string& hash) {
    {
        std::ofstream f(path, std::ios::binary | std::ios::trunc);
        if (!f) return false;
        f.write(reinterpret_cast<const char*>(data.data()), static_cast<std::streamsize>(data.size()));
        if (!f) return false;
    }
    std::vector<uint8_t> back;
    if (!read_file(path, back)) return false;
    hash = sha256_hex(data);
    if (sha256_hex(back) != hash) return false;
    std::ofstream s(path + L".sha256", std::ios::binary | std::ios::trunc);
    s << hash << " *" << narrow(file_name_of(path)) << "\r\n";
    return static_cast<bool>(s);
}

class ConsoleReporter : public Reporter {
public:
    explicit ConsoleReporter(Console& c) : c_(c) {}
    void line(const std::string& text) override { c_.say(text); }
    void progress(const char* label, uint64_t done, uint64_t total) override {
        const int pct = total ? static_cast<int>(done * 100 / total) : 100;
        if (pct == last_pct_ && label == last_label_) return;
        last_pct_ = pct;
        last_label_ = label;
        wchar_t s[160];
        std::swprintf(s, std::size(s), L"  %-24hs %3d%%   (%.1f of %.1f MB)", label, pct, done / 1048576.0,
                      total / 1048576.0);
        c_.overwrite(s);
        if (done >= total) {
            c_.end_overwrite();
            c_.log_only(std::string("  ") + label + " 100%");
            last_pct_ = -1;
        }
    }

private:
    Console& c_;
    int last_pct_ = -1;
    const char* last_label_ = nullptr;
};

struct Session {
    std::unique_ptr<SerialPort> port;
    std::unique_ptr<RomClient> rom;
    DeviceInfo info;
};

class App {
public:
    App() : rep_(con_) {}
    int run(int argc, wchar_t** argv);

private:
    void banner();
    bool pick_output_dir();
    std::optional<std::wstring> wait_for_boot_mode();
    bool open_session(Session& s);
    bool take_backup(Session& s, const std::wstring& prefix, std::vector<uint8_t>& data, std::wstring& path);
    int install();
    int restore(std::wstring path);
    int backup_only();
    void report_regions(const std::vector<RegionResult>& regions);
    void fail_advice(const std::wstring& backup_path);
    int finish(int code);

    Console con_;
    ConsoleReporter rep_;
    std::wstring out_dir_;
    std::wstring forced_port_;
    std::span<const uint8_t> image_;
    ImageReport image_report_;
    bool image_ok_ = false;
};

void App::banner() {
    con_.say(L"================================================================");
    con_.say(L"  DS5Dongle for the Haute42 Adapter 4DS  -  firmware installer");
    con_.say(L"================================================================");
    con_.say(std::string("  Firmware version : ") + FLASHER_FW_VERSION + " (production build)");
    con_.say(std::string("  Source commit    : ") + FLASHER_FW_COMMIT);
    con_.say(std::string("  Image size       : ") + with_commas(image_.size()) + " bytes");
    con_.say(std::string("  Image SHA-256    : ") + (image_.empty() ? std::string("(missing)") : sha256_hex(image_)));
    con_.say(L"");
}

bool App::pick_output_dir() {
    const std::wstring ts = timestamp();
    for (const std::wstring& dir : {exe_dir(), documents_dir()}) {
        if (dir.empty()) continue;
        con_.open_log(dir + L"\\ds5-haute-flasher-" + ts + L".log");
        if (!con_.log_path().empty()) {
            out_dir_ = dir;
            return true;
        }
    }
    return false;
}

std::optional<std::wstring> App::wait_for_boot_mode() {
    if (!forced_port_.empty()) return forced_port_;
    auto ports = find_rom_ports();
    if (ports.size() == 1) {
        con_.say(L"The adapter is already in boot mode on " + ports[0].com + L".");
        return ports[0].com;
    }
    for (;;) {
        con_.say(L"");
        con_.say(L"Put the adapter in boot mode:");
        con_.say(L"  1. Unplug the adapter from the PC.");
        con_.say(L"  2. Press and HOLD the button on the adapter.");
        con_.say(L"  3. While still holding the button, plug the adapter into the PC.");
        con_.say(L"  4. Wait 2 seconds, then let go of the button.");
        con_.say(L"");
        con_.say(L"Waiting for the adapter (up to 60 seconds)...");
        const auto start = std::chrono::steady_clock::now();
        int dots = 0;
        while (std::chrono::steady_clock::now() - start < std::chrono::seconds(60)) {
            ports = find_rom_ports();
            if (ports.size() == 1) {
                con_.end_overwrite();
                con_.say(L"Found the adapter in boot mode on " + ports[0].com + L" (" + ports[0].description +
                         L", USB id 349B:6160).");
                // Give Windows a moment to finish setting the port up.
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                return ports[0].com;
            }
            if (ports.size() > 1) {
                con_.end_overwrite();
                con_.say(L"More than one adapter is in boot mode. Unplug all but one, then press Enter.");
                con_.read_line();
                if (con_.at_eof()) return std::nullopt;
                continue;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
            if (++dots % 4 == 0) con_.overwrite(L"  still waiting: " + std::to_wstring(dots / 4) + L" s");
        }
        con_.end_overwrite();
        con_.say(L"The adapter did not show up in boot mode.");
        con_.say(L"  - Hold the button BEFORE you plug the adapter in, and keep holding it");
        con_.say(L"    while you plug it in.");
        con_.say(L"  - Use a USB cable that carries data (some cables only charge).");
        con_.say(L"  - Plug it straight into the PC, not through a hub, dock or monitor.");
        con_.wait_enter(L"Press Enter to look again (or close this window to stop). ");
        if (con_.at_eof()) return std::nullopt;
    }
}

bool App::open_session(Session& s) {
    for (int round = 1; round <= 3; ++round) {
        auto com = wait_for_boot_mode();
        if (!com) return false;
        con_.say(L"Connecting to the adapter...");
        try {
            s.rom.reset();
            s.port = std::make_unique<SerialPort>(*com);
            s.rom = std::make_unique<RomClient>(*s.port);
            s.info = connect(*s.rom, rep_);
            return true;
        } catch (const RefusedError& e) {
            con_.say(std::string("This adapter cannot be used with this program: ") + e.what());
            return false;
        } catch (const std::exception& e) {
            con_.log_only(std::string("connect failed: ") + e.what());
            s.rom.reset();
            s.port.reset();
            con_.say(L"The adapter did not answer.");
            if (round == 3) break;
            con_.say(L"Unplug it, hold the button, plug it in again, wait 2 seconds and let go.");
            con_.wait_enter(L"Then press Enter. ");
            if (con_.at_eof()) return false;
            forced_port_.clear();
        }
    }
    con_.say(L"Could not talk to the adapter after 3 tries. Nothing was written.");
    con_.say(L"Try another USB port or cable, then run this program again.");
    return false;
}

bool App::take_backup(Session& s, const std::wstring& prefix, std::vector<uint8_t>& data, std::wstring& path) {
    con_.say(L"");
    con_.say(L"Saving a backup of everything on the adapter (4 MB)...");
    data = backup_flash(*s.rom, s.info.flash_size, rep_);
    path = out_dir_ + L"\\" + prefix + L"-" + widen(s.info.boot.chip_id_hex()) + L"-" + timestamp() + L".bin";
    std::string hash;
    if (!save_verified(path, data, hash)) {
        con_.say(L"Could not save the backup file " + path + L".");
        return false;
    }
    con_.say(L"  Backup saved and checked (read twice, identical; file re-read from disk):");
    con_.say(L"    " + path);
    con_.say("    SHA-256 " + hash);
    return true;
}

void App::report_regions(const std::vector<RegionResult>& regions) {
    for (const auto& r : regions) {
        char s[200];
        if (r.ok) {
            std::snprintf(s, sizeof s, "  %-46s 0x%06X-0x%06X  matches", r.name.c_str(), r.start, r.end);
        } else {
            std::snprintf(s, sizeof s, "  %-46s 0x%06X-0x%06X  DIFFERS at 0x%06X", r.name.c_str(), r.start, r.end,
                          r.first_bad);
        }
        con_.say(s);
    }
}

void App::fail_advice(const std::wstring& backup_path) {
    con_.say(L"");
    if (!backup_path.empty()) con_.say(L"Your backup is safe in " + backup_path);
    con_.say(L"What to try:");
    con_.say(L"  1. Run this program again. Boot mode is built into the chip, not stored");
    con_.say(L"     in its flash, so the adapter can always be written again this way.");
    con_.say(L"  2. Use another USB port (on the PC itself) or another USB cable.");
    con_.say(L"  3. To put the adapter's original firmware back, run this program and");
    con_.say(L"     choose 2 (restore), or drag the backup .bin file onto this program.");
    if (!con_.log_path().empty()) con_.say(L"A log of this session is in " + con_.log_path());
}

int App::install() {
    if (!image_ok_) {
        con_.say(L"The firmware built into this program failed its own checks, so it will not be written.");
        return 1;
    }
    Session s;
    if (!open_session(s)) return 1;
    std::vector<uint8_t> backup;
    std::wstring backup_path;
    try {
        if (!take_backup(s, L"haute-backup", backup, backup_path)) {
            con_.say(L"Nothing was written: this program never writes without a saved backup.");
            return 1;
        }
    } catch (const std::exception& e) {
        con_.say(std::string("Reading the adapter failed: ") + e.what());
        con_.say(L"Nothing was written.");
        fail_advice(L"");
        return 1;
    }
    con_.say(L"");
    con_.say(L"Writing the DS5Dongle firmware. Do not unplug the adapter or close this window");
    con_.say(L"until you see PASS or FAIL.");
    std::vector<RegionResult> regions;
    try {
        regions = flash_image(*s.rom, image_, backup, rep_);
    } catch (const std::exception& e) {
        con_.say(L"");
        con_.say(std::string("FAIL - writing did not finish: ") + e.what());
        fail_advice(backup_path);
        return 1;
    }
    con_.say(L"");
    con_.say(L"Checking every region against what was written:");
    report_regions(regions);
    con_.say(L"");
    if (!all_ok(regions)) {
        con_.say(L"FAIL - the adapter does not hold exactly what was written.");
        fail_advice(backup_path);
        return 1;
    }
    con_.say(L"PASS - the DS5Dongle firmware is on the adapter and every region checks out.");
    con_.say(L"");
    con_.say(L"Next:");
    con_.say(L"  1. Unplug the adapter.");
    con_.say(L"  2. Plug it back in normally (do NOT hold the button).");
    con_.say(L"  3. Pair your DualSense: hold the Create and PS buttons together until the");
    con_.say(L"     light bar flashes. If it does not connect, click the adapter's button");
    con_.say(L"     once to make it search.");
    con_.say(L"");
    con_.say(L"KEEP the backup file - it is your copy of the adapter's original firmware:");
    con_.say(L"  " + backup_path);
    con_.say(L"To go back later, run this program and choose 2, or drag that file onto it.");
    return 0;
}

int App::restore(std::wstring path) {
    if (path.size() >= 2 && path.front() == L'"' && path.back() == L'"') path = path.substr(1, path.size() - 2);
    std::vector<uint8_t> data;
    if (!read_file(path, data)) {
        con_.say(L"Could not read " + path);
        return 1;
    }
    std::string err;
    if (!check_backup_file(data, err)) {
        con_.say(L"This file cannot be restored: " + widen(err));
        return 1;
    }
    const std::string hash = sha256_hex(data);
    std::vector<uint8_t> side;
    if (read_file(path + L".sha256", side)) {
        const std::string want(side.begin(), side.begin() + std::min<size_t>(64, side.size()));
        if (_stricmp(want.c_str(), hash.c_str()) != 0) {
            con_.say(L"This file does not match its .sha256 record, so it may be damaged. Not restoring it.");
            return 1;
        }
        con_.say(L"The file matches the SHA-256 recorded when it was saved.");
    }
    con_.say(L"");
    con_.say(L"Restore this backup to the adapter?");
    con_.say(L"  File    : " + path);
    con_.say("  SHA-256 : " + hash);
    con_.say(L"This replaces EVERYTHING on the adapter (firmware, pairings, settings) with the file.");
    con_.wait_enter(L"Press Enter to continue, or close this window to cancel. ");
    if (con_.at_eof()) return 2;

    Session s;
    if (!open_session(s)) return 1;
    std::vector<uint8_t> before;
    std::wstring before_path;
    try {
        if (!take_backup(s, L"haute-before-restore", before, before_path)) {
            con_.say(L"Nothing was written: this program never writes without a saved backup.");
            return 1;
        }
    } catch (const std::exception& e) {
        con_.say(std::string("Reading the adapter failed: ") + e.what());
        con_.say(L"Nothing was written.");
        return 1;
    }
    con_.say(L"");
    con_.say(L"Writing the backup. Do not unplug the adapter or close this window until you");
    con_.say(L"see PASS or FAIL.");
    std::vector<RegionResult> regions;
    try {
        regions = restore_image(*s.rom, data, rep_);
    } catch (const std::exception& e) {
        con_.say(std::string("FAIL - writing did not finish: ") + e.what());
        fail_advice(path);
        return 1;
    }
    con_.say(L"");
    report_regions(regions);
    con_.say(L"");
    if (!all_ok(regions)) {
        con_.say(L"FAIL - the adapter does not hold exactly the backup.");
        fail_advice(path);
        return 1;
    }
    con_.say(L"PASS - the backup is back on the adapter and the whole flash checks out.");
    con_.say(L"Unplug the adapter and plug it back in normally (do NOT hold the button).");
    return 0;
}

int App::backup_only() {
    Session s;
    if (!open_session(s)) return 1;
    std::vector<uint8_t> data;
    std::wstring path;
    try {
        if (!take_backup(s, L"haute-backup", data, path)) return 1;
    } catch (const std::exception& e) {
        con_.say(std::string("Reading the adapter failed: ") + e.what());
        return 1;
    }
    con_.say(L"");
    con_.say(L"PASS - backup saved. Nothing was written to the adapter.");
    con_.say(L"Unplug the adapter and plug it back in normally (do NOT hold the button).");
    return 0;
}

int App::finish(int code) {
    con_.log_only("exit code " + std::to_string(code));
    con_.say(L"");
    con_.wait_enter(L"Press Enter to close this window. ");
    return code;
}

int App::run(int argc, wchar_t** argv) {
    SetConsoleTitleW(L"DS5Dongle - Haute42 Adapter 4DS firmware installer");
    image_ = embedded_image();
    bool self_test = false;
    std::wstring restore_path;
    for (int i = 1; i < argc; ++i) {
        const std::wstring a = argv[i];
        if (a == L"--self-test") self_test = true;
        else if (a == L"--version") {
            con_.say(std::string(FLASHER_FW_VERSION) + " " + FLASHER_FW_COMMIT + " " + FLASHER_IMAGE_SHA256);
            return 0;
        } else if (a == L"--port" && i + 1 < argc) forced_port_ = argv[++i];
        else if (a == L"--help" || a == L"/?") {
            con_.say(L"Double-click to run the guided installer.");
            con_.say(L"  <backup.bin>   restore that backup (or drag the file onto the program)");
            con_.say(L"  --port COMn    skip USB detection and use this port");
            con_.say(L"  --self-test    check the built-in firmware and run every step against a");
            con_.say(L"                 simulated adapter; opens no serial port, writes no file");
            con_.say(L"  --version      print the firmware version, commit and SHA-256");
            return 0;
        } else restore_path = a;
    }

    const std::string actual = image_.empty() ? std::string() : sha256_hex(image_);
    image_report_ = check_merged_image(image_);
    image_ok_ = !image_.empty() && actual == FLASHER_IMAGE_SHA256 && image_report_.ok;

    if (self_test) {
        banner();
        bool ok = !image_.empty() && actual == FLASHER_IMAGE_SHA256;
        con_.say(std::string(ok ? "  ok    " : "  FAIL  ") + "embedded image SHA-256 matches the build (" +
                 FLASHER_IMAGE_SHA256 + ")");
        if (ok) ok = run_self_test(image_, rep_);
        const auto ports = find_rom_ports();
        con_.say("  info  boot-mode ports present now (not opened): " + std::to_string(ports.size()));
        con_.say(ok ? "SELF-TEST PASS" : "SELF-TEST FAIL");
        return ok ? 0 : 1;
    }

    if (!pick_output_dir()) {
        con_.say(L"Cannot write files next to this program or in Documents. Move it to a folder you can");
        con_.say(L"write to (for example your Desktop) and run it again.");
        return finish(1);
    }
    banner();
    if (!image_ok_) {
        con_.say(L"WARNING: the firmware inside this program failed its checks; installing is disabled.");
        for (const auto& p : image_report_.problems) con_.say("  " + p);
    }
    con_.say(L"Files (backup and log) go to: " + out_dir_);
    con_.say(L"");
    if (!restore_path.empty()) return finish(restore(restore_path));

    con_.say(L"This program puts the DS5Dongle firmware on your Haute42 Adapter 4DS. It will:");
    con_.say(L"  1. save a copy of everything on the adapter now (a backup file, so the");
    con_.say(L"     original Haute firmware can be put back later),");
    con_.say(L"  2. write the DS5Dongle firmware,");
    con_.say(L"  3. read everything back and check it.");
    con_.say(L"It takes about a minute. Nothing is installed on this PC.");
    for (;;) {
        con_.say(L"");
        con_.say(L"What would you like to do?");
        con_.say(L"  1  Install the DS5Dongle firmware (recommended)");
        con_.say(L"  2  Put a backup back on the adapter (restore)");
        con_.say(L"  3  Only make a backup");
        con_.say(L"  Q  Quit");
        const std::wstring choice = con_.ask(L"Type 1, 2, 3 or Q and press Enter: ");
        if (con_.at_eof()) return 2;
        if (choice == L"1") return finish(install());
        if (choice == L"3") return finish(backup_only());
        if (choice == L"q" || choice == L"Q") return 2;
        if (choice == L"2") {
            con_.say(L"");
            con_.say(L"Drag the backup .bin file into this window (or type its full path), then");
            std::wstring path = con_.ask(L"press Enter: ");
            if (con_.at_eof()) return 2;
            while (!path.empty() && path.back() == L' ') path.pop_back();
            if (path.empty()) continue;
            return finish(restore(path));
        }
    }
}

}  // namespace

int wmain(int argc, wchar_t** argv) {
    App app;
    try {
        return app.run(argc, argv);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "unexpected error: %s\n", e.what());
        return 1;
    }
}
