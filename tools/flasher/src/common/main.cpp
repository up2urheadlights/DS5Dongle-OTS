// DS5Dongle firmware flasher: a guided console wizard that backs a board up,
// writes the embedded firmware through the board's boot ROM and checks every
// region. One source for every board; the EXE is built for one of them
// (FLASHER_BOARD) with that board's image embedded. See board.h for the
// split between this front end and the board back ends, and the Flash
// sections of ports/bl616_haute/README.md and ports/esp32s31/README.md.
#include <windows.h>
#include <shlobj.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <iterator>
#include <memory>
#include <optional>
#include <thread>

#include "backup_files.h"
#include "board.h"
#include "build_info.h"
#include "console.h"
#include "hash.h"
#include "operations.h"
#include "self_test.h"
#include "serial_port.h"

using namespace flasher;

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

std::string with_commas(uint64_t v) {
    std::string s = std::to_string(v);
    for (int i = static_cast<int>(s.size()) - 3; i > 0; i -= 3) s.insert(static_cast<size_t>(i), ",");
    return s;
}

std::wstring usb_id_text(const UsbId& id) {
    wchar_t s[16];
    std::swprintf(s, std::size(s), L"%04X:%04X", id.vid, id.pid);
    return s;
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
        std::swprintf(s, std::size(s), L"  %-24hs %3d%%   (%.2f of %.2f MB)", label, pct, done / 1048576.0,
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
    std::unique_ptr<Device> dev;
};

struct SavedBackup {
    std::vector<BackupRegion> regions;
    std::vector<std::wstring> paths;
};

class App {
public:
    App() : rep_(con_) {}
    int run(int argc, wchar_t** argv);

private:
    const BoardText& tx() const { return board_->text(); }
    void banner();
    bool pick_output_dir();
    std::optional<std::wstring> wait_for_port();
    bool open_session(Session& s);
    bool save_backup(Session& s, const std::vector<Span>& plan, const std::wstring& prefix, SavedBackup& out);
    int install();
    int restore(std::wstring path);
    int backup_only();
    void report_regions(const std::vector<RegionResult>& regions);
    void fail_advice(const std::vector<std::wstring>& backup_paths);
    void finish_device(Session& s);
    int finish(int code);

    std::unique_ptr<Board> board_ = make_board(FLASHER_BOARD);
    Console con_;
    ConsoleReporter rep_;
    std::wstring out_dir_;
    std::wstring forced_port_;
    std::span<const uint8_t> image_;
    ImageCheck image_check_;
    bool image_ok_ = false;
};

void App::banner() {
    con_.say(L"================================================================");
    con_.say(L"  DS5Dongle for the " + tx().product + L"  -  firmware installer");
    con_.say(L"================================================================");
    con_.say(std::string("  Firmware version : ") + FLASHER_FW_VERSION + " (" + FLASHER_FW_BUILD + ")");
    con_.say(std::string("  Source commit    : ") + FLASHER_FW_COMMIT);
    con_.say(std::string("  Image size       : ") + with_commas(image_.size()) + " bytes");
    con_.say(std::string("  Image SHA-256    : ") + (image_.empty() ? std::string("(missing)") : sha256_hex(image_)));
    con_.say(L"");
}

bool App::pick_output_dir() {
    const std::wstring ts = timestamp();
    for (const std::wstring& dir : {exe_dir(), documents_dir()}) {
        if (dir.empty()) continue;
        con_.open_log(dir + L"\\ds5-" + widen(tx().file_prefix) + L"-flasher-" + ts + L".log");
        if (!con_.log_path().empty()) {
            out_dir_ = dir;
            return true;
        }
    }
    return false;
}

std::optional<std::wstring> App::wait_for_port() {
    if (!forced_port_.empty()) return forced_port_;
    const auto ids = board_->usb_ids();
    const std::wstring id_text = ids.empty() ? L"?" : usb_id_text(ids.front());
    auto ports = find_ports_by_usb_id(ids);
    if (ports.size() == 1) {
        con_.say(tx().thing_cap + L"'s " + tx().port_word + L" is connected on " + ports[0].com + L".");
        return ports[0].com;
    }
    for (;;) {
        con_.say(L"");
        for (const auto& l : tx().connect_steps) con_.say(l);
        con_.say(L"");
        con_.say(L"Waiting for " + tx().thing + L" (up to 60 seconds)...");
        const auto start = std::chrono::steady_clock::now();
        int dots = 0;
        while (std::chrono::steady_clock::now() - start < std::chrono::seconds(60)) {
            ports = find_ports_by_usb_id(ids);
            if (ports.size() == 1) {
                con_.end_overwrite();
                con_.say(L"Found " + tx().thing + L"'s " + tx().port_word + L" on " + ports[0].com + L" (" +
                         ports[0].description + L", USB id " + id_text + L").");
                // Give Windows a moment to finish setting the port up.
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                return ports[0].com;
            }
            if (ports.size() > 1) {
                con_.end_overwrite();
                con_.say(L"More than one port with USB id " + id_text + L" is connected. Unplug all but " +
                         tx().thing + L", then press Enter.");
                con_.read_line();
                if (con_.at_eof()) return std::nullopt;
                continue;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
            if (++dots % 4 == 0) con_.overwrite(L"  still waiting: " + std::to_wstring(dots / 4) + L" s");
        }
        con_.end_overwrite();
        for (const auto& l : tx().not_found) con_.say(l);
        con_.say(L"  (A port with another USB id can be named with --port COMn.)");
        con_.wait_enter(L"Press Enter to look again (or close this window to stop). ");
        if (con_.at_eof()) return std::nullopt;
    }
}

bool App::open_session(Session& s) {
    for (int round = 1; round <= 3; ++round) {
        auto com = wait_for_port();
        if (!com) return false;
        con_.say(L"Connecting to " + tx().thing + L"...");
        try {
            s.dev.reset();
            s.port = std::make_unique<SerialPort>(*com, board_->open_baud());
            s.dev = board_->connect(*s.port, rep_);
            return true;
        } catch (const RefusedError& e) {
            con_.say(std::string("This board cannot be used with this program: ") + e.what());
            con_.say(L"Nothing was written.");
            return false;
        } catch (const std::exception& e) {
            con_.log_only(std::string("connect failed: ") + e.what());
            s.dev.reset();
            s.port.reset();
            con_.say(tx().thing_cap + L" did not answer.");
            if (round == 3) break;
            for (const auto& l : tx().retry_steps) con_.say(l);
            con_.wait_enter(L"Then press Enter. ");
            if (con_.at_eof()) return false;
            forced_port_.clear();
        }
    }
    con_.say(L"Could not talk to " + tx().thing + L" after 3 tries. Nothing was written.");
    con_.say(L"Try another USB port or cable, then run this program again.");
    return false;
}

bool App::save_backup(Session& s, const std::vector<Span>& plan, const std::wstring& prefix, SavedBackup& out) {
    uint64_t total = 0;
    for (const auto& p : plan) total += p.size();
    con_.say(L"");
    con_.say(L"Saving a backup of " + tx().backup_what + L" (" + std::to_wstring((total + 1023) / 1024) + L" KB)...");
    out.regions = take_backup(*s.dev, plan, rep_);
    const std::string id = s.dev->id();
    const std::wstring stem = prefix + (id.empty() ? L"" : L"-" + widen(id)) + L"-" + timestamp();
    con_.say(L"  Backup saved and checked (proven against the board; each file re-read from disk):");
    for (const auto& r : out.regions) {
        const std::wstring path = out_dir_ + L"\\" + backup_file_name(stem, r.span.start);
        std::string hash;
        if (!save_verified(path, r.data, hash)) {
            con_.say(L"Could not save the backup file " + path + L".");
            return false;
        }
        out.paths.push_back(path);
        con_.say(L"    " + path);
        con_.say("      " + hex_addr(r.span.start) + "-" + hex_addr(r.span.end) + ", SHA-256 " + hash);
    }
    return true;
}

void App::report_regions(const std::vector<RegionResult>& regions) {
    for (const auto& r : regions) {
        char s[256];
        if (r.ok) {
            std::snprintf(s, sizeof s, "  %-42s 0x%06X-0x%06X  matches (%s)", r.name.c_str(), r.start, r.end,
                          r.method.c_str());
        } else {
            std::snprintf(s, sizeof s, "  %-42s 0x%06X-0x%06X  DIFFERS at 0x%06X (%s)", r.name.c_str(), r.start,
                          r.end, r.first_bad, r.method.c_str());
        }
        con_.say(s);
    }
}

void App::fail_advice(const std::vector<std::wstring>& backup_paths) {
    con_.say(L"");
    if (!backup_paths.empty()) {
        con_.say(L"Your backup is safe in:");
        for (const auto& p : backup_paths) con_.say(L"  " + p);
    }
    con_.say(L"What to try:");
    con_.say(L"  1. Run this program again. Boot mode is built into the chip, not stored");
    con_.say(L"     in its flash, so " + tx().thing + L" can always be written again this way.");
    con_.say(L"  2. Use another USB port (on the PC itself) or another USB cable.");
    con_.say(L"  3. To put back what was there before, run this program and choose 2");
    con_.say(L"     (restore), or drag a backup .bin file onto this program.");
    if (!con_.log_path().empty()) con_.say(L"A log of this session is in " + con_.log_path());
}

void App::finish_device(Session& s) {
    try {
        s.dev->finish(rep_);
    } catch (const std::exception& e) {
        con_.log_only(std::string("finish failed: ") + e.what());
    }
}

int App::install() {
    if (!image_ok_) {
        con_.say(L"The firmware built into this program failed its own checks, so it will not be written.");
        return 1;
    }
    Session s;
    if (!open_session(s)) return 1;
    SavedBackup backup;
    try {
        if (!save_backup(s, board_->backup_plan(image_check_), widen(tx().file_prefix) + L"-backup", backup)) {
            con_.say(L"Nothing was written: this program never writes without a saved backup.");
            return 1;
        }
    } catch (const std::exception& e) {
        con_.say(std::string("Reading the board failed: ") + e.what());
        con_.say(L"Nothing was written.");
        fail_advice({});
        return 1;
    }
    con_.say(L"");
    con_.say(L"Writing the DS5Dongle firmware. Do not unplug " + tx().thing + L" or close this window");
    con_.say(L"until you see PASS or FAIL.");
    std::vector<RegionResult> regions;
    try {
        regions = install_image(*board_, *s.dev, image_, backup.regions, rep_);
    } catch (const std::exception& e) {
        con_.say(L"");
        con_.say(std::string("FAIL - writing did not finish: ") + e.what());
        fail_advice(backup.paths);
        return 1;
    }
    con_.say(L"");
    con_.say(L"Checking every region against what was written:");
    report_regions(regions);
    con_.say(L"");
    if (!all_ok(regions)) {
        con_.say(L"FAIL - " + tx().thing + L" does not hold exactly what was written.");
        fail_advice(backup.paths);
        return 1;
    }
    finish_device(s);
    con_.say(L"PASS - the DS5Dongle firmware is on " + tx().thing + L" and every region checks out.");
    con_.say(L"");
    con_.say(L"Next:");
    for (const auto& l : tx().next_steps) con_.say(l);
    con_.say(L"");
    con_.say(L"KEEP the backup file" + std::wstring(backup.paths.size() > 1 ? L"s" : L"") + L" - " +
             tx().keep_backup_why + L":");
    for (const auto& p : backup.paths) con_.say(L"  " + p);
    con_.say(L"To go back later, run this program and choose 2, or drag " +
             std::wstring(backup.paths.size() > 1 ? L"any of those files" : L"that file") + L" onto it.");
    return 0;
}

int App::restore(std::wstring path) {
    if (path.size() >= 2 && path.front() == L'"' && path.back() == L'"') path = path.substr(1, path.size() - 2);
    const auto files = find_backup_set(path);
    std::vector<BackupRegion> regions;
    con_.say(L"");
    con_.say(L"Restore this backup to " + tx().thing + L"?");
    for (const auto& f : files) {
        std::vector<uint8_t> data;
        if (!read_file(f.path, data)) {
            con_.say(L"Could not read " + f.path);
            return 1;
        }
        std::string why;
        if (data.empty() || !board_->restore_allowed(f.addr, data.size(), why)) {
            con_.say(L"This file cannot be restored: " + f.path);
            con_.say("  " + (why.empty() ? std::string("it is empty") : why));
            return 1;
        }
        const std::string hash = sha256_hex(data);
        switch (check_sidecar(f.path, hash)) {
            case Sidecar::Differs:
                con_.say(L"This file does not match its .sha256 record, so it may be damaged. Not restoring it:");
                con_.say(L"  " + f.path);
                return 1;
            case Sidecar::Matches:
                break;
            case Sidecar::Missing:
                con_.say(L"  (no .sha256 record next to " + file_name_of(f.path) + L"; it cannot be checked)");
                break;
        }
        con_.say(L"  File    : " + f.path);
        con_.say("  Range   : " + hex_addr(f.addr) + "-" + hex_addr(f.addr + static_cast<uint32_t>(data.size())) +
                 ", SHA-256 " + hash);
        regions.push_back({{"backup at " + hex_addr(f.addr), f.addr, f.addr + static_cast<uint32_t>(data.size())},
                           std::move(data)});
    }
    con_.say(tx().restore_warning);
    con_.wait_enter(L"Press Enter to continue, or close this window to cancel. ");
    if (con_.at_eof()) return 2;

    Session s;
    if (!open_session(s)) return 1;
    std::vector<Span> plan;
    for (const auto& r : regions) plan.push_back({"what the restore replaces", r.span.start, r.span.end});
    SavedBackup before;
    try {
        if (!save_backup(s, plan, widen(tx().file_prefix) + L"-before-restore", before)) {
            con_.say(L"Nothing was written: this program never writes without a saved backup.");
            return 1;
        }
    } catch (const std::exception& e) {
        con_.say(std::string("Reading the board failed: ") + e.what());
        con_.say(L"Nothing was written.");
        return 1;
    }
    con_.say(L"");
    con_.say(L"Writing the backup. Do not unplug " + tx().thing + L" or close this window until you");
    con_.say(L"see PASS or FAIL.");
    std::vector<RegionResult> results;
    try {
        results = restore_backup(*board_, *s.dev, regions, rep_);
    } catch (const std::exception& e) {
        con_.say(std::string("FAIL - writing did not finish: ") + e.what());
        fail_advice({path});
        return 1;
    }
    con_.say(L"");
    report_regions(results);
    con_.say(L"");
    if (!all_ok(results)) {
        con_.say(L"FAIL - " + tx().thing + L" does not hold exactly the backup.");
        fail_advice({path});
        return 1;
    }
    finish_device(s);
    con_.say(L"PASS - the backup is back on " + tx().thing + L" and every region checks out.");
    for (const auto& l : tx().after_other_job) con_.say(l);
    return 0;
}

int App::backup_only() {
    Session s;
    if (!open_session(s)) return 1;
    SavedBackup backup;
    try {
        if (!save_backup(s, board_->backup_plan(image_check_), widen(tx().file_prefix) + L"-backup", backup)) return 1;
    } catch (const std::exception& e) {
        con_.say(std::string("Reading the board failed: ") + e.what());
        return 1;
    }
    finish_device(s);
    con_.say(L"");
    con_.say(L"PASS - backup saved. Nothing was written to " + tx().thing + L".");
    for (const auto& l : tx().after_other_job) con_.say(l);
    return 0;
}

int App::finish(int code) {
    con_.log_only("exit code " + std::to_string(code));
    con_.say(L"");
    con_.wait_enter(L"Press Enter to close this window. ");
    return code;
}

int App::run(int argc, wchar_t** argv) {
    if (!board_) {
        std::fprintf(stderr, "this program was built for an unknown board (%s)\n", FLASHER_BOARD);
        return 1;
    }
    SetConsoleTitleW((L"DS5Dongle - " + tx().product + L" firmware installer").c_str());
    image_ = embedded_image();
    bool self_test = false;
    std::wstring restore_path;
    for (int i = 1; i < argc; ++i) {
        const std::wstring a = argv[i];
        if (a == L"--self-test") self_test = true;
        else if (a == L"--version") {
            con_.say(std::string(FLASHER_BOARD) + " " + FLASHER_FW_VERSION + " " + FLASHER_FW_COMMIT + " " +
                     FLASHER_IMAGE_SHA256);
            return 0;
        } else if (a == L"--port" && i + 1 < argc) forced_port_ = argv[++i];
        else if (a == L"--help" || a == L"/?") {
            con_.say(L"Double-click to run the guided installer for the " + tx().product + L".");
            con_.say(L"  <backup.bin>   restore that backup (or drag the file onto the program)");
            con_.say(L"  --port COMn    skip USB detection and use this port");
            con_.say(L"  --self-test    check the built-in firmware and run every step against a");
            con_.say(L"                 simulated board; opens no serial port, writes no file");
            con_.say(L"  --version      print the board, firmware version, commit and SHA-256");
            return 0;
        } else restore_path = a;
    }

    const std::string actual = image_.empty() ? std::string() : sha256_hex(image_);
    image_check_ = board_->check_image(image_);
    image_ok_ = !image_.empty() && actual == FLASHER_IMAGE_SHA256 && image_check_.ok;

    if (self_test) {
        banner();
        bool ok = !image_.empty() && actual == FLASHER_IMAGE_SHA256;
        con_.say(std::string(ok ? "  ok    " : "  FAIL  ") + "embedded image SHA-256 matches the build (" +
                 FLASHER_IMAGE_SHA256 + ")");
        if (ok) ok = run_self_test(*board_, image_, rep_);
        const auto ports = find_ports_by_usb_id(board_->usb_ids());
        con_.say("  info  matching serial ports present now (not opened): " + std::to_string(ports.size()));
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
        for (const auto& p : image_check_.problems) con_.say("  " + p);
    }
    con_.say(L"Files (backup and log) go to: " + out_dir_);
    con_.say(L"");
    if (!restore_path.empty()) return finish(restore(restore_path));

    for (const auto& l : tx().intro) con_.say(l);
    con_.say(L"It takes " + tx().time_estimate + L". Nothing is installed on this PC.");
    for (;;) {
        con_.say(L"");
        con_.say(L"What would you like to do?");
        con_.say(L"  1  Install the DS5Dongle firmware (recommended)");
        con_.say(L"  2  Put a backup back on " + tx().thing + L" (restore)");
        con_.say(L"  3  Only make a backup");
        con_.say(L"  Q  Quit");
        const std::wstring choice = con_.ask(L"Type 1, 2, 3 or Q and press Enter: ");
        if (con_.at_eof()) return 2;
        if (choice == L"1") return finish(install());
        if (choice == L"3") return finish(backup_only());
        if (choice == L"q" || choice == L"Q") return 2;
        if (choice == L"2") {
            con_.say(L"");
            con_.say(L"Drag a backup .bin file into this window (or type its full path), then");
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
