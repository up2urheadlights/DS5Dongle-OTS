// The shared front end against a fake device and a fake board: layout
// splitting, backup coverage, backup file names and sets, the two ways a
// backup is proven, the two ways a write is verified, and the refusals in
// install_image() and restore_backup() that hold for every board.
#include <windows.h>

#include <cstring>
#include <filesystem>
#include <fstream>

#include "backup_files.h"
#include "check.h"
#include "hash.h"
#include "operations.h"
#include "self_test.h"
#include "serial_port.h"

namespace flasher::test {
namespace {

// 64 KB of flash in memory. Optionally answers MD5, and can return a
// corrupted read or a lying hash.
class FakeDevice : public Device {
public:
    explicit FakeDevice(std::vector<uint8_t> f, bool hashes) : flash_(std::move(f)), hashes_(hashes) {}
    std::string id() const override { return "fake"; }
    uint32_t flash_size() const override { return static_cast<uint32_t>(flash_.size()); }
    std::vector<uint8_t> read(uint32_t addr, uint32_t len, const Progress& p) override {
        ++reads;
        std::vector<uint8_t> d(flash_.begin() + addr, flash_.begin() + addr + len);
        if (corrupt_reads > 0 && !d.empty()) {
            --corrupt_reads;
            d[d.size() / 3] ^= static_cast<uint8_t>(corrupt_reads + 1);  // differs every time
        }
        if (p) p(len, len);
        return d;
    }
    std::optional<Md5> flash_md5(uint32_t addr, uint32_t len) override {
        if (!hashes_) return std::nullopt;
        ++hash_calls;
        Md5 m = md5(std::span<const uint8_t>(flash_).subspan(addr, len));
        if (lying_hash) m[0] ^= 1;
        return m;
    }
    void set_write_window(uint32_t b, uint32_t e) override {
        wb_ = b;
        we_ = e;
    }
    void program(uint32_t addr, std::span<const uint8_t> data, const Progress&) override {
        if (addr < wb_ || addr + data.size() > we_) throw RefusedError("outside the window");
        std::copy(data.begin(), data.end(), flash_.begin() + addr);
        ++programs;
    }
    void finish(Reporter&) override { ++finishes; }

    std::vector<uint8_t> flash_;
    bool hashes_;
    int corrupt_reads = 0;
    bool lying_hash = false;
    int reads = 0, hash_calls = 0, programs = 0, finishes = 0;
    uint32_t wb_ = 0, we_ = 0;
};

// A board whose image is accepted when its first byte is 0xAA; writes must end
// by 0x8000; 0xC000-0xD000 is kept.
class FakeBoard : public Board {
public:
    const BoardText& text() const override { return text_; }
    std::string id() const override { return "fake"; }
    uint32_t flash_size() const override { return 0x10000; }
    uint32_t install_limit() const override { return 0x8000; }
    std::vector<Span> layout() const override {
        return {{"boot", 0, 0x1000}, {"app", 0x1000, 0x8000}, {"data", 0xC000, 0xD000}};
    }
    ImageCheck check_image(std::span<const uint8_t> image) const override {
        ImageCheck c;
        c.ok = !image.empty() && image[0] == 0xAA;
        c.size = static_cast<uint32_t>(image.size());
        c.write_end = (c.size + 0xFFF) / 0x1000 * 0x1000;
        if (!c.ok) c.problems.push_back("bad");
        c.keep.push_back({"data", 0xC000, 0xD000});
        return c;
    }
    std::vector<Span> backup_plan(const ImageCheck& c) const override {
        return {{"write", 0, c.write_end}, {"data", 0xC000, 0xD000}};
    }
    bool restore_allowed(uint32_t addr, size_t len, std::string& why) const override {
        why = "not aligned";
        return addr % 0x1000 == 0 && len % 0x1000 == 0;
    }
    std::vector<UsbId> usb_ids() const override { return {}; }
    uint32_t open_baud() const override { return 115200; }
    bool resets_into_app() const override { return false; }
    std::unique_ptr<Device> connect(Transport&, Reporter&) const override { return nullptr; }
    std::unique_ptr<SimulatedChip> simulate(std::vector<uint8_t>, const SimFaults&) const override { return nullptr; }

private:
    BoardText text_;
};

std::vector<uint8_t> image_of(uint32_t len) {
    std::vector<uint8_t> v(len);
    for (uint32_t i = 0; i < len; ++i) v[i] = static_cast<uint8_t>(i * 7 + 3);
    v[0] = 0xAA;
    return v;
}

void test_hashes() {
    const uint8_t abc[] = {'a', 'b', 'c'};
    CHECK(sha256_hex(abc) == "BA7816BF8F01CFEA414140DE5DAE2223B00361A396177A9CB410FF61F20015AD");
    CHECK(md5_hex(md5(abc)) == "900150983cd24fb0d6963f7d28e17f72");
    CHECK(md5_hex(md5({})) == "d41d8cd98f00b204e9800998ecf8427e");
}

void test_port_match() {
    CHECK(hardware_id_matches(L"USB\\VID_349B&PID_6160&REV_0100", {0x349B, 0x6160}));
    CHECK(hardware_id_matches(L"usb\\vid_349b&pid_6160", {0x349B, 0x6160}));
    CHECK(!hardware_id_matches(L"USB\\VID_1234&PID_6160", {0x349B, 0x6160}));
    CHECK(!hardware_id_matches(L"USB\\VID_349B&PID_6161", {0x349B, 0x6160}));
    CHECK(hardware_id_matches(L"USB\\VID_1A86&PID_55D3&REV_0445", {0x1A86, 0x55D3}));
    CHECK(!hardware_id_matches(L"USB\\VID_1A86&PID_7523", {0x1A86, 0x55D3}));
}

void test_padding_and_layout() {
    CHECK(pad_to_sector(std::vector<uint8_t>(0x1001, 0)).size() == 0x2000);
    CHECK(pad_to_sector(std::vector<uint8_t>(0x1001, 0)).back() == 0xFF);
    CHECK(pad_to_sector(std::vector<uint8_t>(0x1000, 0)).size() == 0x1000);
    FakeBoard b;
    auto s = split_by_layout(b.layout(), 0x800, 0x9000, "gap");
    CHECK(s.size() == 3);
    CHECK(s[0].name == "boot" && s[0].start == 0x800 && s[0].end == 0x1000);
    CHECK(s[1].name == "app" && s[1].end == 0x8000);
    CHECK(s[2].name == "gap" && s[2].start == 0x8000 && s[2].end == 0x9000);
    s = split_by_layout(b.layout(), 0xC000, 0xD000, "x");
    CHECK(s.size() == 1 && s[0].name == "data");
    CHECK(split_by_layout(b.layout(), 5, 5, "x").empty());
}

void test_backup_bytes() {
    std::vector<BackupRegion> b = {{{"a", 0, 0x100}, std::vector<uint8_t>(0x100, 1)},
                                   {{"b", 0x1000, 0x1100}, std::vector<uint8_t>(0x100, 2)}};
    CHECK(backup_bytes(b, 0x10, 0x20).size() == 0x10 && backup_bytes(b, 0x10, 0x20)[0] == 1);
    CHECK(backup_bytes(b, 0x1000, 0x1100).size() == 0x100 && backup_bytes(b, 0x1000, 0x1100)[0] == 2);
    CHECK(backup_bytes(b, 0xF0, 0x110).empty());   // runs past region a
    CHECK(backup_bytes(b, 0x200, 0x300).empty());  // not backed up
}

void test_file_names() {
    CHECK(backup_file_name(L"alef-backup-20261211-120000", 0) == L"alef-backup-20261211-120000.bin");
    CHECK(backup_file_name(L"alef-backup-20261211-120000", 0x410000) == L"alef-backup-20261211-120000-at-0x410000.bin");
    std::wstring stem;
    uint32_t addr = 1;
    CHECK(parse_backup_file_name(L"alef-backup-20261211-120000-at-0x410000.bin", stem, addr));
    CHECK(stem == L"alef-backup-20261211-120000" && addr == 0x410000);
    CHECK(parse_backup_file_name(L"haute-backup-7488a8697909-20261117-101010.BIN", stem, addr));
    CHECK(stem == L"haute-backup-7488a8697909-20261117-101010" && addr == 0);
    CHECK(parse_backup_file_name(L"x-at-0xZZ.bin", stem, addr) && stem == L"x-at-0xZZ" && addr == 0);
    CHECK(!parse_backup_file_name(L"notes.txt", stem, addr));
}

void test_backup_set_on_disk() {
    wchar_t tmp[MAX_PATH];
    GetTempPathW(MAX_PATH, tmp);
    const std::wstring dir = std::wstring(tmp) + L"ds5-flasher-test-" + std::to_wstring(GetCurrentProcessId());
    std::filesystem::create_directories(dir);
    const std::vector<uint8_t> a(0x2000, 0x11), b(0x1000, 0x22);
    std::string ha, hb;
    CHECK(save_verified(dir + L"\\alef-backup-1.bin", a, ha));
    CHECK(save_verified(dir + L"\\alef-backup-1-at-0x410000.bin", b, hb));
    CHECK(save_verified(dir + L"\\alef-backup-2.bin", b, hb));  // another set
    const auto set = find_backup_set(dir + L"\\alef-backup-1-at-0x410000.bin");
    CHECK(set.size() == 2);
    if (set.size() == 2) {
        CHECK(set[0].addr == 0 && file_name_of(set[0].path) == L"alef-backup-1.bin");
        CHECK(set[1].addr == 0x410000);
    }
    CHECK(check_sidecar(dir + L"\\alef-backup-1.bin", ha) == Sidecar::Matches);
    CHECK(check_sidecar(dir + L"\\alef-backup-1.bin", hb) == Sidecar::Differs);
    CHECK(check_sidecar(dir + L"\\none.bin", ha) == Sidecar::Missing);
    std::error_code ec;
    std::filesystem::remove_all(dir, ec);  // only what this test made
}

void test_read_verified() {
    NullReporter rep;
    std::vector<uint8_t> f(0x30000);
    for (size_t i = 0; i < f.size(); ++i) f[i] = static_cast<uint8_t>(i ^ (i >> 9));
    {  // With a ROM hash: one read per 64 KB piece; a corrupted read is redone.
        FakeDevice d(f, true);
        d.corrupt_reads = 1;
        const auto got = read_verified(d, {"x", 0x1000, 0x25000}, rep);
        CHECK(got.size() == 0x24000 && std::equal(got.begin(), got.end(), f.begin() + 0x1000));
        CHECK(d.reads == 4);  // 3 pieces + 1 repeat
    }
    {  // Without: whole range until two reads agree.
        FakeDevice d(f, false);
        d.corrupt_reads = 1;
        const auto got = read_verified(d, {"x", 0, 0x30000}, rep);
        CHECK(got == f);
        CHECK(d.reads == 3);
    }
    {  // A hash that never matches what is read: refused, never "proven".
        FakeDevice d(f, true);
        d.lying_hash = true;
        CHECK(throws<FlashError>([&] { read_verified(d, {"x", 0, 0x1000}, rep); }));
    }
    {  // Reads that never agree.
        FakeDevice d(f, false);
        d.corrupt_reads = 100;
        CHECK(throws<FlashError>([&] { read_verified(d, {"x", 0, 0x1000}, rep); }));
    }
}

void test_verify_regions() {
    NullReporter rep;
    std::vector<uint8_t> f(0x10000, 0x5A);
    const std::vector<uint8_t> want(0x1000, 0x5A);
    {
        FakeDevice d(f, true);
        auto r = verify_regions(d, {{{"a", 0, 0x1000}, want}}, rep);
        CHECK(all_ok(r) && r[0].method == "ROM MD5" && d.reads == 0);
        d.flash_[0x234] = 0;
        r = verify_regions(d, {{{"a", 0, 0x1000}, want}}, rep);
        CHECK(!all_ok(r) && r[0].first_bad == 0x234);
    }
    {  // The ROM's hash disagrees although the bytes match: FAIL, not PASS.
        FakeDevice d(f, true);
        d.lying_hash = true;
        auto r = verify_regions(d, {{{"a", 0, 0x1000}, want}}, rep);
        CHECK(!all_ok(r));
    }
    {  // No hash: adjacent ranges read back in one pass.
        FakeDevice d(f, false);
        auto r = verify_regions(d, {{{"a", 0, 0x1000}, want}, {{"b", 0x1000, 0x2000}, want}}, rep);
        CHECK(all_ok(r) && d.reads == 1 && r[1].method == "read back");
        d.flash_[0x1FFF] = 0;
        r = verify_regions(d, {{{"a", 0, 0x1000}, want}, {{"b", 0x1000, 0x2000}, want}}, rep);
        CHECK(r[0].ok && !r[1].ok && r[1].first_bad == 0x1FFF);
    }
    {  // Expected bytes of the wrong length never pass.
        FakeDevice d(f, false);
        auto r = verify_regions(d, {{{"a", 0, 0x1000}, std::span<const uint8_t>(want).subspan(0, 10)}}, rep);
        CHECK(!all_ok(r));
    }
}

void test_install_refusals() {
    NullReporter rep;
    FakeBoard b;
    const auto original = fake_original_flash(0x10000);
    {  // The normal case: writes exactly [0, write_end), keeps the rest.
        FakeDevice d(original, true);
        const auto img = image_of(0x2345);
        const auto backup = take_backup(d, b.backup_plan(b.check_image(img)), rep);
        const auto r = install_image(b, d, img, backup, rep);
        CHECK(all_ok(r));
        CHECK(std::equal(img.begin(), img.end(), d.flash_.begin()));
        CHECK(std::equal(original.begin() + 0x3000, original.end(), d.flash_.begin() + 0x3000));
        CHECK(d.wb_ == 0 && d.we_ == 0);  // window closed again
        CHECK(restore_backup(b, d, backup, rep).size() > 0 && d.flash_ == original);
    }
    {  // Image the board rejects; image reaching the install limit; no backup.
        FakeDevice d(original, true);
        auto bad = image_of(0x100);
        bad[0] = 0;
        const auto backup = take_backup(d, {{"w", 0, 0x9000}, {"data", 0xC000, 0xD000}}, rep);
        CHECK(throws<RefusedError>([&] { install_image(b, d, bad, backup, rep); }));
        CHECK(throws<RefusedError>([&] { install_image(b, d, image_of(0x8001), backup, rep); }));
        CHECK(throws<RefusedError>([&] { install_image(b, d, image_of(0x100), {}, rep); }));
        const std::vector<BackupRegion> no_keep = {backup[0]};
        CHECK(throws<RefusedError>([&] { install_image(b, d, image_of(0x100), no_keep, rep); }));
        CHECK(d.programs == 0 && d.flash_ == original);
    }
    {  // Restore: every region checked before any is written.
        FakeDevice d(original, false);
        std::vector<BackupRegion> regions = {{{"ok", 0, 0x1000}, std::vector<uint8_t>(0x1000, 1)},
                                             {{"odd", 0x2000, 0x2010}, std::vector<uint8_t>(0x10, 1)}};
        CHECK(throws<RefusedError>([&] { restore_backup(b, d, regions, rep); }));
        CHECK(throws<RefusedError>([&] { restore_backup(b, d, {}, rep); }));
        CHECK(d.programs == 0);
    }
}

}  // namespace

void run_common_tests() {
    run("hashes", test_hashes);
    run("port match", test_port_match);
    run("padding and layout split", test_padding_and_layout);
    run("backup coverage", test_backup_bytes);
    run("backup file names", test_file_names);
    run("backup sets on disk", test_backup_set_on_disk);
    run("read_verified", test_read_verified);
    run("verify_regions", test_verify_regions);
    run("install and restore refusals", test_install_refusals);
}

}  // namespace flasher::test
