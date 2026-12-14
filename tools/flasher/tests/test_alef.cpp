// The Maple ESP32-S31 Alef back end: the ROM protocol's framing and
// refusals, reply parsing, the merged-image checks on a synthetic image, and
// whole sessions through the shared front end against the simulated ESP ROM
// (reset into download mode, sync, chip checks, backup, install, verify,
// restore, hard reset) including its faults and refusals. No serial port is
// opened.
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "alef_image.h"
#include "backup_files.h"
#include "check.h"
#include "esp_protocol.h"
#include "hash.h"
#include "operations.h"
#include "simulated_esp_rom.h"

namespace flasher::test {
namespace {

using namespace flasher::esp32s31;

void put16(std::vector<uint8_t>& v, size_t at, uint16_t x) {
    v[at] = static_cast<uint8_t>(x);
    v[at + 1] = static_cast<uint8_t>(x >> 8);
}
void put32(std::vector<uint8_t>& v, size_t at, uint32_t x) {
    for (int i = 0; i < 4; ++i) v[at + i] = static_cast<uint8_t>(x >> (8 * i));
}

struct Part {
    const char* label;
    uint8_t type, subtype;
    uint32_t offset, size;
};

const Part kParts[] = {
    {"nvs", 0x01, 0x02, layout::kNvs, layout::kNvsSize},
    {"phy_init", 0x01, 0x01, layout::kPhy, layout::kPhySize},
    {"factory", 0x00, 0x00, layout::kApp, layout::kAppSize},
    {"config", 0x01, 0x40, layout::kConfig, layout::kConfigSize},
    {"btstack", 0x01, 0x41, layout::kBtstack, layout::kBtstackSize},
};

// An ESP-IDF partition table page like gen_esp32part.py makes for
// partitions.csv: the entries, the MD5 entry, 0xFF.
std::vector<uint8_t> make_table(const std::vector<Part>& parts, bool with_md5 = true) {
    std::vector<uint8_t> t(layout::kPartitionTableMax, 0xFF);
    size_t off = 0;
    for (const auto& p : parts) {
        std::memset(&t[off], 0, 32);
        put16(t, off, 0x50AA);
        t[off + 2] = p.type;
        t[off + 3] = p.subtype;
        put32(t, off + 4, p.offset);
        put32(t, off + 8, p.size);
        std::memcpy(&t[off + 12], p.label, std::strlen(p.label));
        off += 32;
    }
    if (with_md5) {
        put16(t, off, 0xEBEB);
        const Md5 m = md5(std::span<const uint8_t>(t).subspan(0, off));
        std::memcpy(&t[off + 16], m.data(), 16);
    }
    return t;
}

// The 24-byte image header as the build writes it: e9, segments, DIO,
// 0x4F (16 MB, 80 MHz), ..., chip id 0x0020 at 12, hash appended.
void put_header(std::vector<uint8_t>& img, uint32_t at, uint8_t mode = kModeDio, uint8_t speed_size = 0x4F,
                uint16_t chip = kImageChipId) {
    img[at] = 0xE9;
    img[at + 1] = 3;
    img[at + 2] = mode;
    img[at + 3] = speed_size;
    for (uint32_t i = 4; i < 24; ++i) img[at + i] = 0;
    put16(img, at + 12, chip);
    img[at + 23] = 1;
}

std::vector<uint8_t> make_image(uint32_t app_len = 0x23456) {
    std::vector<uint8_t> img(layout::kApp + app_len, 0xFF);
    put_header(img, layout::kBootloader);
    for (uint32_t i = 24; i < 0x5000; ++i) img[layout::kBootloader + i] = static_cast<uint8_t>(i * 7);
    const auto t = make_table({std::begin(kParts), std::end(kParts)});
    std::copy(t.begin(), t.end(), img.begin() + layout::kPartitionTable);
    put_header(img, layout::kApp);
    for (uint32_t i = 24; i < app_len; ++i) img[layout::kApp + i] = static_cast<uint8_t>((i * 13) ^ (i >> 8));
    return img;
}

std::vector<uint8_t> old_flash() {
    std::vector<uint8_t> f(layout::kFlashSize);
    for (size_t i = 0; i < f.size(); ++i) f[i] = static_cast<uint8_t>((i * 29) ^ (i >> 10) ^ 0xA5);
    return f;
}

std::vector<uint8_t> payload_words(std::initializer_list<uint32_t> w) {
    std::vector<uint8_t> p;
    for (uint32_t x : w) put_le32(p, x);
    return p;
}

void test_packets() {
    std::vector<uint8_t> sync = {0x07, 0x07, 0x12, 0x20};
    sync.resize(36, 0x55);
    const auto pk = build_packet(kSync, sync);
    CHECK(pk.size() == 44);
    CHECK(pk[0] == 0x00 && pk[1] == 0x08 && pk[2] == 36 && pk[3] == 0);
    CHECK(pk[4] == 0 && pk[5] == 0 && pk[6] == 0 && pk[7] == 0);
    CHECK(std::equal(sync.begin(), sync.end(), pk.begin() + 8));

    CHECK(data_checksum({}) == 0xEF);
    const uint8_t d[] = {0x01, 0x02, 0xEF};
    CHECK(data_checksum(d) == (0xEF ^ 0x01 ^ 0x02 ^ 0xEF));

    // FLASH_DATA: size, seq, 0, 0, data; the checksum goes in the header.
    auto fd = payload_words({4, 7, 0, 0});
    fd.insert(fd.end(), {1, 2, 3, 4});
    const auto fdp = build_packet(kFlashData, fd, data_checksum(std::span(fd).subspan(16)));
    CHECK(fdp[1] == 0x03 && fdp[2] == 20 && fdp[4] == (0xEF ^ 1 ^ 2 ^ 3 ^ 4));

    // SLIP escapes both special bytes and round-trips through the decoder,
    // skipping a boot banner and noise around the packets.
    const std::vector<uint8_t> raw = {0x01, 0xC0, 0x02, 0xDB, 0x03};
    const auto enc = slip_encode(raw);
    CHECK(enc == (std::vector<uint8_t>{0xC0, 0x01, 0xDB, 0xDC, 0x02, 0xDB, 0xDD, 0x03, 0xC0}));
    SlipDecoder dec;
    const std::string banner = "ESP-ROM:esp32s31\r\nwaiting for download\r\n";
    dec.feed(reinterpret_cast<const uint8_t*>(banner.data()), banner.size());
    dec.feed(enc.data(), 4);
    dec.feed(enc.data() + 4, enc.size() - 4);
    const uint8_t noise[] = {'x', 'y'};
    dec.feed(noise, 2);
    dec.feed(enc.data(), enc.size());
    std::vector<uint8_t> got;
    CHECK(dec.next(got) && got == raw);
    CHECK(dec.next(got) && got == raw);
    CHECK(!dec.next(got));
    const uint8_t bad[] = {0xC0, 0x01, 0xDB, 0x55, 0xC0};
    dec.feed(bad, sizeof bad);
    CHECK(!dec.next(got) && dec.bad_escapes() == 1);
}

void test_refusals() {
    // eFuse/register writes, RAM code, FLASH_END, register reads, compressed
    // writes, stub-only commands: never sent.
    const uint8_t refused[] = {0x09, 0x05, 0x06, 0x07, 0x04, 0x0a, 0x10, 0x11, 0x12, 0xd0, 0xd1, 0xd2, 0xd3, 0x00, 0xFF};
    for (uint8_t c : refused) {
        CHECK(!command_allowed(c));
        CHECK(throws<ProtocolError>([&] { build_packet(c, {}); }));
    }
    // Encrypted FLASH_BEGIN.
    CHECK(throws<ProtocolError>([&] { build_packet(kFlashBegin, payload_words({0x1000, 4, 1024, 0, 1})); }));
    CHECK(!throws<ProtocolError>([&] { build_packet(kFlashBegin, payload_words({0x1000, 4, 1024, 0, 0})); }));
    CHECK(throws<ProtocolError>([&] { build_packet(kFlashBegin, payload_words({0x1000, 4, 1024, 0})); }));
    // Custom SPI pins.
    CHECK(throws<ProtocolError>([&] { build_packet(kSpiAttach, payload_words({0x12345, 0})); }));
    // A SYNC that is not the pattern.
    std::vector<uint8_t> sync = {0x07, 0x07, 0x12, 0x21};
    sync.resize(36, 0x55);
    CHECK(throws<ProtocolError>([&] { build_packet(kSync, sync); }));
    // Baud rates outside 9600-921600, or with the stub's second word.
    CHECK(throws<ProtocolError>([&] { build_packet(kChangeBaudrate, payload_words({2000000, 0})); }));
    CHECK(throws<ProtocolError>([&] { build_packet(kChangeBaudrate, payload_words({460800, 115200})); }));
    CHECK(!throws<ProtocolError>([&] { build_packet(kChangeBaudrate, payload_words({460800, 0})); }));
    // Reads longer than one ROM block.
    CHECK(throws<ProtocolError>([&] { build_packet(kReadFlashRom, payload_words({0, 65})); }));
    CHECK(throws<ProtocolError>([&] { build_packet(kReadFlashRom, payload_words({0, 0})); }));
    // FLASH_DATA whose size word disagrees with the data.
    auto fd = payload_words({8, 0, 0, 0});
    fd.insert(fd.end(), {1, 2, 3, 4});
    CHECK(throws<ProtocolError>([&] { build_packet(kFlashData, fd); }));
    CHECK(throws<ProtocolError>([&] { build_packet(kGetSecurityInfo, payload_words({0})); }));
}

std::vector<uint8_t> reply_packet(uint8_t cmd, const std::vector<uint8_t>& data, std::vector<uint8_t> status) {
    std::vector<uint8_t> pk = {0x01, cmd, 0, 0, 0x78, 0x56, 0x34, 0x12};
    const size_t size = data.size() + status.size();
    pk[2] = static_cast<uint8_t>(size);
    pk[3] = static_cast<uint8_t>(size >> 8);
    pk.insert(pk.end(), data.begin(), data.end());
    pk.insert(pk.end(), status.begin(), status.end());
    return pk;
}

void test_replies() {
    Response r;
    std::string err;
    const std::vector<uint8_t> data(64, 0xAB);
    CHECK(parse_response(reply_packet(kReadFlashRom, data, {0, 0, 0, 0}), 64, r, err));
    CHECK(r.command == kReadFlashRom && r.value == 0x12345678 && r.data == data && !r.failed);
    CHECK(parse_response(reply_packet(kReadFlashRom, data, {0, 0}), 64, r, err));
    CHECK(r.data == data && !r.failed);
    // A failure reply with no data.
    CHECK(parse_response(reply_packet(kReadFlashRom, {}, {1, 0x05, 0, 0}), 64, r, err));
    CHECK(r.failed == 1 && r.error == 0x05);
    // Success with the wrong amount of data is an error, not a short read.
    CHECK(!parse_response(reply_packet(kReadFlashRom, std::vector<uint8_t>(60, 0), {0, 0, 0, 0}), 64, r, err));
    CHECK(!parse_response(reply_packet(kReadFlashRom, std::vector<uint8_t>(10, 0), {0, 0, 0, 0}), 64, r, err));
    auto wrong_dir = reply_packet(kSync, {}, {0, 0, 0, 0});
    wrong_dir[0] = 0;
    CHECK(!parse_response(wrong_dir, 0, r, err));
    auto cut = reply_packet(kSync, {}, {0, 0, 0, 0});
    cut.pop_back();
    CHECK(!parse_response(cut, 0, r, err));
    CHECK(rom_error_text(0x07).find("CRC") != std::string::npos);

    // GET_SECURITY_INFO: flags, crypt count, key purposes, chip id, eco.
    std::vector<uint8_t> si(20, 0);
    si[0] = 0x05;  // secure boot + secure download
    si[4] = 0x01;
    si[12] = 32;
    si[16] = 1;
    SecurityInfo s;
    CHECK(parse_security_info(si, s, err));
    CHECK(s.chip_id == kChipIdEsp32s31 && s.eco_version == 1);
    CHECK(s.secure_boot() && s.secure_download() && s.flash_encryption());
    si[0] = 0;
    si[4] = 0;
    CHECK(parse_security_info(si, s, err) && !s.secure_boot() && !s.secure_download() && !s.flash_encryption());
    // The 12-byte form of chips that do not report an id is not this chip.
    CHECK(!parse_security_info(std::span(si).subspan(0, 12), s, err));

    Md5 m{};
    const std::string hex = "900150983cd24fb0d6963f7d28e17f72";
    CHECK(parse_md5_hex(std::span(reinterpret_cast<const uint8_t*>(hex.data()), hex.size()), m));
    CHECK(md5_hex(m) == hex);
    const std::string bad = "900150983cd24fb0d6963f7d28e17fzz";
    CHECK(!parse_md5_hex(std::span(reinterpret_cast<const uint8_t*>(bad.data()), bad.size()), m));
    CHECK(!parse_md5_hex(std::span(reinterpret_cast<const uint8_t*>(hex.data()), 16), m));
}

void test_image_checks() {
    const auto img = make_image();
    auto c = check_alef_image(img);
    CHECK(c.ok);
    for (const auto& p : c.problems) std::printf("    %s\n", p.c_str());
    CHECK(c.write_end == 0x34000);
    CHECK(c.keep.size() == 2 && c.keep[0].start == layout::kConfig && c.keep[1].end == layout::kPairingEnd);
    std::vector<EspPartition> parts;
    std::string err;
    CHECK(parse_partition_table(std::span(img).subspan(layout::kPartitionTable, layout::kPartitionTableMax), parts,
                                err) &&
          parts.size() == 5 && parts[4].label == "btstack");

    const auto board = make_alef_board();
    const auto plan = board->backup_plan(board->check_image(img));
    CHECK(plan.size() == 2 && plan[0].start == 0 && plan[0].end == 0x34000 && plan[1].start == layout::kConfig &&
          plan[1].end == layout::kPairingEnd);
    CHECK(board->install_limit() == layout::kConfig);

    auto bad = [&](auto&& mutate) {
        auto i = make_image();
        mutate(i);
        return !check_alef_image(i).ok;
    };
    CHECK(bad([](auto& i) { i[layout::kBootloader] = 0; }));                              // no header
    CHECK(bad([](auto& i) { i[layout::kBootloader + 2] = 0; }));                          // QIO, not DIO
    CHECK(bad([](auto& i) { i[layout::kBootloader + 3] = 0x4E; }));                       // not 80 MHz
    CHECK(bad([](auto& i) { i[layout::kBootloader + 3] = 0x3F; }));                       // 8 MB
    CHECK(bad([](auto& i) { put16(i, layout::kBootloader + 12, 9); }));                   // S3 bootloader
    CHECK(bad([](auto& i) { i[layout::kPartitionTable + 40] ^= 1; }));                    // MD5 wrong
    CHECK(bad([](auto& i) { i[layout::kApp] = 0; }));                                     // no app header
    CHECK(bad([](auto& i) { put16(i, layout::kApp + 12, 0x0D); }));                       // app for another chip
    CHECK(bad([](auto& i) {                                                                // no MD5 entry
        const auto t = make_table({std::begin(kParts), std::end(kParts)}, false);
        std::copy(t.begin(), t.end(), i.begin() + layout::kPartitionTable);
    }));
    CHECK(bad([](auto& i) {  // btstack moved
        std::vector<Part> p(std::begin(kParts), std::end(kParts));
        p[4].offset = 0x420000;
        const auto t = make_table(p);
        std::copy(t.begin(), t.end(), i.begin() + layout::kPartitionTable);
    }));
    // An app that would erase into the settings and pairings.
    CHECK(!check_alef_image(make_image(layout::kConfig - layout::kApp + 1)).ok);
    CHECK(check_alef_image(make_image(layout::kConfig - layout::kApp)).ok);
    // Nothing after the partition table.
    CHECK(!check_alef_image(std::span(img).subspan(0, layout::kApp)).ok);

    std::string why;
    CHECK(board->restore_allowed(0, 0x34000, why));
    CHECK(board->restore_allowed(layout::kConfig, 0x5000, why));
    CHECK(!board->restore_allowed(0x100, 0x1000, why));
    CHECK(!board->restore_allowed(0, 0x1001, why));
    CHECK(!board->restore_allowed(layout::kFlashSize - 0x1000, 0x2000, why));
}

// One whole install, hard reset, reconnect and restore.
void full_flow(const EspSimOptions& o, bool expect_md5) {
    NullReporter rep;
    const auto board = make_alef_board();
    const auto img = make_image();
    const auto check = board->check_image(img);
    const auto original = old_flash();
    SimulatedEspRom sim(original, o);
    auto dev = board->connect(sim, rep);
    CHECK(sim.in_download_mode());
    CHECK(sim.chip_baud() == 460800);
    CHECK(sim.count(kSpiAttach) == 1 && sim.count(kSpiSetParams) == 1);
    CHECK(dev->flash_size() == layout::kFlashSize);
    CHECK(dev->flash_md5(0, 0x1000).has_value() == expect_md5);

    const auto backup = take_backup(*dev, board->backup_plan(check), rep);
    CHECK(backup.size() == 2);
    CHECK(backup[0].data == std::vector<uint8_t>(original.begin(), original.begin() + check.write_end));
    CHECK(backup[1].data == std::vector<uint8_t>(original.begin() + layout::kConfig,
                                                 original.begin() + layout::kPairingEnd));

    const auto regions = install_image(*board, *dev, img, backup, rep);
    CHECK(all_ok(regions));
    bool kept = false;
    for (const auto& r : regions) {
        if (r.start == layout::kConfig && r.ok) kept = true;
        if (expect_md5) CHECK(r.method == "ROM MD5");
    }
    CHECK(kept);
    CHECK(sim.touched_begin() == 0 && sim.touched_end() == check.write_end);
    CHECK(std::equal(img.begin(), img.end(), sim.flash().begin()));
    CHECK(std::all_of(sim.flash().begin() + img.size(), sim.flash().begin() + check.write_end,
                      [](uint8_t b) { return b == 0xFF; }));
    CHECK(std::equal(original.begin() + check.write_end, original.end(), sim.flash().begin() + check.write_end));
    // The window closed when install_image returned.
    const std::vector<uint8_t> sector(0x1000, 0);
    CHECK(throws<FlashError>([&] { dev->program(0, sector, {}); }));

    CHECK(sim.app_starts() == 0);
    dev->finish(rep);
    CHECK(sim.app_starts() == 1 && !sim.in_download_mode());

    // Back into the ROM, and the old contents back.
    auto dev2 = board->connect(sim, rep);
    CHECK(all_ok(restore_backup(*board, *dev2, backup, rep)));
    CHECK(sim.flash() == original);
    dev2->finish(rep);
    CHECK(sim.app_starts() == 2);
    CHECK(sim.unknown_commands() == 0 && sim.bad_frames() == 0 && sim.refused_commands_seen() == 0);
}

void test_sessions() {
    {  // Every fault the self-test injects, plus a lost FLASH_DATA reply (the
       // block is sent again with the same sequence number).
        EspSimOptions o;
        o.failed_resets = 2;
        o.corrupt_read_at = 5;
        o.drop_reply_at = 40;
        o.drop_data_reply_at = 3;
        full_flow(o, true);
    }
    {  // A ROM that refuses SPI_FLASH_MD5: backup by reading twice, verify by
       // reading back.
        EspSimOptions o;
        o.md5_supported = false;
        o.corrupt_read_at = 7;
        full_flow(o, false);
    }
    {  // Replies with 2 status bytes.
        EspSimOptions o;
        o.status_bytes = 2;
        full_flow(o, true);
    }

    NullReporter rep;
    const auto board = make_alef_board();
    const auto original = old_flash();
    auto refused = [&](EspSimOptions o) {
        SimulatedEspRom sim(original, o);
        const bool r = throws<RefusedError>([&] { board->connect(sim, rep); });
        return r && sim.touched_end() == sim.touched_begin() && sim.flash() == original &&
               sim.refused_commands_seen() == 0;
    };
    EspSimOptions o;
    o.chip_id = 9;  // ESP32-S3
    CHECK(refused(o));
    o = {};
    o.security_flags = 1;  // secure boot
    CHECK(refused(o));
    o = {};
    o.security_flags = 4;  // secure download mode
    CHECK(refused(o));
    o = {};
    o.flash_crypt_cnt = 1;  // flash encryption
    CHECK(refused(o));
    o = {};
    o.read_supported = false;  // cannot back up: refused before any write
    CHECK(refused(o));

    {  // Never reaches download mode.
        EspSimOptions n;
        n.failed_resets = 1000;
        SimulatedEspRom sim(original, n);
        CHECK(throws<HandshakeError>([&] { board->connect(sim, rep); }));
    }
    {  // Three missed resets still connect (four rounds, alternating holds).
        EspSimOptions n;
        n.failed_resets = 3;
        SimulatedEspRom sim(original, n);
        CHECK(!throws<FlashError>([&] { board->connect(sim, rep); }));
    }
    {  // The write window, and refusals of install_image itself.
        SimulatedEspRom sim(original);
        auto dev = board->connect(sim, rep);
        const std::vector<uint8_t> d(0x1000, 0);
        CHECK(throws<FlashError>([&] { dev->program(0, d, {}); }));
        dev->set_write_window(0, 0x1000);
        CHECK(throws<FlashError>([&] { dev->program(0x1000, d, {}); }));
        CHECK(throws<FlashError>([&] { dev->program(0x800, d, {}); }));
        dev->set_write_window(0, 0);
        CHECK(sim.count(kFlashBegin) == 0 && sim.count(kFlashData) == 0);

        const auto img = make_image();
        auto bad = img;
        bad[layout::kBootloader + 2] = 0;
        const auto check = board->check_image(img);
        const std::vector<BackupRegion> full = {
            {{"w", 0, check.write_end},
             std::vector<uint8_t>(original.begin(), original.begin() + check.write_end)},
            {{"k", layout::kConfig, layout::kPairingEnd},
             std::vector<uint8_t>(original.begin() + layout::kConfig, original.begin() + layout::kPairingEnd)}};
        CHECK(throws<RefusedError>([&] { install_image(*board, *dev, bad, full, rep); }));
        // A backup without the settings and pairings.
        const std::vector<BackupRegion> no_keep(full.begin(), full.begin() + 1);
        CHECK(throws<RefusedError>([&] { install_image(*board, *dev, img, no_keep, rep); }));
        // A backup that does not cover the write.
        const std::vector<BackupRegion> no_write(full.begin() + 1, full.end());
        CHECK(throws<RefusedError>([&] { install_image(*board, *dev, img, no_write, rep); }));
        // A restore region off a sector boundary.
        const std::vector<BackupRegion> odd = {{{"odd", 0x100, 0x1100}, std::vector<uint8_t>(0x1000, 0)}};
        CHECK(throws<RefusedError>([&] { restore_backup(*board, *dev, odd, rep); }));
        CHECK(sim.count(kFlashBegin) == 0 && sim.count(kFlashData) == 0 && sim.flash() == original);
    }
    {  // Through Board::simulate with the self-test's faults.
        auto sim = board->simulate(original, SimFaults{1, 5, 40});
        auto dev = board->connect(*sim, rep);
        CHECK(dev->read(layout::kConfig, 0x100, {}) ==
              std::vector<uint8_t>(original.begin() + layout::kConfig, original.begin() + layout::kConfig + 0x100));
    }
}

// The settings reset: a 4 KB file of 0xFF named alef-reset-settings-at-0x410000.bin,
// dropped on the flasher, is restored like any backup file. It erases the config
// partition (the firmware then loads its defaults: Wake off) and leaves the
// pairings, the firmware and everything else as they were.
void test_settings_reset_file() {
    std::wstring stem;
    uint32_t addr = 0;
    CHECK(parse_backup_file_name(L"alef-reset-settings-at-0x410000.bin", stem, addr));
    CHECK(stem == L"alef-reset-settings" && addr == layout::kConfig);

    NullReporter rep;
    const auto board = make_alef_board();
    std::string why;
    CHECK(board->restore_allowed(layout::kConfig, layout::kConfigSize, why));

    const auto original = old_flash();
    SimulatedEspRom sim(original, EspSimOptions{});
    auto dev = board->connect(sim, rep);
    const std::vector<BackupRegion> reset = {
        {{"settings reset", layout::kConfig, layout::kConfig + layout::kConfigSize},
         std::vector<uint8_t>(layout::kConfigSize, 0xFF)}};
    CHECK(all_ok(restore_backup(*board, *dev, reset, rep)));
    CHECK(sim.touched_begin() == layout::kConfig && sim.touched_end() == layout::kConfig + layout::kConfigSize);
    CHECK(std::all_of(sim.flash().begin() + layout::kConfig, sim.flash().begin() + layout::kConfig + layout::kConfigSize,
                      [](uint8_t b) { return b == 0xFF; }));
    CHECK(std::equal(original.begin(), original.begin() + layout::kConfig, sim.flash().begin()));
    CHECK(std::equal(original.begin() + layout::kConfig + layout::kConfigSize, original.end(),
                     sim.flash().begin() + layout::kConfig + layout::kConfigSize));
    dev->finish(rep);
    CHECK(sim.app_starts() == 1);
    CHECK(sim.unknown_commands() == 0 && sim.bad_frames() == 0 && sim.refused_commands_seen() == 0);
}

}  // namespace

void run_alef_tests() {
    run("alef: packets and SLIP", test_packets);
    run("alef: refusals", test_refusals);
    run("alef: replies, security info, MD5", test_replies);
    run("alef: image checks", test_image_checks);
    run("alef: sessions", test_sessions);
    run("alef: settings reset file", test_settings_reset_file);
}

}  // namespace flasher::test
