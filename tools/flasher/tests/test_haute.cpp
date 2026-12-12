// The Haute42 Adapter 4DS back end: protocol framing and checksums, boot info
// parsing against the adapter's measured reply, the image checks, and whole
// sessions through the shared front end against the simulated BL616 ROM
// (including the refusals). No serial port is opened.
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "check.h"
#include "haute_image.h"
#include "isp_protocol.h"
#include "operations.h"
#include "rom_client.h"
#include "simulated_rom.h"

namespace flasher::test {
namespace {

using namespace flasher::bl616;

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
    const uint8_t refused[] = {0x40, 0x41, 0x42, 0x43, 0x80, 0x81, 0x3C, 0x22, 0x11, 0x1A, 0x33, 0x3F, 0x00, 0x55};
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
    // Reset is allowed only bare.
    CHECK(build_frame(kReset, {}) == (std::vector<uint8_t>{0x21, 0x00, 0x00, 0x00}));
    const std::vector<uint8_t> one{0};
    CHECK(throws<ProtocolError>([&] { build_frame(kReset, one); }));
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
    CHECK(b.flash_pin == 0x02);                // log: "Get flash pin cfg from bootinfo: 0x02"
    CHECK(b.chip_id_hex() == "7488a8697909");  // log: "chip id is 7488a8697909"
    CHECK(b.is_a0);
    CHECK(b.sign_type == 0 && b.encrypt_type == 0);
    CHECK(flash_set_word(b.flash_pin) == 0x01014102u);  // log: "Set flash cfg to 1014102"
    CHECK(!parse_boot_info(std::span(d, 10), b, err));

    CHECK(flash_size_from_capacity(0x16) == 0x400000);  // log: c86016 -> 0x00400000
    CHECK(flash_size_from_capacity(0x15) == 0x200000);
    CHECK(flash_size_from_capacity(0) == 0);
    CHECK(default_flash_para().size() == 84 && default_flash_para()[13] == 0xC8);

    const uint8_t digits[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(crc32(digits) == 0xCBF43926u);
}

void test_image_checks() {
    auto img = make_image();
    auto r = check_merged_image(img);
    CHECK(r.ok);
    CHECK(r.padded_end == 0x23000);
    CHECK(r.partitions.size() == 3);
    const auto board = make_haute_board();
    const auto c = board->check_image(img);
    CHECK(c.ok && c.write_end == 0x23000 && c.keep.size() == 1 && c.keep[0].start == 0x23000 &&
          c.keep[0].end == layout::kFlashSize);
    CHECK(board->backup_plan(c).size() == 1 && board->backup_plan(c)[0].size() == layout::kFlashSize);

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
    CHECK(board->restore_allowed(0, layout::kFlashSize, err));
    CHECK(!board->restore_allowed(0, layout::kFlashSize - 1, err));
    CHECK(!board->restore_allowed(0x1000, layout::kFlashSize, err));
}

void test_sessions() {
    NullReporter rep;
    const auto board = make_haute_board();
    const auto img = make_image();
    const auto padded_end = check_merged_image(img).padded_end;
    const auto original = vendor_flash();

    {  // Normal flash, with every fault the self-test injects, and more.
        SimOptions o;
        o.fail_handshakes = 2;
        o.corrupt_read_at = 3;
        o.drop_reply_at = 25;
        SimulatedRom sim(original, o);
        auto dev = board->connect(sim, rep);
        CHECK(dev->flash_size() == layout::kFlashSize);
        CHECK(dev->id() == "7488a8697909");
        CHECK(sim.count(kFlashSetPara) == 2);
        CHECK(sim.count(kMemoryWrite) == 1);
        const auto backup = take_backup(*dev, board->backup_plan(board->check_image(img)), rep);
        CHECK(backup.size() == 1 && backup[0].data == original);
        const auto regions = install_image(*board, *dev, img, backup, rep);
        CHECK(all_ok(regions));
        CHECK(regions.size() == 5);  // boot2, both tables, firmware, rest unchanged
        CHECK(sim.touched_begin() == 0 && sim.touched_end() == padded_end);
        CHECK(std::equal(original.begin() + padded_end, original.end(), sim.flash().begin() + padded_end));
        CHECK(std::equal(img.begin(), img.end(), sim.flash().begin()));
        CHECK(sim.count(kFlashErase) == 1);
        CHECK(sim.unknown_commands() == 0 && sim.bad_frames() == 0 && sim.refused_commands_seen() == 0);
        // The write window closed when install_image returned.
        const std::vector<uint8_t> sector(0x1000, 0);
        CHECK(throws<FlashError>([&] { dev->program(0, sector, {}); }));
        // Restore the backup.
        CHECK(all_ok(restore_backup(*board, *dev, backup, rep)));
        CHECK(sim.flash() == original);
    }
    {  // Erase/write refused outside the window; nothing reaches the ROM.
        SimulatedRom sim(original);
        auto dev = board->connect(sim, rep);
        const std::vector<uint8_t> d(0x1000, 0);
        CHECK(throws<FlashError>([&] { dev->program(0, d, {}); }));
        dev->set_write_window(0, 0x1000);
        CHECK(throws<FlashError>([&] { dev->program(0x1000, d, {}); }));
        CHECK(sim.count(kFlashErase) == 0 && sim.count(kFlashWrite) == 0);
        CHECK(sim.flash() == original);
    }
    {  // Secure boot: refused before anything is written.
        SimOptions o;
        o.secure_boot = true;
        SimulatedRom sim(original, o);
        CHECK(throws<RefusedError>([&] { board->connect(sim, rep); }));
        CHECK(sim.flash() == original);
    }
    {  // A 2 MB flash is not this adapter.
        SimOptions o;
        o.capacity_id = 0x15;
        SimulatedRom sim(original, o);
        CHECK(throws<RefusedError>([&] { board->connect(sim, rep); }));
    }
    {  // No handshake at all.
        SimOptions o;
        o.fail_handshakes = 1000;
        SimulatedRom sim(original, o);
        CHECK(throws<HandshakeError>([&] { board->connect(sim, rep); }));
    }
    {  // A bad image or a short backup is refused by install_image itself.
        SimulatedRom sim(original);
        auto dev = board->connect(sim, rep);
        auto bad = img;
        bad[layout::kPartition2 + 30] ^= 1;
        const std::vector<BackupRegion> full = {{{"whole flash", 0, layout::kFlashSize}, original}};
        CHECK(throws<RefusedError>([&] { install_image(*board, *dev, bad, full, rep); }));
        const std::vector<BackupRegion> part = {{{"part", 0, 0x10}, std::vector<uint8_t>(original.begin(), original.begin() + 0x10)}};
        CHECK(throws<RefusedError>([&] { install_image(*board, *dev, img, part, rep); }));
        CHECK(throws<RefusedError>([&] { restore_backup(*board, *dev, part, rep); }));
        CHECK(sim.count(kFlashErase) == 0 && sim.count(kFlashWrite) == 0);
    }
}

}  // namespace

void run_haute_tests() {
    run("haute: framing", test_framing);
    run("haute: refusals", test_refusals);
    run("haute: acks and boot info", test_acks_and_bootinfo);
    run("haute: image checks", test_image_checks);
    run("haute: sessions", test_sessions);
}

}  // namespace flasher::test
