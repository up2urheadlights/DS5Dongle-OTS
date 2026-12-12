// The Haute42 Adapter 4DS back end: BL616 boot ROM over its USB serial port
// (UART ISP protocol, isp_protocol.h), 4 MB GD25Q32 flash, pairing store at
// 0x378000. See the Flash section of ports/bl616_haute/README.md.
#include <cstdio>

#include "board.h"
#include "haute_image.h"
#include "isp_protocol.h"
#include "rom_client.h"
#include "simulated_rom.h"

namespace flasher::bl616 {
namespace {

struct DeviceInfo {
    BootInfo boot;
    uint8_t jedec[4] = {};
    uint32_t flash_size = 0;
};

// Handshake (up to 3 tries), boot info, the ROM's idle timeout and the flash
// set-up exactly as BLFlashCommand does it on this adapter. Refuses a chip
// that checks signatures or expects encrypted flash, and any flash that is
// not the 4 MB the layout assumes.
DeviceInfo connect_rom(RomClient& rom, Reporter& rep) {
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

class HauteDevice : public Device {
public:
    HauteDevice(Transport& t, Reporter& rep) : rom_(t) { info_ = connect_rom(rom_, rep); }

    std::string id() const override { return info_.boot.chip_id_hex(); }
    uint32_t flash_size() const override { return info_.flash_size; }
    std::vector<uint8_t> read(uint32_t addr, uint32_t len, const Progress& p) override { return rom_.read(addr, len, p); }
    // The BL616 ROM has no flash-hash command: the front end reads back.
    std::optional<Md5> flash_md5(uint32_t, uint32_t) override { return std::nullopt; }
    void set_write_window(uint32_t begin, uint32_t end) override { rom_.set_write_window(begin, end); }
    void program(uint32_t addr, std::span<const uint8_t> data, const Progress& p) override {
        if (data.empty()) return;
        rom_.erase(addr, addr + static_cast<uint32_t>(data.size()) - 1);
        rom_.write(addr, data, p);
        rom_.write_check();
    }
    // Restarts the adapter into the firmware in flash, so it need not be replugged.
    void finish(Reporter& rep) override {
        rom_.reset();
        rep.line("  Restarted the adapter into its firmware.");
    }

private:
    RomClient rom_;
    DeviceInfo info_;
};

BoardText make_text() {
    BoardText t;
    t.product = L"Haute42 Adapter 4DS";
    t.thing = L"the adapter";
    t.thing_cap = L"The adapter";
    t.file_prefix = "haute";
    t.port_word = L"boot-mode port";
    t.time_estimate = L"about a minute";
    t.intro = {
        L"This program puts the DS5Dongle firmware on your Haute42 Adapter 4DS. It will:",
        L"  1. save a copy of everything on the adapter now (a backup file, so the",
        L"     original Haute firmware can be put back later),",
        L"  2. write the DS5Dongle firmware,",
        L"  3. read everything back and check it.",
    };
    t.connect_steps = {
        L"Put the adapter in boot mode:",
        L"  1. Unplug the adapter from the PC.",
        L"  2. Press and HOLD the button on the adapter.",
        L"  3. While still holding the button, plug the adapter into the PC.",
        L"  4. Wait 2 seconds, then let go of the button.",
    };
    t.not_found = {
        L"The adapter did not show up in boot mode.",
        L"  - Hold the button BEFORE you plug the adapter in, and keep holding it",
        L"    while you plug it in.",
        L"  - Use a USB cable that carries data (some cables only charge).",
        L"  - Plug it straight into the PC, not through a hub, dock or monitor.",
    };
    t.retry_steps = {L"Unplug it, hold the button, plug it in again, wait 2 seconds and let go."};
    t.next_steps = {
        L"  1. The adapter restarts by itself. If it does not come back within a few",
        L"     seconds, unplug it and plug it back in (do NOT hold the button).",
        L"  2. Pair your DualSense: hold the Create and PS buttons together until the",
        L"     light bar flashes. If it does not connect, click the adapter's button",
        L"     once to make it search.",
    };
    t.after_other_job = {L"The adapter restarts by itself. If it does not come back within a few seconds,",
                         L"unplug it and plug it back in (do NOT hold the button)."};
    t.backup_what = L"everything on the adapter (4 MB)";
    t.keep_backup_why = L"it is your copy of the adapter's original firmware";
    t.restore_warning = L"This replaces EVERYTHING on the adapter (firmware, pairings, settings) with the file.";
    return t;
}

class HauteBoard : public Board {
public:
    HauteBoard() : text_(make_text()) {}
    const BoardText& text() const override { return text_; }
    std::string id() const override { return "haute"; }
    uint32_t flash_size() const override { return layout::kFlashSize; }
    uint32_t install_limit() const override { return layout::kBondStore; }
    std::vector<Span> layout() const override { return haute_layout(); }

    ImageCheck check_image(std::span<const uint8_t> image) const override {
        const ImageReport r = check_merged_image(image);
        ImageCheck c;
        c.ok = r.ok;
        c.problems = r.problems;
        c.size = r.size;
        c.write_end = r.padded_end;
        for (const auto& e : r.partitions) {
            char s[96];
            std::snprintf(s, sizeof s, "partition %s at 0x%06X, %u bytes", e.name.c_str(), e.addr0, e.maxlen0);
            c.info.push_back(s);
        }
        if (r.ok) c.keep.push_back({"rest of flash (pairings, settings)", r.padded_end, layout::kFlashSize});
        return c;
    }

    // The whole 4 MB: the backup is also the user's only copy of the Haute
    // firmware, and at 2 Mbaud it takes well under a minute.
    std::vector<Span> backup_plan(const ImageCheck&) const override {
        return {{"whole flash", 0, layout::kFlashSize}};
    }

    bool restore_allowed(uint32_t addr, size_t len, std::string& why) const override {
        if (addr != 0) {
            why = "a backup of this adapter starts at 0x0";
            return false;
        }
        return restore_size_ok(len, why);
    }

    // The BL616 boot ROM's own USB serial port: VID 0x349B, PID 0x6160
    // (measured on this adapter: "USB Serial Device (COM4)").
    std::vector<UsbId> usb_ids() const override { return {{0x349B, 0x6160}}; }
    uint32_t open_baud() const override { return 2000000; }
    bool resets_into_app() const override { return true; }

    std::unique_ptr<Device> connect(Transport& t, Reporter& rep) const override {
        return std::make_unique<HauteDevice>(t, rep);
    }

    std::unique_ptr<SimulatedChip> simulate(std::vector<uint8_t> flash, const SimFaults& f) const override {
        SimOptions o;
        o.fail_handshakes = f.failed_connects;
        o.corrupt_read_at = f.corrupt_read_at;
        o.drop_reply_at = f.drop_reply_at;
        return std::make_unique<SimulatedRom>(std::move(flash), o);
    }

private:
    static bool restore_size_ok(size_t len, std::string& why) {
        if (len != layout::kFlashSize) {
            why = "the file is " + std::to_string(len) +
                  " bytes; a full backup of this adapter is exactly 4194304 bytes (4 MB)";
            return false;
        }
        return true;
    }
    BoardText text_;
};

}  // namespace
}  // namespace flasher::bl616

namespace flasher {
std::unique_ptr<Board> make_haute_board() { return std::make_unique<bl616::HauteBoard>(); }
}  // namespace flasher
