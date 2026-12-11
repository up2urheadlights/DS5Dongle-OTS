// The Maple ESP32-S31 Alef back end: the ESP32-S31 boot ROM over the board's
// UART Type-C port (CH343P USB-UART with an auto-download circuit), no flasher
// stub, 16 MB flash, settings and pairings at 0x410000-0x415000. It does what
//
//   esptool --chip esp32s31 -b 460800 --no-stub write-flash --flash-mode dio \
//     --flash-freq 80m --flash-size 16MB 0x0 ds5-bridge-esp32s31-alef-merged.bin
//
// does (ports/esp32s31/README.md), with a backup first and a check after.
//
// The backup. Without the stub the ROM reads flash 64 bytes per command
// (READ_FLASH_ROM). At 460800 baud (46,080 bytes/s on the wire, 8N1) one
// block costs about 96 bytes of traffic (an 18-byte request; a 78-byte reply:
// 8 header + 64 data + 4 status + 2 delimiters), 2.1 ms, before the USB-serial
// round trip (a few ms on Windows): roughly 15-30 KB/s. The whole 16 MB would
// take 9-18 minutes; what the write replaces (0x0 to the image's end, about
// 1.1 MB: bootloader, partition table, nvs, phy_init, app) plus the settings
// and pairings (20 KB) take about 40-75 s. That is what is backed up. Each
// 64 KB of it is proven against the ROM's own MD5 of the same range (one
// cheap command) instead of being read twice; a ROM that rejects the MD5
// command falls back to reading everything twice.
#include <cstdio>

#include "alef_image.h"
#include "board.h"
#include "esp_protocol.h"
#include "esp_rom_client.h"
#include "simulated_esp_rom.h"

namespace flasher::esp32s31 {
namespace {

// The speed every Alef test was flashed at (-b 460800).
constexpr uint32_t kFlashBaud = 460800;

class AlefDevice : public Device {
public:
    AlefDevice(Transport& t, Reporter& rep) : rom_(t) {
        bool synced = false;
        for (int round = 1; round <= 4 && !synced; ++round) {
            // Alternate a short and a long BOOT hold, for boards whose EN
            // line rises slowly.
            synced = rom_.enter_download_mode(round % 2 ? 50 : 550);
            if (!synced && round < 4) rep.line("  No answer yet, trying again...");
        }
        if (!synced) throw HandshakeError("the Alef's boot ROM did not answer");

        SecurityInfo s;
        try {
            s = rom_.get_security_info();
        } catch (const FlashError& e) {
            throw RefusedError(std::string("the chip could not be identified (") + e.what() + ")");
        }
        if (s.chip_id != kChipIdEsp32s31) {
            throw RefusedError("this is not an ESP32-S31 (its boot ROM reports chip id " + std::to_string(s.chip_id) +
                               "); this tool is only for the Maple ESP32-S31 Alef");
        }
        rep.line("  Connected. ESP32-S31 (chip id " + std::to_string(s.chip_id) + ", eco " +
                 std::to_string(s.eco_version) + ")");
        if (s.secure_boot() || s.flash_encryption() || s.secure_download()) {
            throw RefusedError("this chip has secure boot, flash encryption or secure download mode enabled; "
                               "this tool will not write it");
        }
        rom_.change_baud(kFlashBaud);
        rom_.spi_attach();
        rom_.spi_set_params(layout::kFlashSize);
        // Without flash reads there is no backup, and without a backup this
        // program writes nothing.
        try {
            rom_.read(0, kReadBlock);
        } catch (const RomRejected& e) {
            throw RefusedError(std::string("this board's boot ROM does not read its flash back (") + e.what() +
                               "), so no backup can be taken");
        }
        rep.line("  Flash 16 MB, " + std::to_string(kFlashBaud) + " baud, boot ROM only (no stub)");
    }

    std::string id() const override { return ""; }
    uint32_t flash_size() const override { return layout::kFlashSize; }
    std::vector<uint8_t> read(uint32_t addr, uint32_t len, const Progress& p) override { return rom_.read(addr, len, p); }
    std::optional<Md5> flash_md5(uint32_t addr, uint32_t len) override { return rom_.md5(addr, len); }
    void set_write_window(uint32_t begin, uint32_t end) override { rom_.set_write_window(begin, end); }
    void program(uint32_t addr, std::span<const uint8_t> data, const Progress& p) override {
        rom_.program(addr, data, p);
    }
    void finish(Reporter& rep) override {
        rom_.hard_reset();
        rep.line("  Reset the Alef into its firmware.");
    }

private:
    EspRomClient rom_;
};

BoardText make_text() {
    BoardText t;
    t.product = L"Maple ESP32-S31 Alef";
    t.thing = L"the Alef";
    t.thing_cap = L"The Alef";
    t.file_prefix = "alef";
    t.port_word = L"UART port";
    t.time_estimate = L"about three minutes";
    t.intro = {
        L"This program puts the DS5Dongle firmware on your Maple ESP32-S31 Alef. It will:",
        L"  1. save a copy of everything the new firmware replaces, and of the board's",
        L"     settings and pairings (backup files, so the board can be put back",
        L"     the way it is now),",
        L"  2. write the DS5Dongle firmware,",
        L"  3. check every region against what was written, then restart the board.",
    };
    t.connect_steps = {
        L"Connect the Alef for flashing:",
        L"  1. Unplug any cable from the Alef's HOST port.",
        L"  2. Connect the Alef's UART port to this PC with a USB data cable.",
        L"No button is needed: this program starts the board's boot mode itself.",
    };
    t.not_found = {
        L"The Alef's UART port did not show up.",
        L"  - Use the Type-C port marked UART, not the one marked HOST.",
        L"  - Use a USB cable that carries data (some cables only charge).",
        L"  - Plug it straight into the PC, not through a hub, dock or monitor.",
    };
    t.retry_steps = {
        L"Unplug the UART cable. Then press and HOLD the Alef's BOOT button, plug the",
        L"UART cable back in, wait 2 seconds and let go.",
    };
    t.next_steps = {
        L"  1. Unplug the UART cable.",
        L"  2. Connect the PC to the Alef's HOST port (only that port; never both",
        L"     ports to computers at once).",
        L"  3. Pair your DualSense: hold the Create and PS buttons together until the",
        L"     light bar flashes. If it does not connect, click the BOOT button once",
        L"     to make it search.",
    };
    t.after_other_job = {L"Unplug the UART cable. To use the Alef, connect the PC to its HOST port only."};
    t.backup_what = L"what the new firmware replaces, and the settings and pairings";
    t.keep_backup_why = L"they hold what was on the board before";
    t.restore_warning = L"This writes the backup files back over the same places on the board (firmware, "
                        L"settings, pairings).";
    return t;
}

class AlefBoard : public Board {
public:
    AlefBoard() : text_(make_text()) {}
    const BoardText& text() const override { return text_; }
    std::string id() const override { return "alef"; }
    uint32_t flash_size() const override { return layout::kFlashSize; }
    uint32_t install_limit() const override { return layout::kPairingStore; }
    std::vector<Span> layout() const override { return alef_layout(); }
    ImageCheck check_image(std::span<const uint8_t> image) const override { return check_alef_image(image); }

    std::vector<Span> backup_plan(const ImageCheck& c) const override {
        const uint32_t end = c.ok ? c.write_end : layout::kApp;
        return {{"what the write replaces", 0, end},
                {"settings and pairings", layout::kConfig, layout::kPairingEnd}};
    }

    bool restore_allowed(uint32_t addr, size_t len, std::string& why) const override {
        if (addr % layout::kSector != 0 || len % layout::kSector != 0 || len == 0) {
            why = "a backup region of this board is whole 4 KB sectors";
            return false;
        }
        if (uint64_t(addr) + len > layout::kFlashSize) {
            why = "the backup region runs past the end of the 16 MB flash";
            return false;
        }
        return true;
    }

    // The CH343P's USB id: WCH's VID 0x1A86 and the CH343's default PID
    // 0x55D3 (WCH's CH343SER.INF matches USB\VID_1A86&PID_55D3). Not read
    // off an Alef: the CH343P can be given another id in its EEPROM, in which
    // case --port COMn names the port.
    std::vector<UsbId> usb_ids() const override { return {{0x1A86, 0x55D3}}; }
    uint32_t open_baud() const override { return kRomBaud; }
    bool resets_into_app() const override { return true; }

    std::unique_ptr<Device> connect(Transport& t, Reporter& rep) const override {
        return std::make_unique<AlefDevice>(t, rep);
    }

    std::unique_ptr<SimulatedChip> simulate(std::vector<uint8_t> flash, const SimFaults& f) const override {
        EspSimOptions o;
        o.failed_resets = f.failed_connects;
        o.corrupt_read_at = f.corrupt_read_at;
        o.drop_reply_at = f.drop_reply_at;
        return std::make_unique<SimulatedEspRom>(std::move(flash), o);
    }

private:
    BoardText text_;
};

}  // namespace
}  // namespace flasher::esp32s31

namespace flasher {
std::unique_ptr<Board> make_alef_board() { return std::make_unique<esp32s31::AlefBoard>(); }
}  // namespace flasher
