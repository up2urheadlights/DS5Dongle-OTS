// An in-memory stand-in for the ESP32-S31 boot ROM behind the Alef's CH343P
// and its auto-download circuit, for the unit tests and --self-test.
//
// It models what this program relies on: EN and BOOT driven from DTR/RTS
// (download boot only when EN rises while BOOT is low, the application
// otherwise), the ROM at 115200 baud until CHANGE_BAUDRATE (bytes at any other
// host speed are lost), a boot banner before the first packet, SLIP framing,
// several replies to one SYNC, 4 status bytes, SPI_ATTACH required before
// flash access, FLASH_BEGIN erasing whole 4 KB sectors, FLASH_DATA with its
// checksum and sequence numbers (a repeated block is written again), NOR
// programming (bits only go 1 -> 0), 64-byte ROM reads and MD5 as 32 hex
// characters. Faults: auto-reset attempts that do not reach the chip, a
// corrupted read, a lost reply; options for a ROM without MD5 or without
// flash reads, another chip id, secure boot, 2-byte status.
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <vector>

#include "board.h"
#include "esp_protocol.h"

namespace flasher::esp32s31 {

struct EspSimOptions {
    int failed_resets = 0;        // ignore this many reset sequences first
    int corrupt_read_at = -1;     // flip a bit in the Nth READ_FLASH_ROM reply (0-based)
    int drop_reply_at = -1;       // send no reply to the Nth command (0-based, SYNC excluded)
    int drop_data_reply_at = -1;  // send no reply to the Nth FLASH_DATA (0-based)
    bool md5_supported = true;
    bool read_supported = true;
    uint32_t chip_id = kChipIdEsp32s31;
    uint32_t security_flags = 0;
    uint8_t flash_crypt_cnt = 0;
    int status_bytes = 4;
};

class SimulatedEspRom : public SimulatedChip {
public:
    explicit SimulatedEspRom(std::vector<uint8_t> flash, EspSimOptions opt = {});

    void write(std::span<const uint8_t> data) override;
    size_t read(uint8_t* buf, size_t n, uint32_t timeout_ms) override;
    size_t read_some(uint8_t* buf, size_t n, uint32_t timeout_ms) override { return read(buf, n, timeout_ms); }
    void purge() override { out_.clear(); }
    void set_dtr(bool on) override { set_lines(on, rts_); }
    void set_rts(bool on) override { set_lines(dtr_, on); }
    void set_lines(bool dtr, bool rts) override;
    void set_baud(uint32_t baud) override { host_baud_ = baud; }
    void sleep_ms(uint32_t) override {}

    const std::vector<uint8_t>& flash() const override { return flash_; }
    uint32_t touched_begin() const override { return touched_begin_; }
    uint32_t touched_end() const override { return touched_end_; }
    uint32_t refused_commands_seen() const override;
    uint32_t unknown_commands() const override { return unknown_; }
    uint32_t bad_frames() const override { return bad_frames_; }
    uint32_t app_starts() const override { return app_starts_; }

    uint32_t count(uint8_t cmd) const { return counts_[cmd]; }
    uint32_t chip_baud() const { return chip_baud_; }
    bool in_download_mode() const { return download_; }
    uint32_t lost_bytes() const { return lost_bytes_; }

private:
    void process(const std::vector<uint8_t>& pk);
    void reply(uint8_t cmd, const std::vector<uint8_t>& data, uint8_t failed = 0, uint8_t error = 0);
    void touch(uint32_t begin, uint32_t end);
    bool en_low() const { return rts_ && !dtr_; }
    bool boot_low() const { return dtr_ && !rts_; }

    std::vector<uint8_t> flash_;
    EspSimOptions opt_;
    bool dtr_ = false, rts_ = false;
    bool download_ = false;
    uint32_t chip_baud_ = kRomBaud, host_baud_ = kRomBaud;
    bool attached_ = false;
    SlipDecoder dec_;
    std::deque<uint8_t> out_;
    std::array<uint32_t, 256> counts_{};
    int commands_ = 0, reads_ = 0, data_cmds_ = 0;
    // The current FLASH_BEGIN.
    bool writing_ = false;
    uint32_t w_offset_ = 0, w_size_ = 0, w_blocks_ = 0, w_block_size_ = 0, w_next_seq_ = 0;
    uint32_t touched_begin_ = 0, touched_end_ = 0;
    uint32_t unknown_ = 0, bad_frames_ = 0, app_starts_ = 0, lost_bytes_ = 0;
};

}  // namespace flasher::esp32s31
