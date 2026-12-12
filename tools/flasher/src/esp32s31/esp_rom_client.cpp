#include "esp_rom_client.h"

#include <algorithm>
#include <chrono>
#include <cstdio>

namespace flasher::esp32s31 {
namespace {

constexpr uint32_t kReplyTimeoutMs = 3000;   // [ESF] DEFAULT_FLASH_TIMEOUT
constexpr uint32_t kSyncTimeoutMs = 100;     // [ESF] per SYNC attempt
constexpr int kSyncAttempts = 7;
// [ESF] times erase at 10 s per MB and MD5 at 8 s per MB; three times that
// here, since a slow answer costs only waiting and a premature timeout costs
// a failed job.
constexpr uint64_t kEraseMsPerMb = 30000;
constexpr uint64_t kMd5MsPerMb = 24000;

uint32_t per_mb(uint64_t bytes, uint64_t ms_per_mb, uint32_t floor_ms) {
    const uint64_t t = bytes * ms_per_mb / (1024 * 1024);
    return static_cast<uint32_t>(std::max<uint64_t>(floor_ms, t));
}

std::string cmd_hex(uint8_t c) {
    char s[8];
    std::snprintf(s, sizeof s, "0x%02X", c);
    return s;
}

}  // namespace

RomRejected::RomRejected(uint8_t cmd, uint8_t code)
    : FlashError("the boot ROM refused command " + cmd_hex(cmd) + ": " + rom_error_text(code)), cmd_(cmd),
      code_(code) {}

bool EspRomClient::enter_download_mode(uint32_t boot_hold_ms) {
    // The auto-download circuit (two transistors between the bridge's DTR/RTS
    // and the chip's EN and BOOT pins; on the Alef the CH343P drives it, see
    // ports/esp32s31/README.md) holds EN low only while RTS is asserted and
    // DTR is not, and BOOT low only while DTR is asserted and RTS is not;
    // both asserted or both released leaves the chip alone. The sequence is
    // the one [ESF] port/linux_port.c documents for such adapters: idle,
    // through (1,1), reset with BOOT high, release reset with BOOT low, then
    // release BOOT. 100 ms and 50 ms are its default hold times; callers
    // alternate 50 and 550 ms for boards whose EN capacitor is slow.
    t_.set_baud(kRomBaud);
    t_.set_lines(false, false);
    t_.set_lines(true, true);
    t_.set_lines(false, true);
    t_.sleep_ms(100);
    t_.set_lines(true, false);
    t_.sleep_ms(boot_hold_ms);
    t_.set_lines(false, false);
    // The ROM prints its boot banner at 115200 [DOC]; let it finish, drop it.
    t_.sleep_ms(50);
    drain(50);
    return sync();
}

bool EspRomClient::sync() {
    std::vector<uint8_t> p = {0x07, 0x07, 0x12, 0x20};
    p.resize(36, 0x55);
    for (int i = 0; i < kSyncAttempts; ++i) {
        send(kSync, p, 0);
        Response r;
        bool got = false;
        try {
            got = wait_reply(kSync, 0, kSyncTimeoutMs, r);
        } catch (const BadReply&) {
            got = false;
        }
        if (got && !r.failed) {
            // The ROM answers one SYNC with several replies; drop the rest.
            drain(100);
            return true;
        }
    }
    return false;
}

void EspRomClient::send(uint8_t cmd, std::span<const uint8_t> payload, uint32_t checksum) {
    t_.write(slip_encode(build_packet(cmd, payload, checksum)));
}

void EspRomClient::drain(uint32_t ms) {
    uint8_t junk[512];
    for (int i = 0; i < 256 && t_.read_some(junk, sizeof junk, ms) > 0; ++i) {
    }
    t_.purge();
    dec_.clear();
}

bool EspRomClient::wait_reply(uint8_t cmd, size_t expect_data, uint32_t timeout_ms, Response& r) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    std::vector<uint8_t> pk;
    for (;;) {
        while (dec_.next(pk)) {
            // Replies to other commands (late SYNC answers) are skipped.
            if (pk.size() < 2 || pk[0] != 0x01 || pk[1] != cmd) continue;
            std::string err;
            if (!parse_response(pk, expect_data, r, err)) throw BadReply("unexpected reply to " + cmd_hex(cmd) + ": " + err);
            return true;
        }
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) return false;
        const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
        uint8_t buf[512];
        const size_t n = t_.read_some(buf, sizeof buf, static_cast<uint32_t>(std::max<long long>(1, left)));
        if (n == 0) return false;
        dec_.feed(buf, n);
    }
}

Response EspRomClient::command(uint8_t cmd, std::span<const uint8_t> payload, size_t expect_data,
                               uint32_t timeout_ms, uint32_t checksum, int attempts) {
    for (int attempt = 1;; ++attempt) {
        send(cmd, payload, checksum);
        Response r;
        bool got = false;
        std::string bad;
        try {
            got = wait_reply(cmd, expect_data, timeout_ms, r);
        } catch (const BadReply& e) {
            bad = e.what();
        }
        if (got && !r.failed) return r;
        if (attempt >= attempts) {
            if (got) throw RomRejected(cmd, r.error);
            if (!bad.empty()) throw BadReply(bad);
            throw FlashError("no reply from the boot ROM to command " + cmd_hex(cmd));
        }
        ++retries_;
        drain(50);
    }
}

SecurityInfo EspRomClient::get_security_info() {
    const Response r = command(kGetSecurityInfo, {}, kSecurityInfoSize, kReplyTimeoutMs);
    SecurityInfo s;
    std::string err;
    if (!parse_security_info(r.data, s, err)) throw FlashError(err);
    return s;
}

void EspRomClient::change_baud(uint32_t baud) {
    std::vector<uint8_t> p;
    put_le32(p, baud);
    put_le32(p, 0);  // 0 = talking to the ROM [DOC]
    // One attempt only: after a lost acknowledgement the two sides could be
    // at different speeds, and the caller starts over from a reset.
    command(kChangeBaudrate, p, 0, kReplyTimeoutMs, 0, 1);
    t_.set_baud(baud);
    t_.sleep_ms(50);
    drain(20);
}

void EspRomClient::spi_attach() {
    std::vector<uint8_t> p;
    put_le32(p, 0);  // the eFuse-selected (default) SPI pins
    put_le32(p, 0);  // the ROM's second word [DOC]
    command(kSpiAttach, p, 0, kReplyTimeoutMs);
}

void EspRomClient::spi_set_params(uint32_t flash_size) {
    // id, total size, 64 KB block, 4 KB sector, 256 B page, status mask:
    // the values [ESF] loader_spi_parameters() sends.
    std::vector<uint8_t> p;
    put_le32(p, 0);
    put_le32(p, flash_size);
    put_le32(p, 64 * 1024);
    put_le32(p, 4 * 1024);
    put_le32(p, 0x100);
    put_le32(p, 0xFFFF);
    command(kSpiSetParams, p, 0, kReplyTimeoutMs);
}

std::vector<uint8_t> EspRomClient::read(uint32_t addr, uint32_t len, const Progress& progress) {
    std::vector<uint8_t> out;
    out.reserve(len);
    for (uint32_t off = 0; off < len; off += kReadBlock) {
        // The ROM returns a 64-byte block whatever is asked [ESF]; always ask
        // for 64 and keep what is wanted.
        std::vector<uint8_t> p;
        put_le32(p, addr + off);
        put_le32(p, kReadBlock);
        const Response r = command(kReadFlashRom, p, kReadBlock, kReplyTimeoutMs);
        const uint32_t n = std::min(kReadBlock, len - off);
        out.insert(out.end(), r.data.begin(), r.data.begin() + n);
        if (progress) progress(off + n, len);
    }
    return out;
}

std::optional<Md5> EspRomClient::md5(uint32_t addr, uint32_t len) {
    if (md5_rejected_) return std::nullopt;
    std::vector<uint8_t> p;
    put_le32(p, addr);
    put_le32(p, len);
    put_le32(p, 0);
    put_le32(p, 0);
    try {
        const Response r = command(kSpiFlashMd5, p, 32, per_mb(len, kMd5MsPerMb, kReplyTimeoutMs), 0, 2);
        Md5 m{};
        if (!parse_md5_hex(r.data, m)) throw BadReply("the ROM's MD5 reply is not 32 hex characters");
        return m;
    } catch (const RomRejected&) {
        md5_rejected_ = true;
        return std::nullopt;
    } catch (const BadReply&) {
        md5_rejected_ = true;
        return std::nullopt;
    }
}

void EspRomClient::set_write_window(uint32_t begin, uint32_t end) {
    win_begin_ = begin;
    win_end_ = end;
}

void EspRomClient::check_window(uint32_t start, uint64_t end_exclusive) const {
    if (start < win_begin_ || end_exclusive > win_end_ || end_exclusive <= start) {
        char msg[128];
        std::snprintf(msg, sizeof msg, "refused: 0x%06X-0x%06llX is outside the allowed range 0x%06X-0x%06X", start,
                      static_cast<unsigned long long>(end_exclusive), win_begin_, win_end_);
        throw RefusedError(msg);
    }
}

void EspRomClient::program(uint32_t addr, std::span<const uint8_t> data, const Progress& progress) {
    check_window(addr, uint64_t(addr) + data.size());
    if (addr % 0x1000 != 0 || data.size() % 0x1000 != 0) throw RefusedError("refused: a write must be whole 4 KB sectors");
    const uint32_t size = static_cast<uint32_t>(data.size());
    const uint32_t blocks = (size + kFlashBlock - 1) / kFlashBlock;
    // FLASH_BEGIN erases [addr, addr + size) before it answers.
    std::vector<uint8_t> p;
    put_le32(p, size);         // erase size
    put_le32(p, blocks);       // number of data packets
    put_le32(p, kFlashBlock);  // data per packet
    put_le32(p, addr);         // offset
    put_le32(p, 0);            // not encrypted
    command(kFlashBegin, p, 0, per_mb(size, kEraseMsPerMb, 10000));
    for (uint32_t seq = 0; seq < blocks; ++seq) {
        const uint32_t off = seq * kFlashBlock;
        const auto block = data.subspan(off, std::min(kFlashBlock, size - off));
        std::vector<uint8_t> d;
        d.reserve(16 + kFlashBlock);
        put_le32(d, static_cast<uint32_t>(block.size()));
        put_le32(d, seq);
        put_le32(d, 0);
        put_le32(d, 0);
        d.insert(d.end(), block.begin(), block.end());
        // A lost reply is answered by sending the same block with the same
        // sequence number again, as [ESF] esp_loader_flash_write() does.
        command(kFlashData, d, 0, kReplyTimeoutMs, data_checksum(block));
        if (progress) progress(off + block.size(), size);
    }
}

void EspRomClient::hard_reset() {
    // [ESF] linux_reset_target(): RTS asserted (EN low) with DTR released
    // (BOOT high) for the reset hold time, then both released.
    t_.set_lines(false, true);
    t_.sleep_ms(100);
    t_.set_lines(false, false);
}

}  // namespace flasher::esp32s31
