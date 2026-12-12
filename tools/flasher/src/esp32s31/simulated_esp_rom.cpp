#include "simulated_esp_rom.h"

#include <algorithm>
#include <cstring>

#include "hash.h"

namespace flasher::esp32s31 {
namespace {

// Commands this program must never send (see esp_protocol.h).
const uint8_t kRefused[] = {0x04, 0x05, 0x06, 0x07, 0x09, 0x0a, 0x10, 0x11, 0x12, 0xd0, 0xd1, 0xd2, 0xd3};

bool refused(uint8_t cmd) { return std::find(std::begin(kRefused), std::end(kRefused), cmd) != std::end(kRefused); }

}  // namespace

SimulatedEspRom::SimulatedEspRom(std::vector<uint8_t> flash, EspSimOptions opt)
    : flash_(std::move(flash)), opt_(opt) {}

uint32_t SimulatedEspRom::refused_commands_seen() const {
    uint32_t n = 0;
    for (uint8_t c : kRefused) n += counts_[c];
    return n;
}

void SimulatedEspRom::set_lines(bool dtr, bool rts) {
    const bool was_reset = en_low();
    dtr_ = dtr;
    rts_ = rts;
    if (!was_reset && en_low()) {
        // EN pulled low: the chip stops, whatever it was running.
        download_ = false;
        return;
    }
    if (was_reset && !en_low()) {
        // EN released: the ROM samples BOOT.
        if (opt_.failed_resets > 0) {
            // A reset that did not take (the chip never left reset, say).
            --opt_.failed_resets;
            download_ = false;
            return;
        }
        if (boot_low()) {
            download_ = true;
            chip_baud_ = kRomBaud;
            attached_ = false;
            writing_ = false;
            dec_.clear();
            const char* banner = "ESP-ROM:esp32s31-sim\r\nboot:0x0 (DOWNLOAD(USB/UART0))\r\nwaiting for download\r\n";
            out_.insert(out_.end(), banner, banner + std::strlen(banner));
        } else {
            download_ = false;
            ++app_starts_;
        }
    }
}

void SimulatedEspRom::write(std::span<const uint8_t> data) {
    if (!download_ || host_baud_ != chip_baud_) {
        lost_bytes_ += static_cast<uint32_t>(data.size());
        return;
    }
    dec_.feed(data.data(), data.size());
    std::vector<uint8_t> pk;
    while (dec_.next(pk)) process(pk);
}

size_t SimulatedEspRom::read(uint8_t* buf, size_t n, uint32_t) {
    const size_t k = std::min(n, out_.size());
    for (size_t i = 0; i < k; ++i) {
        buf[i] = out_.front();
        out_.pop_front();
    }
    return k;
}

void SimulatedEspRom::reply(uint8_t cmd, const std::vector<uint8_t>& data, uint8_t failed, uint8_t error) {
    std::vector<uint8_t> pk;
    const size_t size = data.size() + static_cast<size_t>(opt_.status_bytes);
    pk.push_back(0x01);
    pk.push_back(cmd);
    pk.push_back(static_cast<uint8_t>(size & 0xFF));
    pk.push_back(static_cast<uint8_t>(size >> 8));
    put_le32(pk, 0);
    pk.insert(pk.end(), data.begin(), data.end());
    pk.push_back(failed);
    pk.push_back(error);
    for (int i = 2; i < opt_.status_bytes; ++i) pk.push_back(0);
    const auto enc = slip_encode(pk);
    out_.insert(out_.end(), enc.begin(), enc.end());
}

void SimulatedEspRom::touch(uint32_t begin, uint32_t end) {
    if (touched_begin_ == touched_end_) {
        touched_begin_ = begin;
        touched_end_ = end;
    } else {
        touched_begin_ = std::min(touched_begin_, begin);
        touched_end_ = std::max(touched_end_, end);
    }
}

void SimulatedEspRom::process(const std::vector<uint8_t>& pk) {
    if (pk.size() < 8 || pk[0] != 0x00 || pk.size() != 8u + get_le16(&pk[2])) {
        ++bad_frames_;
        return;
    }
    const uint8_t cmd = pk[1];
    const uint32_t checksum = get_le32(&pk[4]);
    const std::vector<uint8_t> p(pk.begin() + 8, pk.end());
    ++counts_[cmd];
    bool drop = false;
    if (cmd != kSync) drop = commands_++ == opt_.drop_reply_at;
    if (cmd == kFlashData) drop |= data_cmds_++ == opt_.drop_data_reply_at;
    auto ok = [&](const std::vector<uint8_t>& d = {}) {
        if (!drop) reply(cmd, d);
    };
    auto fail = [&](uint8_t code) {
        if (!drop) reply(cmd, {}, 1, code);
    };
    auto word = [&](size_t i) { return get_le32(&p[4 * i]); };
    const uint32_t size = static_cast<uint32_t>(flash_.size());

    switch (cmd) {
        case kSync: {
            bool good = p.size() == 36 && p[0] == 0x07 && p[1] == 0x07 && p[2] == 0x12 && p[3] == 0x20;
            for (size_t i = 4; good && i < 36; ++i) good = p[i] == 0x55;
            if (!good) {
                ++bad_frames_;
                return;
            }
            for (int i = 0; i < 8; ++i) reply(cmd, {});
            return;
        }
        case kGetSecurityInfo: {
            std::vector<uint8_t> d;
            put_le32(d, opt_.security_flags);
            d.push_back(opt_.flash_crypt_cnt);
            for (int i = 0; i < 7; ++i) d.push_back(0);
            put_le32(d, opt_.chip_id);
            put_le32(d, 0);
            ok(d);
            return;
        }
        case kChangeBaudrate:
            if (p.size() != 8 || word(1) != 0) return fail(0x05);
            ok();
            chip_baud_ = word(0);  // the reply went out at the old speed
            return;
        case kSpiAttach:
            if (p.size() != 8) return fail(0x05);
            attached_ = true;
            return ok();
        case kSpiSetParams:
            if (p.size() != 24 || word(1) != size) return fail(0x05);
            return ok();
        case kReadFlashRom: {
            if (!opt_.read_supported || !attached_ || p.size() != 8) return fail(0x05);
            const uint32_t a = word(0);
            if (uint64_t(a) + kReadBlock > size) return fail(0x0a);
            std::vector<uint8_t> d(flash_.begin() + a, flash_.begin() + a + kReadBlock);
            if (reads_++ == opt_.corrupt_read_at) d[d.size() / 2] ^= 0x10;
            return ok(d);
        }
        case kSpiFlashMd5: {
            if (!opt_.md5_supported || !attached_ || p.size() != 16) return fail(0x05);
            const uint32_t a = word(0), n = word(1);
            if (uint64_t(a) + n > size) return fail(0x05);
            const std::string hex = md5_hex(md5(std::span<const uint8_t>(flash_).subspan(a, n)));
            return ok(std::vector<uint8_t>(hex.begin(), hex.end()));
        }
        case kFlashBegin: {
            // This ROM takes five words (the last: encrypt) [ESF].
            if (!attached_ || p.size() != 20 || word(4) != 0) return fail(0x05);
            const uint32_t erase = word(0), blocks = word(1), bs = word(2), off = word(3);
            if (bs == 0 || uint64_t(off) + erase > size || uint64_t(blocks) * bs < erase) return fail(0x05);
            const uint32_t b = off / 0x1000 * 0x1000;
            const uint32_t x = (off + erase + 0xFFF) / 0x1000 * 0x1000;
            std::fill(flash_.begin() + b, flash_.begin() + x, uint8_t{0xFF});
            if (x > b) touch(b, x);
            writing_ = true;
            w_offset_ = off;
            w_size_ = erase;
            w_blocks_ = blocks;
            w_block_size_ = bs;
            w_next_seq_ = 0;
            return ok();
        }
        case kFlashData: {
            if (!writing_ || p.size() < 16) return fail(0x05);
            const uint32_t n = word(0), seq = word(1);
            if (n != p.size() - 16 || n > w_block_size_) return fail(0x05);
            const std::span<const uint8_t> d(p.data() + 16, n);
            if ((checksum & 0xFF) != data_checksum(d)) {
                ++bad_frames_;
                return fail(0x07);
            }
            if (seq != w_next_seq_ && seq + 1 != w_next_seq_) return fail(0x05);
            if (seq >= w_blocks_) return fail(0x05);
            const uint32_t a = w_offset_ + seq * w_block_size_;
            if (uint64_t(a) + n > size) return fail(0x05);
            for (uint32_t i = 0; i < n; ++i) flash_[a + i] &= d[i];
            touch(a, a + n);
            if (seq == w_next_seq_) ++w_next_seq_;
            return ok();
        }
        default:
            if (!refused(cmd)) ++unknown_;
            return fail(0x05);
    }
}

}  // namespace flasher::esp32s31
