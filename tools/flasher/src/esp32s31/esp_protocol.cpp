#include "esp_protocol.h"

#include <cstdio>

namespace flasher::esp32s31 {
namespace {

ProtocolError refuse(const char* what, uint8_t cmd) {
    char msg[128];
    std::snprintf(msg, sizeof msg, "command 0x%02X: %s", cmd, what);
    return ProtocolError(msg);
}

}  // namespace

void put_le32(std::vector<uint8_t>& out, uint32_t v) {
    for (int i = 0; i < 4; ++i) out.push_back(static_cast<uint8_t>(v >> (8 * i)));
}

uint32_t get_le32(const uint8_t* p) {
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

uint16_t get_le16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }

bool command_allowed(uint8_t cmd) {
    switch (cmd) {
        case kFlashBegin:
        case kFlashData:
        case kSync:
        case kSpiSetParams:
        case kSpiAttach:
        case kReadFlashRom:
        case kChangeBaudrate:
        case kSpiFlashMd5:
        case kGetSecurityInfo:
            return true;
        default:
            return false;
    }
}

uint8_t data_checksum(std::span<const uint8_t> data) {
    uint8_t c = 0xEF;
    for (uint8_t b : data) c ^= b;
    return c;
}

std::vector<uint8_t> build_packet(uint8_t cmd, std::span<const uint8_t> p, uint32_t checksum) {
    if (!command_allowed(cmd)) throw refuse("not allowed", cmd);
    if (p.size() > 0xFFFF) throw refuse("payload too long", cmd);
    auto word = [&](size_t i) { return get_le32(&p[4 * i]); };
    switch (cmd) {
        case kFlashBegin:
            // Five words on this ROM [ESF]; the fifth asks the ROM to encrypt.
            if (p.size() != 20) throw refuse("FLASH_BEGIN takes five words", cmd);
            if (word(4) != 0) throw refuse("encrypted writes are not allowed", cmd);
            break;
        case kFlashData:
            if (p.size() < 16 || word(0) != p.size() - 16 || word(2) != 0 || word(3) != 0) {
                throw refuse("malformed FLASH_DATA", cmd);
            }
            break;
        case kSync: {
            static const uint8_t head[4] = {0x07, 0x07, 0x12, 0x20};
            bool ok = p.size() == 36;
            for (size_t i = 0; ok && i < 36; ++i) ok = p[i] == (i < 4 ? head[i] : 0x55);
            if (!ok) throw refuse("SYNC must be the documented pattern", cmd);
            break;
        }
        case kSpiSetParams:
            if (p.size() != 24) throw refuse("SPI_SET_PARAMS takes six words", cmd);
            break;
        case kSpiAttach:
            // 0 = the pins the eFuses name (or the defaults); custom pin
            // words are never sent.
            if (p.size() != 8 || word(0) != 0 || word(1) != 0) throw refuse("only the default SPI pins", cmd);
            break;
        case kReadFlashRom:
            if (p.size() != 8 || word(1) == 0 || word(1) > kReadBlock) throw refuse("malformed flash read", cmd);
            break;
        case kChangeBaudrate:
            if (p.size() != 8 || word(1) != 0 || word(0) < 9600 || word(0) > 921600) {
                throw refuse("baud rate out of range", cmd);
            }
            break;
        case kSpiFlashMd5:
            if (p.size() != 16 || word(2) != 0 || word(3) != 0) throw refuse("malformed MD5 request", cmd);
            break;
        case kGetSecurityInfo:
            if (!p.empty()) throw refuse("GET_SECURITY_INFO takes no payload", cmd);
            break;
        default:
            throw refuse("not allowed", cmd);
    }
    std::vector<uint8_t> out;
    out.reserve(8 + p.size());
    out.push_back(0x00);  // direction: request
    out.push_back(cmd);
    out.push_back(static_cast<uint8_t>(p.size() & 0xFF));
    out.push_back(static_cast<uint8_t>(p.size() >> 8));
    put_le32(out, checksum);
    out.insert(out.end(), p.begin(), p.end());
    return out;
}

std::vector<uint8_t> slip_encode(std::span<const uint8_t> packet) {
    std::vector<uint8_t> out;
    out.reserve(packet.size() + packet.size() / 64 + 2);
    out.push_back(0xC0);
    for (uint8_t b : packet) {
        if (b == 0xC0) {
            out.push_back(0xDB);
            out.push_back(0xDC);
        } else if (b == 0xDB) {
            out.push_back(0xDB);
            out.push_back(0xDD);
        } else {
            out.push_back(b);
        }
    }
    out.push_back(0xC0);
    return out;
}

void SlipDecoder::feed(const uint8_t* data, size_t n) {
    for (size_t i = 0; i < n; ++i) {
        const uint8_t b = data[i];
        if (b == 0xC0) {
            if (in_packet_ && !cur_.empty()) {
                done_.push_back(std::move(cur_));
                cur_.clear();
                in_packet_ = false;
            } else {
                // A start delimiter (or two in a row: the empty packet
                // between them is not a packet).
                in_packet_ = true;
                cur_.clear();
            }
            escape_ = false;
            continue;
        }
        if (!in_packet_) continue;  // noise between packets
        if (escape_) {
            escape_ = false;
            if (b == 0xDC) {
                cur_.push_back(0xC0);
            } else if (b == 0xDD) {
                cur_.push_back(0xDB);
            } else {
                ++bad_escapes_;
                in_packet_ = false;  // drop the damaged packet
                cur_.clear();
            }
            continue;
        }
        if (b == 0xDB) {
            escape_ = true;
            continue;
        }
        cur_.push_back(b);
    }
}

bool SlipDecoder::next(std::vector<uint8_t>& packet) {
    if (done_.empty()) return false;
    packet = std::move(done_.front());
    done_.pop_front();
    return true;
}

void SlipDecoder::clear() {
    in_packet_ = false;
    escape_ = false;
    cur_.clear();
    done_.clear();
}

bool parse_response(std::span<const uint8_t> pk, size_t expected_data, Response& out, std::string& error) {
    if (pk.size() < 8) {
        error = "reply too short";
        return false;
    }
    if (pk[0] != 0x01) {
        error = "not a reply";
        return false;
    }
    const size_t size = get_le16(&pk[2]);
    if (pk.size() != 8 + size) {
        error = "reply length field does not match the packet";
        return false;
    }
    size_t status_len = 0;
    if (size == expected_data + 4) {
        status_len = 4;
    } else if (size == expected_data + 2) {
        status_len = 2;
    } else if (size == 4 || size == 2) {
        // A failure reply carries no data, only the status.
        status_len = size;
    } else {
        error = "reply has " + std::to_string(size) + " bytes, expected " + std::to_string(expected_data) +
                " and the status";
        return false;
    }
    out.command = pk[1];
    out.value = get_le32(&pk[4]);
    const size_t data_len = size - status_len;
    out.data.assign(pk.begin() + 8, pk.begin() + 8 + data_len);
    out.failed = pk[8 + data_len];
    out.error = pk[8 + data_len + 1];
    if (!out.failed && data_len != expected_data) {
        error = "reply reports success but carries " + std::to_string(data_len) + " bytes, expected " +
                std::to_string(expected_data);
        return false;
    }
    return true;
}

std::string rom_error_text(uint8_t code) {
    // The ROM loader's error codes [DOC].
    switch (code) {
        case 0x05: return "received message is invalid (parameters or length)";
        case 0x06: return "failed to act on the message";
        case 0x07: return "invalid CRC in the message";
        case 0x08: return "flash write error (read back differs)";
        case 0x09: return "flash read error";
        case 0x0a: return "flash read length error";
        case 0x0b: return "deflate error";
        default: {
            char s[16];
            std::snprintf(s, sizeof s, "error 0x%02X", code);
            return s;
        }
    }
}

bool parse_security_info(std::span<const uint8_t> d, SecurityInfo& out, std::string& error) {
    if (d.size() < kSecurityInfoSize) {
        error = "security info is " + std::to_string(d.size()) + " bytes, expected " +
                std::to_string(kSecurityInfoSize) + " (a chip that reports its id)";
        return false;
    }
    SecurityInfo s;
    s.flags = get_le32(&d[0]);
    s.flash_crypt_cnt = d[4];
    s.chip_id = get_le32(&d[12]);
    s.eco_version = get_le32(&d[16]);
    out = s;
    return true;
}

bool parse_md5_hex(std::span<const uint8_t> t, Md5& out) {
    if (t.size() != 32) return false;
    auto nib = [](uint8_t c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
    };
    for (size_t i = 0; i < 16; ++i) {
        const int hi = nib(t[2 * i]), lo = nib(t[2 * i + 1]);
        if (hi < 0 || lo < 0) return false;
        out[i] = static_cast<uint8_t>(hi << 4 | lo);
    }
    return true;
}

}  // namespace flasher::esp32s31
