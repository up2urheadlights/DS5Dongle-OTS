// The ESP32 boot ROM's serial download protocol, as far as this program uses
// it: SLIP framing, the command packet, the response and its status bytes.
//
// Sources. No esptool code (GPL-2.0-or-later) was read for or copied into this
// file; it is written from:
//   [DOC]  Espressif, "Serial Protocol", esptool documentation, ESP32-S31
//          edition (docs.espressif.com/projects/esptool/en/latest/esp32s31/
//          advanced-topics/serial-protocol.html): SLIP, packet layouts, the
//          command table with its ROM/stub split, the data checksum (seed
//          0xEF), SYNC's payload, the ROM's 4 status bytes, GET_SECURITY_INFO's
//          layout, "ESP32-S31 is detected by using GET_SECURITY_INFO and its
//          chip-id value", "ESP32-S31 always initialises at 115200bps",
//          SPI_ATTACH required before flash access on the S31 ROM, the ROM's
//          SPI_FLASH_MD5 reply as 32 hex characters, the ROM error codes.
//   [ESF]  Espressif's esp-serial-flasher (Apache-2.0,
//          github.com/espressif/esp-serial-flasher, master 2026-12):
//          private_include/protocol.h (READ_FLASH_ROM = 0x0e with 64-byte
//          blocks, the packed command and response structs, the security
//          info flag bits), src/esp_targets.c (ESP32-S31: chip_id 32, the ROM
//          takes the fifth "encrypted" word in FLASH_BEGIN, SPI config 0),
//          src/protocol_serial.c (SPI_SET_PARAMS values), src/esp_loader.c
//          (ROM flash blocks of 1024 bytes, timeouts per MB), README (UART:
//          slow flash read and MD5 verify supported without the stub).
//          Facts only; no code from it is included.
//   [IDF]  ESP-IDF at 08e0d30a (Apache-2.0): esp_app_format.h (image header,
//          ESP_CHIP_ID_ESP32S31 = 0x0020), esp_rom/esp32s31/esp_rom_caps.h
//          (ESP_ROM_BOOTLOADER_OFFSET_FLASH 0x2000).
#pragma once

#include <cstdint>
#include <deque>
#include <span>
#include <string>
#include <vector>

#include "board.h"

namespace flasher::esp32s31 {

// Every command this program can send [DOC][ESF]. Anything else is refused by
// build_packet(), so no code path can emit it by mistake, in particular:
//   0x09 WRITE_REG - eFuses are burned and peripherals reconfigured through
//                    register writes, so no register write is ever sent
//   0x05-0x07 MEM_BEGIN/END/DATA - would load and run code in RAM (a stub)
//   0x04 FLASH_END, 0x0a READ_REG, 0x10-0x12 compressed writes
//   0xd0-0xd3 stub-only commands (whole-chip erase, region erase, ...)
enum Cmd : uint8_t {
    kFlashBegin = 0x02,       // erase size, blocks, block size, offset, encrypted (must be 0)
    kFlashData = 0x03,        // size, sequence, 0, 0, then data; checksum used
    kSync = 0x08,             // 07 07 12 20 + 32 x 55
    kSpiSetParams = 0x0b,     // id, total size, block, sector, page, status mask
    kSpiAttach = 0x0d,        // 0 (default pins), 0 (ROM's second word)
    kReadFlashRom = 0x0e,     // address, length (<= 64) -> 64 bytes
    kChangeBaudrate = 0x0f,   // new baud, 0 (ROM)
    kSpiFlashMd5 = 0x13,      // address, size, 0, 0 -> 32 hex characters
    kGetSecurityInfo = 0x14,  // -> flags, crypt count, key purposes, chip id, eco
};

inline constexpr uint32_t kChipIdEsp32s31 = 32;     // [ESF][IDF] 0x0020
inline constexpr uint32_t kRomBaud = 115200;        // [DOC]
inline constexpr uint32_t kReadBlock = 64;          // [ESF] READ_FLASH_ROM_DATA_SIZE
inline constexpr uint32_t kFlashBlock = 1024;       // [ESF] ROM_FLASH_BLOCK_SIZE

bool command_allowed(uint8_t cmd);
// The data checksum of FLASH_DATA: 0xEF XORed with every data byte [DOC].
uint8_t data_checksum(std::span<const uint8_t> data);

// The 8-byte request header (direction 0, command, size, checksum) and the
// payload, unencoded. Throws ProtocolError for a command outside the list,
// an encrypted FLASH_BEGIN, an SPI_ATTACH with custom pins, a SYNC that is
// not the documented pattern, and other malformed payloads.
std::vector<uint8_t> build_packet(uint8_t cmd, std::span<const uint8_t> payload, uint32_t checksum = 0);

// SLIP: 0xC0 at both ends; 0xC0 -> DB DC, 0xDB -> DB DD inside [DOC].
std::vector<uint8_t> slip_encode(std::span<const uint8_t> packet);

// Collects SLIP packets from a byte stream, skipping anything between them
// (the ROM's boot banner, line noise).
class SlipDecoder {
public:
    void feed(const uint8_t* data, size_t n);
    bool next(std::vector<uint8_t>& packet);
    void clear();
    uint32_t bad_escapes() const { return bad_escapes_; }

private:
    bool in_packet_ = false;
    bool escape_ = false;
    std::vector<uint8_t> cur_;
    std::deque<std::vector<uint8_t>> done_;
    uint32_t bad_escapes_ = 0;
};

struct Response {
    uint8_t command = 0;
    uint32_t value = 0;
    std::vector<uint8_t> data;
    uint8_t failed = 0;  // status byte: 0 success, 1 failure
    uint8_t error = 0;   // ROM error code when failed
};

// A response packet: direction 1, command, size, value, then `size` bytes of
// data whose last 4 (ROM, [DOC]) or 2 (as esp-serial-flasher reads it, [ESF])
// are status. expected_data is the length of the data before the status for
// this command; a reply whose size fits neither status length is rejected.
bool parse_response(std::span<const uint8_t> packet, size_t expected_data, Response& out, std::string& error);

std::string rom_error_text(uint8_t code);

// GET_SECURITY_INFO's data on chips that report a chip id [DOC][ESF]:
// flags (4), flash_crypt_cnt (1), key_purposes (7), chip_id (4), eco (4).
struct SecurityInfo {
    uint32_t flags = 0;
    uint8_t flash_crypt_cnt = 0;
    uint32_t chip_id = 0;
    uint32_t eco_version = 0;
    bool secure_boot() const { return (flags & (1u << 0)) != 0; }
    bool secure_download() const { return (flags & (1u << 2)) != 0; }
    // Any FLASH_CRYPT_CNT bit set: flash encryption is or has been enabled
    // (ESP-IDF enables it with an odd number of bits). Stricter than needed on
    // purpose: such a board is not one this tool writes.
    bool flash_encryption() const { return flash_crypt_cnt != 0; }
};
inline constexpr size_t kSecurityInfoSize = 20;
bool parse_security_info(std::span<const uint8_t> data, SecurityInfo& out, std::string& error);

// The ROM answers SPI_FLASH_MD5 with 32 hex characters [DOC].
bool parse_md5_hex(std::span<const uint8_t> text, Md5& out);

void put_le32(std::vector<uint8_t>& out, uint32_t v);
uint32_t get_le32(const uint8_t* p);
uint16_t get_le16(const uint8_t* p);

}  // namespace flasher::esp32s31
