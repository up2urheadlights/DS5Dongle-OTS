// The Maple ESP32-S31 Alef flash layout and the checks the embedded image
// (idf.py merge-bin's output, flashed at 0x0) must pass before anything is
// written.
//
// Sources: ports/esp32s31/partitions.csv and sdkconfig.defaults (this repo);
// ESP-IDF at 08e0d30a (Apache-2.0): esp_rom/esp32s31/esp_rom_caps.h
// (ESP_ROM_BOOTLOADER_OFFSET_FLASH 0x2000), partition_table/Kconfig.projbuild
// (PARTITION_TABLE_OFFSET default 0x8000), esp_flash_partitions.h (entry
// magic 0x50AA, MD5 entry 0xEBEB with the digest 16 bytes in, table at most
// 0xC00 bytes), esp_app_format.h (the 24-byte image header, chip id 0x0020),
// bootloader_support/src/esp32s31/bootloader_esp32s31.c (spi_speed 0xF =
// 80 MHz on this chip), esptool_py/Kconfig.projbuild (a QIO build's header
// says DIO; the bootloader switches to quad itself).
#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "board.h"

namespace flasher::esp32s31 {

namespace layout {
inline constexpr uint32_t kFlashSize = 0x1000000;  // ESP32-S31-WROOM-3: 16 MB
inline constexpr uint32_t kSector = 0x1000;
inline constexpr uint32_t kBootloader = 0x2000;
inline constexpr uint32_t kPartitionTable = 0x8000;
inline constexpr uint32_t kPartitionTableMax = 0xC00;
// partitions.csv as ESP-IDF's gen_esp32part lays it out.
inline constexpr uint32_t kNvs = 0x9000, kNvsSize = 0x6000;
inline constexpr uint32_t kPhy = 0xF000, kPhySize = 0x1000;
inline constexpr uint32_t kApp = 0x10000, kAppSize = 0x400000;
inline constexpr uint32_t kConfig = 0x410000, kConfigSize = 0x1000;     // settings
inline constexpr uint32_t kBtstack = 0x411000, kBtstackSize = 0x4000;   // pairings
// A normal flash must end before this, so settings and pairings survive.
inline constexpr uint32_t kPairingStore = kConfig;
inline constexpr uint32_t kPairingEnd = kBtstack + kBtstackSize;
}  // namespace layout

// The image header fields the flash parameters live in [IDF esp_app_format.h].
struct ImageHeader {
    uint8_t magic = 0;          // 0xE9
    uint8_t segments = 0;
    uint8_t spi_mode = 0;       // 2 = DIO
    uint8_t spi_speed = 0;      // low nibble of byte 3; 0xF = 80 MHz on the S31
    uint8_t spi_size = 0;       // high nibble of byte 3; 4 = 16 MB
    uint16_t chip_id = 0;       // bytes 12-13
    uint8_t hash_appended = 0;  // byte 23
};
bool parse_image_header(std::span<const uint8_t> at, ImageHeader& out);

// The header values the esptool command in ports/esp32s31/README.md writes
// (--flash-mode dio --flash-freq 80m --flash-size 16MB). The image the build
// makes already carries them (flasher_args.json; measured in the bootloader
// built at dc9d6af: e9 03 02 4f ... chip id 20 00), so this program writes
// the image unchanged and refuses one that says anything else, rather than
// patching the header and its appended SHA-256.
inline constexpr uint8_t kModeDio = 2;
inline constexpr uint8_t kSpeed80m = 0xF;
inline constexpr uint8_t kSize16m = 4;
inline constexpr uint16_t kImageChipId = 0x0020;

struct EspPartition {
    uint8_t type = 0, subtype = 0;
    uint32_t offset = 0, size = 0;
    std::string label;
    uint32_t flags = 0;
};

// ESP-IDF partition table: 32-byte entries (magic 0x50AA, type, subtype,
// offset, size, label[16], flags), then an MD5 entry (0xEBEB, 14 x 0xFF, the
// MD5 of every entry before it), then 0xFF. The MD5 entry is required.
bool parse_partition_table(std::span<const uint8_t> table, std::vector<EspPartition>& out, std::string& error);

// Named areas covering the 16 MB, for the per-region reports.
std::vector<Span> alef_layout();

// Every check on a merged image: the bootloader header (magic, DIO, 80 MHz,
// 16 MB, chip id ESP32-S31), the partition table (valid, its MD5 right, the
// partitions where partitions.csv puts them), the app header, the app inside
// its partition, and the whole erase range below the settings and pairings.
ImageCheck check_alef_image(std::span<const uint8_t> image);

}  // namespace flasher::esp32s31
