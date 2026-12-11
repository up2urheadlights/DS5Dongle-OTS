#include "alef_image.h"

#include <cstdio>
#include <cstring>

#include "esp_protocol.h"
#include "hash.h"
#include "operations.h"

namespace flasher::esp32s31 {
namespace {

struct Expected {
    const char* label;
    uint8_t type, subtype;
    uint32_t offset, size;
};

// ports/esp32s31/partitions.csv.
const Expected kExpected[] = {
    {"nvs", 0x01, 0x02, layout::kNvs, layout::kNvsSize},
    {"phy_init", 0x01, 0x01, layout::kPhy, layout::kPhySize},
    {"factory", 0x00, 0x00, layout::kApp, layout::kAppSize},
    {"config", 0x01, 0x40, layout::kConfig, layout::kConfigSize},
    {"btstack", 0x01, 0x41, layout::kBtstack, layout::kBtstackSize},
};

}  // namespace

bool parse_image_header(std::span<const uint8_t> at, ImageHeader& h) {
    if (at.size() < 24) return false;
    h.magic = at[0];
    h.segments = at[1];
    h.spi_mode = at[2];
    h.spi_speed = at[3] & 0x0F;
    h.spi_size = at[3] >> 4;
    h.chip_id = get_le16(&at[12]);
    h.hash_appended = at[23];
    return h.magic == 0xE9;
}

bool parse_partition_table(std::span<const uint8_t> t, std::vector<EspPartition>& out, std::string& error) {
    out.clear();
    if (t.size() < layout::kPartitionTableMax) {
        error = "partition table is cut short";
        return false;
    }
    for (uint32_t off = 0; off + 32 <= layout::kPartitionTableMax; off += 32) {
        const uint8_t* e = &t[off];
        const uint16_t magic = get_le16(e);
        if (magic == 0x50AA) {
            EspPartition p;
            p.type = e[2];
            p.subtype = e[3];
            p.offset = get_le32(e + 4);
            p.size = get_le32(e + 8);
            const char* label = reinterpret_cast<const char*>(e + 12);
            p.label.assign(label, strnlen(label, 16));
            p.flags = get_le32(e + 28);
            out.push_back(p);
            continue;
        }
        if (magic == 0xEBEB) {
            for (int i = 2; i < 16; ++i) {
                if (e[i] != 0xFF) {
                    error = "partition table MD5 entry is malformed";
                    return false;
                }
            }
            const Md5 want = md5(t.subspan(0, off));
            if (std::memcmp(want.data(), e + 16, 16) != 0) {
                error = "partition table MD5 does not match";
                return false;
            }
            if (out.empty()) {
                error = "partition table has no entries";
                return false;
            }
            return true;
        }
        error = magic == 0xFFFF ? "partition table has no MD5 entry" : "partition table entry has a bad magic";
        return false;
    }
    error = "partition table has no end";
    return false;
}

std::vector<Span> alef_layout() {
    using namespace layout;
    return {{"before the bootloader (unused)", 0, kBootloader},
            {"bootloader", kBootloader, kPartitionTable},
            {"partition table", kPartitionTable, kNvs},
            {"nvs", kNvs, kPhy},
            {"phy_init", kPhy, kApp},
            {"app (factory partition)", kApp, kApp + kAppSize},
            {"settings (config partition)", kConfig, kConfig + kConfigSize},
            {"pairings (btstack partition)", kBtstack, kBtstack + kBtstackSize},
            {"rest of flash (unused)", kPairingEnd, kFlashSize}};
}

ImageCheck check_alef_image(std::span<const uint8_t> img) {
    using namespace layout;
    ImageCheck c;
    auto fail = [&](std::string s) { c.problems.push_back(std::move(s)); };

    if (img.size() > kFlashSize) {
        fail("image is " + std::to_string(img.size()) + " bytes, larger than the 16 MB flash");
        return c;
    }
    c.size = static_cast<uint32_t>(img.size());
    c.write_end = (c.size + kSector - 1) / kSector * kSector;
    if (c.size <= kApp + 0x100) {
        fail("image has no app after 0x10000");
        return c;
    }

    ImageHeader b;
    if (!parse_image_header(img.subspan(kBootloader), b)) {
        fail("no bootloader image header at 0x2000");
    } else {
        char s[160];
        std::snprintf(s, sizeof s,
                      "bootloader header: mode %u, speed 0x%X, size code %u, chip id 0x%04X, %u segments%s",
                      b.spi_mode, b.spi_speed, b.spi_size, b.chip_id, b.segments,
                      b.hash_appended ? ", SHA-256 appended" : "");
        c.info.push_back(s);
        if (b.chip_id != kImageChipId) fail("the bootloader is not built for the ESP32-S31");
        if (b.spi_mode != kModeDio) fail("the bootloader header's flash mode is not DIO");
        if (b.spi_speed != kSpeed80m) fail("the bootloader header's flash speed is not 80 MHz");
        if (b.spi_size != kSize16m) fail("the bootloader header's flash size is not 16 MB");
    }

    std::vector<EspPartition> parts;
    std::string err;
    if (!parse_partition_table(img.subspan(kPartitionTable, kPartitionTableMax), parts, err)) {
        fail(err);
    } else {
        for (const auto& p : parts) {
            char s[128];
            std::snprintf(s, sizeof s, "partition %s (type %u/0x%02X) at 0x%06X, %u bytes", p.label.c_str(), p.type,
                          p.subtype, p.offset, p.size);
            c.info.push_back(s);
        }
        for (const auto& want : kExpected) {
            const EspPartition* got = nullptr;
            for (const auto& p : parts) {
                if (p.label == want.label) got = &p;
            }
            if (!got || got->type != want.type || got->subtype != want.subtype || got->offset != want.offset ||
                got->size != want.size) {
                fail(std::string("partition ") + want.label + " is not where partitions.csv puts it (" +
                     hex_addr(want.offset) + ", " + std::to_string(want.size) + " bytes)");
            }
        }
    }

    ImageHeader a;
    if (!parse_image_header(img.subspan(kApp), a)) {
        fail("no app image header at 0x10000");
    } else if (a.chip_id != kImageChipId) {
        fail("the app is not built for the ESP32-S31");
    }
    if (c.size - kApp > kAppSize) {
        fail("app (" + std::to_string(c.size - kApp) + " bytes) is larger than its partition (" +
             std::to_string(kAppSize) + ")");
    }
    if (c.write_end > kPairingStore) {
        fail("image would erase up to " + hex_addr(c.write_end) + ", into the settings and pairings at " +
             hex_addr(kPairingStore));
    }
    c.ok = c.problems.empty();
    if (c.ok) {
        c.keep.push_back({"settings (config partition)", kConfig, kConfig + kConfigSize});
        c.keep.push_back({"pairings (btstack partition)", kBtstack, kBtstack + kBtstackSize});
    }
    return c;
}

}  // namespace flasher::esp32s31
