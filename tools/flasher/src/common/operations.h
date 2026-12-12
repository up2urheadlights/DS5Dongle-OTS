// The flasher's jobs, the same for every board, built on Board and Device with
// no console code so the tests and --self-test run them against a simulated
// ROM.
#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "board.h"

namespace flasher {

// A piece of a backup: a flash range and the bytes it held.
struct BackupRegion {
    Span span;
    std::vector<uint8_t> data;
};

// The image padded with 0xFF to a whole number of sectors.
std::vector<uint8_t> pad_to_sector(std::span<const uint8_t> image, uint32_t sector = 0x1000);

// [start, end) cut at the layout's boundaries, each piece named after the
// layout area it lies in (an area not in the layout keeps `fallback`).
std::vector<Span> split_by_layout(const std::vector<Span>& layout, uint32_t start, uint32_t end,
                                  const std::string& fallback);

// The backup's bytes for [start, end), or an empty span if no single backup
// region covers all of it.
std::span<const uint8_t> backup_bytes(const std::vector<BackupRegion>& backup, uint32_t start, uint32_t end);

// Reads a range and proves the copy before anyone relies on it. With a ROM
// MD5 command: 64 KB at a time, each piece hashed by the ROM and compared,
// a piece that disagrees read again (at most 4 reads). Without one: the whole
// range read until two consecutive reads agree (at most 4 reads).
std::vector<uint8_t> read_verified(Device& dev, const Span& span, Reporter& rep);

std::vector<BackupRegion> take_backup(Device& dev, const std::vector<Span>& plan, Reporter& rep);

struct Expectation {
    Span span;
    std::span<const uint8_t> bytes;  // what [span.start, span.end) must hold
};

// Checks each range: by the ROM's MD5 where the ROM has one (a mismatch is
// then read back to find the first differing byte), otherwise by reading
// back. Adjacent ranges are read back in one pass.
std::vector<RegionResult> verify_regions(Device& dev, const std::vector<Expectation>& expect, Reporter& rep);

// Writes a checked image at 0x0: refuses an image the board rejects, a write
// that would reach the board's install limit, and a backup that does not
// cover both the write and the keep regions; erases and writes exactly
// [0, write_end), then checks every layout area of it against the image and
// every keep region against the backup.
std::vector<RegionResult> install_image(const Board& board, Device& dev, std::span<const uint8_t> image,
                                        const std::vector<BackupRegion>& backup, Reporter& rep);

// Writes backup regions back where they came from (each allowed by the
// board), then checks each layout area against them.
std::vector<RegionResult> restore_backup(const Board& board, Device& dev, const std::vector<BackupRegion>& regions,
                                         Reporter& rep);

std::string hex_addr(uint32_t v);  // "0x378000"

}  // namespace flasher
