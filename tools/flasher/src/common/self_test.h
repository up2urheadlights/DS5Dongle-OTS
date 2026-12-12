// --self-test: everything the flasher does except open a serial port, for
// whichever board the EXE is built for. Checks the embedded image, then runs
// connect -> backup -> install -> verify -> finish -> reconnect -> restore
// against the board's simulated ROM, with a failed connection, a corrupted
// read and a lost reply injected, and checks that nothing outside the write
// was touched and that no refused command ever reached the ROM.
#pragma once

#include <cstdint>
#include <span>

#include "board.h"

namespace flasher {

bool run_self_test(const Board& board, std::span<const uint8_t> image, Reporter& rep);

// A deterministic stand-in for a board's original flash with no 0xFF runs.
std::vector<uint8_t> fake_original_flash(uint32_t size, uint32_t seed = 0x12345678u);

}  // namespace flasher
