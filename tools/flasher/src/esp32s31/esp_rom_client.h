// One session with the ESP32-S31 boot ROM over a USB-UART bridge, command by
// command, without the flasher stub (every Alef test was flashed --no-stub).
#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "esp_protocol.h"
#include "transport.h"

namespace flasher::esp32s31 {

// The ROM answered with a failure status.
class RomRejected : public FlashError {
public:
    RomRejected(uint8_t cmd, uint8_t code);
    uint8_t command() const { return cmd_; }
    uint8_t code() const { return code_; }

private:
    uint8_t cmd_, code_;
};

// A reply to the command that does not have the documented shape.
class BadReply : public FlashError {
public:
    using FlashError::FlashError;
};

class EspRomClient {
public:
    explicit EspRomClient(Transport& t) : t_(t) {}

    // Resets the chip into its serial download boot through the board's
    // auto-download circuit and syncs. boot_hold_ms is how long BOOT stays low
    // after reset is released. Returns false if SYNC got no answer.
    bool enter_download_mode(uint32_t boot_hold_ms);
    SecurityInfo get_security_info();
    // Asks the ROM for a new baud rate, then follows it on the host side.
    void change_baud(uint32_t baud);
    void spi_attach();
    void spi_set_params(uint32_t flash_size);

    std::vector<uint8_t> read(uint32_t addr, uint32_t len, const Progress& progress = {});
    // nullopt once the ROM has rejected the command or answered it in a shape
    // other than 32 hex characters (it is not asked again).
    std::optional<Md5> md5(uint32_t addr, uint32_t len);

    // FLASH_BEGIN (which erases) and FLASH_DATA are refused outside
    // [begin, end). The window starts empty.
    void set_write_window(uint32_t begin, uint32_t end);
    void program(uint32_t addr, std::span<const uint8_t> data, const Progress& progress = {});

    // RTS pulses the chip's EN with BOOT released: it starts its application.
    void hard_reset();

    uint64_t retries() const { return retries_; }

private:
    bool sync();
    void send(uint8_t cmd, std::span<const uint8_t> payload, uint32_t checksum);
    // Waits for the reply to cmd. False on timeout; throws BadReply for a
    // reply to cmd that does not parse.
    bool wait_reply(uint8_t cmd, size_t expect_data, uint32_t timeout_ms, Response& r);
    // Sends and waits, up to `attempts` times. Throws RomRejected for a
    // failure status on the last attempt, FlashError for no reply.
    Response command(uint8_t cmd, std::span<const uint8_t> payload, size_t expect_data, uint32_t timeout_ms,
                     uint32_t checksum = 0, int attempts = 3);
    void drain(uint32_t ms);
    void check_window(uint32_t start, uint64_t end_exclusive) const;

    Transport& t_;
    SlipDecoder dec_;
    uint32_t win_begin_ = 0, win_end_ = 0;
    bool md5_rejected_ = false;
    uint64_t retries_ = 0;
};

}  // namespace flasher::esp32s31
