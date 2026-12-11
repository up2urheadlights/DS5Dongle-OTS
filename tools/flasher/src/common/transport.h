// The byte pipe to a boot ROM: the real serial port (serial_port.cpp) or one
// of the simulated ROMs the tests and --self-test use.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <stdexcept>

namespace flasher {

struct UsbId {
    unsigned vid = 0, pid = 0;
};

class IoError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

class Transport {
public:
    virtual ~Transport() = default;
    // Throws IoError if the port is gone.
    virtual void write(std::span<const uint8_t> data) = 0;
    // Reads up to n bytes, returning when n have arrived or timeout_ms has
    // passed in total. Returns the number read (fewer on timeout).
    virtual size_t read(uint8_t* buf, size_t n, uint32_t timeout_ms) = 0;
    // Returns as soon as at least one byte is there (up to n), or 0 once
    // timeout_ms has passed with nothing received. For framed protocols whose
    // packet length is not known in advance (SLIP).
    virtual size_t read_some(uint8_t* buf, size_t n, uint32_t timeout_ms) = 0;
    // Drops anything received and not yet read.
    virtual void purge() = 0;
    virtual void set_dtr(bool on) = 0;
    virtual void set_rts(bool on) = 0;
    // Both modem lines in one request, so a board's auto-reset circuit sees
    // no intermediate state between the two (see esp_rom_client.cpp).
    virtual void set_lines(bool dtr, bool rts) = 0;
    virtual void set_baud(uint32_t baud) = 0;
    virtual void sleep_ms(uint32_t ms) = 0;
};

}  // namespace flasher
