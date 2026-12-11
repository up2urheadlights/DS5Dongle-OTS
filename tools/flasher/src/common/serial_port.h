// A boot ROM's serial port, through the Win32 COM API, and the SetupAPI
// lookup that finds it by USB id.
#pragma once

#include <string>
#include <vector>

#include "transport.h"

namespace flasher {

class SerialPort : public Transport {
public:
    // Opens e.g. "COM4" at the given baud, 8N1, no flow control, DTR and RTS
    // both asserted (what Windows does on open anyway). Throws IoError.
    SerialPort(const std::wstring& name, uint32_t baud);
    ~SerialPort() override;
    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    void write(std::span<const uint8_t> data) override;
    size_t read(uint8_t* buf, size_t n, uint32_t timeout_ms) override;
    size_t read_some(uint8_t* buf, size_t n, uint32_t timeout_ms) override;
    void purge() override;
    void set_dtr(bool on) override;
    void set_rts(bool on) override;
    void set_lines(bool dtr, bool rts) override;
    void set_baud(uint32_t baud) override;
    void sleep_ms(uint32_t ms) override;

private:
    void set_timeouts(bool some, uint32_t timeout_ms);
    void* h_ = nullptr;
    bool cur_some_ = false;
    uint32_t cur_timeout_ = 0xFFFFFFFF;
};

struct RomPort {
    std::wstring com;           // "COM4"
    std::wstring description;   // Device Manager's friendly name
};

// Present serial ports whose USB hardware id carries one of the ids. Looks
// up the Ports class through SetupAPI; needs no admin rights.
std::vector<RomPort> find_ports_by_usb_id(const std::vector<UsbId>& ids);

// True if a hardware id string ("USB\VID_349B&PID_6160&REV_0100") names the id.
bool hardware_id_matches(const std::wstring& hardware_id, UsbId id);

}  // namespace flasher
