// The seam between the flasher's two halves.
//
// The FRONT END (this directory) is the same for every board: the guided
// wizard, the backup (taken and proven before anything is written, saved and
// re-read from disk), the region-by-region verify, restore from a backup,
// the refusal to write without a backup or past a board's pairing store, the
// session log and the --self-test framework.
//
// A BACK END (bl616/, esp32s31/) supplies one Board: how to find its boot ROM's
// port, how to connect (handshake, chip checks), the Device that reads, hashes
// and programs its flash, the image checks and the flash layout, and a
// simulated ROM for the tests. A feature added to the front end therefore
// reaches every board's EXE.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include "hash.h"
#include "transport.h"

namespace flasher {

using Progress = std::function<void(uint64_t done, uint64_t total)>;

class FlashError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};
// No answer from the boot ROM: worth asking the user to replug and try again.
class HandshakeError : public FlashError {
public:
    using FlashError::FlashError;
};
// The chip, its flash, the image or the request is not one this tool may
// write (wrong chip, secure boot, a range outside the allowed window...).
class RefusedError : public FlashError {
public:
    using FlashError::FlashError;
};

// A protocol layer refused to build a frame (a command or an argument outside
// what this program may send). Never caught and retried.
class ProtocolError : public FlashError {
public:
    using FlashError::FlashError;
};

// A named byte range [start, end) of the flash.
struct Span {
    std::string name;
    uint32_t start = 0, end = 0;
    uint32_t size() const { return end - start; }
};

struct RegionResult {
    std::string name;
    uint32_t start = 0, end = 0;  // [start, end)
    bool ok = false;
    uint32_t first_bad = 0;  // valid when !ok and known
    std::string method;      // "read back" or "ROM MD5"
};
bool all_ok(const std::vector<RegionResult>& r);

class Reporter {
public:
    virtual ~Reporter() = default;
    virtual void line(const std::string& text) = 0;
    virtual void progress(const char* label, uint64_t done, uint64_t total) = 0;
};

// What a back end found in an image it is asked to write at 0x0.
struct ImageCheck {
    bool ok = false;
    std::vector<std::string> problems;
    std::vector<std::string> info;  // shown by --self-test
    uint32_t size = 0;
    // The image padded to a whole sector: [0, write_end) is erased and written.
    uint32_t write_end = 0;
    // Regions an install must leave exactly as they were (pairings,
    // settings), compared with the backup after writing.
    std::vector<Span> keep;
};

// One chip, connected and identified, in its boot ROM.
class Device {
public:
    virtual ~Device() = default;
    // Goes into backup file names; may be empty.
    virtual std::string id() const = 0;
    virtual uint32_t flash_size() const = 0;
    virtual std::vector<uint8_t> read(uint32_t addr, uint32_t len, const Progress& progress) = 0;
    // The ROM's own MD5 of a flash range, or nullopt when this ROM has no such
    // command (the front end then compares by reading back).
    virtual std::optional<Md5> flash_md5(uint32_t addr, uint32_t len) = 0;
    // Erase and program are refused outside [begin, end). The window starts
    // empty; the front end opens it only around a write it has checked.
    virtual void set_write_window(uint32_t begin, uint32_t end) = 0;
    // Erases [addr, addr + data.size()) and writes data there. Sector-aligned.
    virtual void program(uint32_t addr, std::span<const uint8_t> data, const Progress& progress) = 0;
    // After a successful job: leave the boot ROM if the board can (ESP32: a
    // hard reset into the app over RTS); nothing for boards that cannot.
    virtual void finish(Reporter& rep) = 0;
};

// An in-memory boot ROM, for the tests and --self-test.
struct SimFaults {
    int failed_connects = 0;   // ignore this many connection attempts first
    int corrupt_read_at = -1;  // flip a bit in the Nth flash read reply (0-based)
    int drop_reply_at = -1;    // send no reply to the Nth command (0-based)
};

class SimulatedChip : public Transport {
public:
    virtual const std::vector<uint8_t>& flash() const = 0;
    // Lowest and highest+1 address any erase or write changed; equal if none.
    virtual uint32_t touched_begin() const = 0;
    virtual uint32_t touched_end() const = 0;
    // Commands the protocol layer must never let out (eFuse, chip erase,
    // register writes, RAM code...): any count above 0 is a failure.
    virtual uint32_t refused_commands_seen() const = 0;
    virtual uint32_t unknown_commands() const = 0;
    virtual uint32_t bad_frames() const = 0;
    // Times the chip was reset into its application (ESP32 hard reset).
    virtual uint32_t app_starts() const = 0;
};

// Every sentence of the wizard that depends on the board.
struct BoardText {
    std::wstring product;          // "Haute42 Adapter 4DS"
    std::wstring thing;            // "the adapter" / "the Alef"
    std::wstring thing_cap;        // "The adapter" / "The Alef"
    std::string file_prefix;       // backup and log file names
    std::wstring port_word;        // "boot-mode port" / "UART port"
    std::wstring time_estimate;    // "about a minute"
    std::vector<std::wstring> intro;            // what an install does
    std::vector<std::wstring> connect_steps;    // how to present the ROM's port
    std::vector<std::wstring> not_found;        // when the port never shows up
    std::vector<std::wstring> retry_steps;      // before a reconnect attempt
    std::vector<std::wstring> next_steps;       // after a PASS install
    std::vector<std::wstring> after_other_job;  // after a PASS backup or restore
    std::wstring backup_what;      // "everything on the adapter"
    std::wstring keep_backup_why;  // why the backup file matters
    std::wstring restore_warning;  // what a restore replaces
};

class Board {
public:
    virtual ~Board() = default;
    virtual const BoardText& text() const = 0;
    virtual std::string id() const = 0;  // "haute", "alef"
    virtual uint32_t flash_size() const = 0;
    // The first byte an install must never reach (the pairing store).
    virtual uint32_t install_limit() const = 0;
    // Named areas covering the whole flash, for the per-region reports.
    virtual std::vector<Span> layout() const = 0;
    virtual ImageCheck check_image(std::span<const uint8_t> image) const = 0;
    // What is read and saved before an install: everything the write
    // replaces plus everything check.keep names.
    virtual std::vector<Span> backup_plan(const ImageCheck& check) const = 0;
    // Whether a saved backup region may be written back at addr.
    virtual bool restore_allowed(uint32_t addr, size_t len, std::string& why) const = 0;

    // The USB ids of the serial port the ROM is reached through.
    virtual std::vector<UsbId> usb_ids() const = 0;
    virtual uint32_t open_baud() const = 0;
    // Device::finish() starts the application (checked by --self-test).
    virtual bool resets_into_app() const = 0;
    // Connects over an open port (handshake or reset + sync, chip checks).
    // Throws HandshakeError when the ROM does not answer, RefusedError for a
    // chip this tool must not write.
    virtual std::unique_ptr<Device> connect(Transport& t, Reporter& rep) const = 0;
    virtual std::unique_ptr<SimulatedChip> simulate(std::vector<uint8_t> flash, const SimFaults& faults) const = 0;
};

std::unique_ptr<Board> make_haute_board();
std::unique_ptr<Board> make_alef_board();
// "haute" or "alef"; nullptr for anything else.
std::unique_ptr<Board> make_board(const std::string& id);

}  // namespace flasher
