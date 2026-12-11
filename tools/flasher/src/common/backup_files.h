// Backup files on disk. A backup is one or more raw .bin files, each the
// exact bytes of one flash range, so each can also be written back by hand
// with the vendor's tool at the address it came from:
//
//   <stem>.bin                 the range starting at 0x0
//   <stem>-at-0x410000.bin     a range starting elsewhere
//
// Every file gets a "<SHA-256> *<name>" sidecar (<file>.sha256) written after
// the file was read back from disk and compared. Dropping any one file of a
// set onto the flasher restores the whole set.
#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace flasher {

std::wstring backup_file_name(const std::wstring& stem, uint32_t addr);

// Splits a file name (no directory) into its set's stem and the address its
// range starts at. False for a name that is not a .bin file.
bool parse_backup_file_name(const std::wstring& file_name, std::wstring& stem, uint32_t& addr);

struct BackupFile {
    std::wstring path;
    uint32_t addr = 0;
};

// Every file of the set `path` belongs to, in address order (path itself
// included even if it does not follow the naming).
std::vector<BackupFile> find_backup_set(const std::wstring& path);

bool read_file(const std::wstring& path, std::vector<uint8_t>& out);

// Writes data, reads it back from disk and compares the SHA-256, then writes
// the .sha256 sidecar. Returns the hash in `hash`.
bool save_verified(const std::wstring& path, std::span<const uint8_t> data, std::string& hash);

enum class Sidecar { Missing, Matches, Differs };
Sidecar check_sidecar(const std::wstring& path, const std::string& hash);

std::wstring file_name_of(const std::wstring& path);
std::wstring dir_of(const std::wstring& path);

}  // namespace flasher
