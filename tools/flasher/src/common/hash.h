// SHA-256 and MD5 through Windows' own CNG (bcrypt.dll): no third-party code.
// MD5 is here only because the ESP32 boot ROM's flash-hash command answers in
// MD5; nothing relies on it for security.
#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <string>

namespace flasher {

using Md5 = std::array<uint8_t, 16>;

// Upper-case hex, as PowerShell's Get-FileHash prints it.
std::string sha256_hex(std::span<const uint8_t> data);

Md5 md5(std::span<const uint8_t> data);
std::string md5_hex(const Md5& digest);  // lower case

}  // namespace flasher
