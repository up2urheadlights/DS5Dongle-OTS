#include "hash.h"

#include <windows.h>
#include <bcrypt.h>

#include <algorithm>
#include <stdexcept>

namespace flasher {
namespace {

template <size_t N>
std::array<uint8_t, N> digest(LPCWSTR algorithm, std::span<const uint8_t> data) {
    BCRYPT_ALG_HANDLE alg = nullptr;
    BCRYPT_HASH_HANDLE h = nullptr;
    std::array<uint8_t, N> out{};
    bool ok = BCryptOpenAlgorithmProvider(&alg, algorithm, nullptr, 0) == 0 &&
              BCryptCreateHash(alg, &h, nullptr, 0, nullptr, 0, 0) == 0;
    size_t off = 0;
    while (ok && off < data.size()) {
        const ULONG n = static_cast<ULONG>(std::min<size_t>(data.size() - off, 1u << 30));
        ok = BCryptHashData(h, const_cast<PUCHAR>(data.data() + off), n, 0) == 0;
        off += n;
    }
    ok = ok && BCryptFinishHash(h, out.data(), static_cast<ULONG>(out.size()), 0) == 0;
    if (h) BCryptDestroyHash(h);
    if (alg) BCryptCloseAlgorithmProvider(alg, 0);
    if (!ok) throw std::runtime_error("hashing failed");
    return out;
}

std::string to_hex(std::span<const uint8_t> bytes, const char* digits) {
    std::string s;
    for (uint8_t b : bytes) {
        s.push_back(digits[b >> 4]);
        s.push_back(digits[b & 15]);
    }
    return s;
}

}  // namespace

std::string sha256_hex(std::span<const uint8_t> data) {
    const auto d = digest<32>(BCRYPT_SHA256_ALGORITHM, data);
    return to_hex(d, "0123456789ABCDEF");
}

Md5 md5(std::span<const uint8_t> data) { return digest<16>(BCRYPT_MD5_ALGORITHM, data); }

std::string md5_hex(const Md5& d) { return to_hex(d, "0123456789abcdef"); }

}  // namespace flasher
