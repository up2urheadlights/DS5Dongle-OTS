#include "backup_files.h"

#include <algorithm>
#include <cwchar>
#include <cwctype>
#include <filesystem>
#include <fstream>
#include <iterator>

#include "console.h"
#include "hash.h"

namespace flasher {
namespace {

bool ends_with_ci(const std::wstring& s, const std::wstring& suffix) {
    if (s.size() < suffix.size()) return false;
    for (size_t i = 0; i < suffix.size(); ++i) {
        if (std::towlower(s[s.size() - suffix.size() + i]) != std::towlower(suffix[i])) return false;
    }
    return true;
}

}  // namespace

std::wstring file_name_of(const std::wstring& path) {
    const auto slash = path.find_last_of(L"\\/");
    return slash == std::wstring::npos ? path : path.substr(slash + 1);
}

std::wstring dir_of(const std::wstring& path) {
    const auto slash = path.find_last_of(L"\\/");
    return slash == std::wstring::npos ? L"." : path.substr(0, slash);
}

std::wstring backup_file_name(const std::wstring& stem, uint32_t addr) {
    if (addr == 0) return stem + L".bin";
    wchar_t s[32];
    std::swprintf(s, 32, L"-at-0x%06X.bin", addr);
    return stem + s;
}

bool parse_backup_file_name(const std::wstring& name, std::wstring& stem, uint32_t& addr) {
    if (!ends_with_ci(name, L".bin")) return false;
    const std::wstring base = name.substr(0, name.size() - 4);
    const auto at = base.rfind(L"-at-0x");
    if (at != std::wstring::npos) {
        const std::wstring digits = base.substr(at + 6);
        const bool hex = !digits.empty() && digits.size() <= 8 &&
                         std::all_of(digits.begin(), digits.end(), [](wchar_t c) { return std::iswxdigit(c) != 0; });
        if (hex) {
            stem = base.substr(0, at);
            addr = static_cast<uint32_t>(std::wcstoul(digits.c_str(), nullptr, 16));
            return true;
        }
    }
    stem = base;
    addr = 0;
    return true;
}

std::vector<BackupFile> find_backup_set(const std::wstring& path) {
    std::vector<BackupFile> out;
    std::wstring stem;
    uint32_t addr = 0;
    if (!parse_backup_file_name(file_name_of(path), stem, addr)) {
        out.push_back({path, 0});
        return out;
    }
    const std::wstring dir = dir_of(path);
    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator(dir, ec)) {
        if (!entry.is_regular_file(ec)) continue;
        const std::wstring name = entry.path().filename().wstring();
        std::wstring s;
        uint32_t a = 0;
        if (!parse_backup_file_name(name, s, a)) continue;
        if (_wcsicmp(s.c_str(), stem.c_str()) != 0) continue;
        out.push_back({dir + L"\\" + name, a});
    }
    if (out.empty()) out.push_back({path, addr});
    std::sort(out.begin(), out.end(), [](const BackupFile& a, const BackupFile& b) { return a.addr < b.addr; });
    return out;
}

bool read_file(const std::wstring& path, std::vector<uint8_t>& out) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    out.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
    return true;
}

bool save_verified(const std::wstring& path, std::span<const uint8_t> data, std::string& hash) {
    {
        std::ofstream f(path, std::ios::binary | std::ios::trunc);
        if (!f) return false;
        f.write(reinterpret_cast<const char*>(data.data()), static_cast<std::streamsize>(data.size()));
        if (!f) return false;
    }
    std::vector<uint8_t> back;
    if (!read_file(path, back)) return false;
    hash = sha256_hex(data);
    if (sha256_hex(back) != hash) return false;
    std::ofstream s(path + L".sha256", std::ios::binary | std::ios::trunc);
    s << hash << " *" << narrow(file_name_of(path)) << "\r\n";
    return static_cast<bool>(s);
}

Sidecar check_sidecar(const std::wstring& path, const std::string& hash) {
    std::vector<uint8_t> side;
    if (!read_file(path + L".sha256", side)) return Sidecar::Missing;
    const std::string want(side.begin(), side.begin() + std::min<size_t>(64, side.size()));
    return _stricmp(want.c_str(), hash.c_str()) == 0 ? Sidecar::Matches : Sidecar::Differs;
}

}  // namespace flasher
