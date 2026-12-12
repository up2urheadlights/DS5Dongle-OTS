#include "operations.h"

#include <algorithm>
#include <cstdio>

namespace flasher {
namespace {

// Closes the erase/write window on every way out of a write job.
struct WindowGuard {
    Device& dev;
    WindowGuard(Device& d, uint32_t begin, uint32_t end) : dev(d) { dev.set_write_window(begin, end); }
    ~WindowGuard() { dev.set_write_window(0, 0); }
    WindowGuard(const WindowGuard&) = delete;
    WindowGuard& operator=(const WindowGuard&) = delete;
};

// The piece size read_verified() proves at a time against the ROM's hash:
// small enough that a bad read costs little to repeat.
constexpr uint32_t kHashPiece = 0x10000;

std::string kb(uint32_t bytes) { return std::to_string((bytes + 1023) / 1024) + " KB"; }

}  // namespace

bool all_ok(const std::vector<RegionResult>& r) {
    return !r.empty() && std::all_of(r.begin(), r.end(), [](const RegionResult& x) { return x.ok; });
}

std::string hex_addr(uint32_t v) {
    char s[16];
    std::snprintf(s, sizeof s, "0x%06X", v);
    return s;
}

std::vector<uint8_t> pad_to_sector(std::span<const uint8_t> image, uint32_t sector) {
    const size_t padded = (image.size() + sector - 1) / sector * sector;
    std::vector<uint8_t> out(image.begin(), image.end());
    out.resize(padded, 0xFF);
    return out;
}

std::vector<Span> split_by_layout(const std::vector<Span>& layout, uint32_t start, uint32_t end,
                                  const std::string& fallback) {
    std::vector<Span> sorted = layout;
    std::sort(sorted.begin(), sorted.end(), [](const Span& a, const Span& b) { return a.start < b.start; });
    std::vector<Span> out;
    uint32_t p = start;
    while (p < end) {
        const Span* in = nullptr;
        const Span* next = nullptr;
        for (const auto& s : sorted) {
            if (s.start <= p && p < s.end) {
                in = &s;
                break;
            }
            if (s.start > p && !next) next = &s;
        }
        if (in) {
            const uint32_t e = std::min(in->end, end);
            out.push_back({in->name, p, e});
            p = e;
        } else {
            const uint32_t e = next ? std::min(next->start, end) : end;
            out.push_back({fallback, p, e});
            p = e;
        }
    }
    return out;
}

std::span<const uint8_t> backup_bytes(const std::vector<BackupRegion>& backup, uint32_t start, uint32_t end) {
    for (const auto& r : backup) {
        if (r.span.start <= start && end <= r.span.end && r.data.size() == r.span.size() && start <= end) {
            return std::span<const uint8_t>(r.data).subspan(start - r.span.start, end - start);
        }
    }
    return {};
}

std::vector<uint8_t> read_verified(Device& dev, const Span& s, Reporter& rep) {
    const uint32_t len = s.size();
    if (len == 0) return {};
    const char* label = "Reading";
    std::optional<Md5> first = dev.flash_md5(s.start, std::min(len, kHashPiece));
    if (first) {
        // Read once, prove each piece against the ROM's own hash of it.
        std::vector<uint8_t> out;
        out.reserve(len);
        for (uint32_t off = 0; off < len; off += kHashPiece) {
            const uint32_t n = std::min(kHashPiece, len - off);
            std::optional<Md5> want = off == 0 ? first : dev.flash_md5(s.start + off, n);
            if (!want) throw FlashError("the boot ROM stopped answering its flash hash command");
            for (int attempt = 1;; ++attempt) {
                auto d = dev.read(s.start + off, n, [&](uint64_t done, uint64_t) { rep.progress(label, off + done, len); });
                if (d.size() == n && md5(d) == *want) {
                    out.insert(out.end(), d.begin(), d.end());
                    break;
                }
                if (attempt >= 4) {
                    throw FlashError("the flash at " + hex_addr(s.start + off) +
                                     " read back differently from the ROM's own hash every time");
                }
                rep.line("  A read of " + hex_addr(s.start + off) + " did not match the ROM's hash; reading it again.");
            }
        }
        return out;
    }
    // No hash in this ROM: read until two consecutive reads agree.
    std::vector<uint8_t> prev;
    for (int pass = 1; pass <= 4; ++pass) {
        const char* l = pass == 1 ? "Reading" : "Reading again to check";
        auto cur = dev.read(s.start, len, [&](uint64_t d, uint64_t t) { rep.progress(l, d, t); });
        if (!prev.empty()) {
            if (cur == prev) return cur;
            rep.line("  The two reads differ; reading once more.");
        }
        prev = std::move(cur);
    }
    throw FlashError("the flash read back differently every time");
}

std::vector<BackupRegion> take_backup(Device& dev, const std::vector<Span>& plan, Reporter& rep) {
    std::vector<BackupRegion> out;
    for (const auto& s : plan) {
        if (s.end <= s.start || s.end > dev.flash_size()) throw RefusedError("backup range " + s.name + " is not on the flash");
        rep.line("  " + s.name + ": " + hex_addr(s.start) + "-" + hex_addr(s.end) + " (" + kb(s.size()) + ")");
        out.push_back({s, read_verified(dev, s, rep)});
    }
    return out;
}

std::vector<RegionResult> verify_regions(Device& dev, const std::vector<Expectation>& ex, Reporter& rep) {
    std::vector<RegionResult> out;
    std::vector<size_t> to_read;
    bool hashing = true;
    for (size_t i = 0; i < ex.size(); ++i) {
        const auto& e = ex[i];
        RegionResult r{e.span.name, e.span.start, e.span.end, false, e.span.start, ""};
        if (e.bytes.size() != e.span.size() || e.span.end <= e.span.start) {
            r.method = "nothing to compare with";
            out.push_back(r);
            continue;
        }
        if (hashing) {
            const auto h = dev.flash_md5(e.span.start, e.span.size());
            if (!h) {
                hashing = false;
            } else if (*h == md5(e.bytes)) {
                r.ok = true;
                r.method = "ROM MD5";
                out.push_back(r);
                continue;
            } else {
                r.method = "ROM MD5 differs";
            }
        }
        out.push_back(r);
        to_read.push_back(i);
    }
    // Read back what the hash did not settle, adjacent ranges in one pass.
    std::sort(to_read.begin(), to_read.end(), [&](size_t a, size_t b) { return ex[a].span.start < ex[b].span.start; });
    for (size_t k = 0; k < to_read.size();) {
        size_t j = k + 1;
        while (j < to_read.size() && ex[to_read[j]].span.start == ex[to_read[j - 1]].span.end) ++j;
        const uint32_t a = ex[to_read[k]].span.start, b = ex[to_read[j - 1]].span.end;
        const auto rb = dev.read(a, b - a, [&](uint64_t d, uint64_t t) { rep.progress("Reading back to verify", d, t); });
        for (size_t m = k; m < j; ++m) {
            const size_t i = to_read[m];
            RegionResult& r = out[i];
            const auto& e = ex[i];
            const bool hash_differed = !r.method.empty();
            r.method = hash_differed ? "ROM MD5 differs, read back" : "read back";
            r.ok = rb.size() == b - a;
            if (!r.ok) continue;
            for (uint32_t addr = e.span.start; addr < e.span.end; ++addr) {
                if (rb[addr - a] != e.bytes[addr - e.span.start]) {
                    r.ok = false;
                    r.first_bad = addr;
                    break;
                }
            }
            // The ROM's hash and its read disagree: trust neither.
            if (r.ok && hash_differed) {
                r.ok = false;
                r.first_bad = e.span.start;
                r.method = "ROM MD5 differs although the read back matches";
            }
        }
        k = j;
    }
    return out;
}

std::vector<RegionResult> install_image(const Board& board, Device& dev, std::span<const uint8_t> image,
                                        const std::vector<BackupRegion>& backup, Reporter& rep) {
    const ImageCheck c = board.check_image(image);
    if (!c.ok) {
        throw RefusedError("the firmware image failed its checks: " +
                           (c.problems.empty() ? std::string("unknown") : c.problems.front()));
    }
    const auto padded = pad_to_sector(image);
    const uint32_t end = static_cast<uint32_t>(padded.size());
    // Asserted again here, independent of the back end's image check.
    if (end != c.write_end || end > board.install_limit() || end > dev.flash_size()) {
        throw RefusedError("refused: the write would reach " + hex_addr(end) + "; the limit is " +
                           hex_addr(board.install_limit()));
    }
    if (backup_bytes(backup, 0, end).empty()) {
        throw RefusedError("no backup covers " + hex_addr(0) + "-" + hex_addr(end) + ", which the write replaces");
    }
    for (const auto& k : c.keep) {
        if (k.start < end) throw RefusedError("refused: the write would reach " + k.name);
        if (backup_bytes(backup, k.start, k.end).empty()) throw RefusedError("no backup of " + k.name + " was taken");
    }
    {
        WindowGuard w(dev, 0, end);
        rep.line("  Erasing and writing " + hex_addr(0) + "-" + hex_addr(end - 1) + " (" + kb(end) + ")...");
        dev.program(0, padded, [&](uint64_t d, uint64_t t) { rep.progress("Writing", d, t); });
    }
    std::vector<Expectation> ex;
    for (const auto& part : split_by_layout(board.layout(), 0, end, "image")) {
        ex.push_back({part, std::span<const uint8_t>(padded).subspan(part.start, part.size())});
    }
    for (const auto& k : c.keep) {
        ex.push_back({{k.name + " unchanged", k.start, k.end}, backup_bytes(backup, k.start, k.end)});
    }
    return verify_regions(dev, ex, rep);
}

std::vector<RegionResult> restore_backup(const Board& board, Device& dev, const std::vector<BackupRegion>& regions,
                                         Reporter& rep) {
    if (regions.empty()) throw RefusedError("there is nothing to restore");
    for (const auto& r : regions) {
        std::string why;
        if (r.data.size() != r.span.size()) throw RefusedError("a backup region's size does not match its range");
        if (!board.restore_allowed(r.span.start, r.data.size(), why)) throw RefusedError(why);
    }
    for (const auto& r : regions) {
        WindowGuard w(dev, r.span.start, r.span.end);
        rep.line("  Erasing and writing " + hex_addr(r.span.start) + "-" + hex_addr(r.span.end - 1) + " (" +
                 kb(r.span.size()) + ")...");
        dev.program(r.span.start, r.data, [&](uint64_t d, uint64_t t) { rep.progress("Writing", d, t); });
    }
    std::vector<Expectation> ex;
    for (const auto& r : regions) {
        for (const auto& part : split_by_layout(board.layout(), r.span.start, r.span.end, r.span.name)) {
            ex.push_back({part, std::span<const uint8_t>(r.data).subspan(part.start - r.span.start, part.size())});
        }
    }
    return verify_regions(dev, ex, rep);
}

}  // namespace flasher
