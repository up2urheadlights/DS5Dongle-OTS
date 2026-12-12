#include "self_test.h"

#include <algorithm>

#include "operations.h"

namespace flasher {
namespace {

bool check(Reporter& rep, bool ok, const std::string& what) {
    rep.line(std::string(ok ? "  ok    " : "  FAIL  ") + what);
    return ok;
}

}  // namespace

std::vector<uint8_t> fake_original_flash(uint32_t size, uint32_t seed) {
    std::vector<uint8_t> f(size);
    uint32_t x = seed;
    for (auto& b : f) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        b = static_cast<uint8_t>(x & 0x7F);
    }
    return f;
}

bool run_self_test(const Board& board, std::span<const uint8_t> image, Reporter& rep) {
    bool all = true;
    const ImageCheck r = board.check_image(image);
    for (const auto& p : r.problems) rep.line("  problem: " + p);
    all &= check(rep, r.ok, "embedded image passes every layout check");
    if (!r.ok) return false;
    for (const auto& i : r.info) rep.line("        " + i);
    all &= check(rep, r.write_end <= board.install_limit(),
                 "write range 0x000000-" + hex_addr(r.write_end) + " ends before the pairing store at " +
                     hex_addr(board.install_limit()));
    for (const auto& k : r.keep) {
        all &= check(rep, k.start >= r.write_end, k.name + " " + hex_addr(k.start) + "-" + hex_addr(k.end) +
                                                      " lies outside the write");
    }

    const auto original = fake_original_flash(board.flash_size());
    SimFaults faults;
    faults.failed_connects = 1;
    faults.corrupt_read_at = 5;
    faults.drop_reply_at = 40;
    auto sim = board.simulate(original, faults);
    try {
        auto dev = board.connect(*sim, rep);
        all &= check(rep, dev->flash_size() == board.flash_size(),
                     "connect: " + std::to_string(board.flash_size() / 1048576) + " MB flash, after one failed attempt");
        const auto plan = board.backup_plan(r);
        const auto backup = take_backup(*dev, plan, rep);
        bool same = !backup.empty();
        for (const auto& b : backup) {
            same &= std::equal(b.data.begin(), b.data.end(), original.begin() + b.span.start) &&
                    b.data.size() == b.span.size();
        }
        all &= check(rep, same, "backup equals the flash, despite one corrupted read");
        const auto regions = install_image(board, *dev, image, backup, rep);
        for (const auto& g : regions) {
            all &= check(rep, g.ok, "verify " + g.name + " " + hex_addr(g.start) + "-" + hex_addr(g.end) + " (" +
                                        g.method + ")");
        }
        all &= check(rep, sim->touched_begin() == 0 && sim->touched_end() == r.write_end,
                     "erase and write touched only 0x000000-" + hex_addr(sim->touched_end()));
        all &= check(rep,
                     std::equal(original.begin() + r.write_end, original.end(), sim->flash().begin() + r.write_end),
                     "every byte from " + hex_addr(r.write_end) + " on is unchanged");
        all &= check(rep, std::equal(image.begin(), image.end(), sim->flash().begin()),
                     "the flash holds the image at 0x0");
        dev->finish(rep);
        const uint32_t starts = sim->app_starts();
        dev.reset();
        // A second session, as after a re-run of the program.
        auto dev2 = board.connect(*sim, rep);
        const auto restored = restore_backup(board, *dev2, backup, rep);
        all &= check(rep, all_ok(restored) && sim->flash() == original, "restore puts the original flash back");
        dev2->finish(rep);
        if (board.resets_into_app()) {
            all &= check(rep, starts == 1 && sim->app_starts() == 2,
                         "after each job the chip was reset into its application");
        }
    } catch (const std::exception& e) {
        all &= check(rep, false, std::string("simulated session threw: ") + e.what());
    }
    all &= check(rep, sim->unknown_commands() == 0 && sim->bad_frames() == 0,
                 "no unknown command and no damaged frame reached the ROM");
    all &= check(rep, sim->refused_commands_seen() == 0,
                 "no eFuse, chip-erase, register-write, RAM-code or reset command was sent");
    return all;
}

}  // namespace flasher
