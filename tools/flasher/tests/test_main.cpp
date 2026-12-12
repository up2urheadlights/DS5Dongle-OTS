// Unit tests for the shared front end and both board back ends. No serial
// port is opened and no file outside the system temp folder is written.
#include <cstdio>

#include "check.h"

namespace flasher::test {

int g_failed = 0;
int g_checks = 0;

void run(const char* name, void (*fn)()) {
    const int before = g_failed;
    try {
        fn();
    } catch (const std::exception& e) {
        ++g_failed;
        std::printf("  FAILED %s threw: %s\n", name, e.what());
    }
    std::printf("%s %s\n", g_failed == before ? "ok  " : "FAIL", name);
}

}  // namespace flasher::test

int main() {
    using namespace flasher::test;
    std::printf("-- front end\n");
    run_common_tests();
    std::printf("-- haute (BL616)\n");
    run_haute_tests();
    std::printf("-- alef (ESP32-S31)\n");
    run_alef_tests();
    std::printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
