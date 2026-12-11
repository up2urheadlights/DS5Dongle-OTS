// A minimal test harness: CHECK counts and reports, the suites run in order.
#pragma once

#include <cstdio>
#include <string>

#include "board.h"

namespace flasher::test {

extern int g_failed;
extern int g_checks;

template <class E, class F>
bool throws(F&& f) {
    try {
        f();
    } catch (const E&) {
        return true;
    } catch (...) {
        return false;
    }
    return false;
}

class NullReporter : public Reporter {
public:
    void line(const std::string&) override {}
    void progress(const char*, uint64_t, uint64_t) override {}
};

// Each suite file defines one of these; test_main.cpp runs them.
void run_common_tests();
void run_haute_tests();
void run_alef_tests();

// Runs one named test and prints ok/FAIL for it.
void run(const char* name, void (*fn)());

}  // namespace flasher::test

#define CHECK(cond)                                                                       \
    do {                                                                                  \
        ++::flasher::test::g_checks;                                                      \
        if (!(cond)) {                                                                    \
            ++::flasher::test::g_failed;                                                  \
            std::printf("  FAILED %s:%d: %s\n", __FILE__, __LINE__, #cond);               \
        }                                                                                 \
    } while (0)
