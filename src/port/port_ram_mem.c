//
// RAM-resident memcpy / memset / memmove, for the ESP32-S31 and BL616 ports.
//
// Upstream added this file as src/ram_mem.c after v0.6.0-hotfix, for the
// RP2350 (its newlib mem ops live in flash). The OTS layer built it into the
// ESP32-S31 and BL616 ports too, where the audio worker and libopus call these
// every frame; on this base the Pico build does not use it, so it lives with
// the ports. Each port's build compiles it as it needs (ESP32-S31: a strong
// definition in IRAM; BL616: under --wrap names, ports/bl616_haute/CMakeLists.txt).
//
// The translation unit MUST be built with -fno-builtin (and, at -O2,
// -fno-tree-loop-distribute-patterns) so the word loops are not lowered back
// into memcpy/memset calls, which would self-recurse. Word-at-a-time on the
// common aligned path.
//

#include <stddef.h>
#include <stdint.h>
#include "port/port_mem.h"

void *PORT_FAST_FUNC(memcpy)(void *restrict dst, const void *restrict src, size_t n) {
    uint8_t *d = (uint8_t *) dst;
    const uint8_t *s = (const uint8_t *) src;
    if ((((uintptr_t) d | (uintptr_t) s) & 3u) == 0u) {
        uint32_t *dw = (uint32_t *) d;
        const uint32_t *sw = (const uint32_t *) s;
        for (size_t w = n >> 2; w; --w) *dw++ = *sw++;
        d = (uint8_t *) dw;
        s = (const uint8_t *) sw;
        n &= 3u;
    }
    while (n--) *d++ = *s++;
    return dst;
}

void *PORT_FAST_FUNC(memset)(void *dst, int c, size_t n) {
    uint8_t *d = (uint8_t *) dst;
    const uint8_t b = (uint8_t) c;
    if (((uintptr_t) d & 3u) == 0u) {
        const uint32_t w = (uint32_t) b * 0x01010101u;
        uint32_t *dw = (uint32_t *) d;
        for (size_t i = n >> 2; i; --i) *dw++ = w;
        d = (uint8_t *) dw;
        n &= 3u;
    }
    while (n--) *d++ = b;
    return dst;
}

void *PORT_FAST_FUNC(memmove)(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *) dst;
    const uint8_t *s = (const uint8_t *) src;
    if (d == s || n == 0u) return dst;
    if (d < s) {
        if ((((uintptr_t) d | (uintptr_t) s) & 3u) == 0u) {
            uint32_t *dw = (uint32_t *) d;
            const uint32_t *sw = (const uint32_t *) s;
            for (size_t w = n >> 2; w; --w) *dw++ = *sw++;
            d = (uint8_t *) dw;
            s = (const uint8_t *) sw;
            n &= 3u;
        }
        while (n--) *d++ = *s++;
    } else {
        d += n;
        s += n;
        while (n--) *--d = *--s;
    }
    return dst;
}
