#pragma once

#include <cstddef>
#include <cstdint>

// Persistent storage for the single config record.
//
// The RP2350 build maps the last flash sector directly (XIP) and erases it in
// place; ESP-IDF cannot erase a partition that is currently mmap'd, so the
// ESP32-S31 backend keeps a RAM shadow and re-reads after each write. Callers
// must therefore treat the returned pointer as valid only until the next
// config_storage_write() — which is how the existing code already uses it.

#if defined(PORT_PLATFORM_PICO)
#include "pico/port_flash_impl.h"
#elif defined(PORT_PLATFORM_ESP32S31)
#include "esp32s31/port_flash_impl.h"
#elif defined(PORT_PLATFORM_BL616)
#include "bl616/port_flash_impl.h"
#endif

namespace port {

// kConfigStorageSize / kConfigStoragePageSize come from the impl header above
// as constants, so config.cpp can keep asserting its record fits at compile
// time rather than discovering it at runtime.

// Stable, readable view of the persisted bytes. Never null.
const void *config_storage_read();

// Pointer to a *previous* config location, for one-time migration, or nullptr.
// Every target returns nullptr on this base: none has moved its config.
const void *config_storage_read_legacy();

// Erase the region and program `len` bytes of `data` at its start.
//
// The Pico build disables core0's interrupts around the erase and program, as
// v0.6.0-hotfix's config_save() did (core1 is not parked: the build sets
// PICO_FLASH_ASSUME_CORE1_SAFE); the ESP32-S31 build relies on esp_partition_*
// taking the flash-op lock; the BL616 has one core.
bool config_storage_write(const void *data, size_t len);

} // namespace port
