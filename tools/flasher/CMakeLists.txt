# The DS5Dongle flasher: one self-contained Windows console EXE per board,
# with that board's production image embedded as a resource. One source: the
# front end (src/common) is shared, each board has a back end (src/bl616,
# src/esp32s31), and every back end is compiled into every build so the unit
# tests cover them all. Built by build.ps1 and by CI
# (.github/workflows/build-firmware.yml).
#
#   cmake -S . -B build/<board> -A x64 -DFLASHER_BOARD=<haute|alef> \
#         -DFLASHER_IMAGE=<merged image> -DFLASHER_FW_VERSION=<version> -DFLASHER_FW_COMMIT=<sha>
#   cmake --build build/<board> --config Release
#   ctest --test-dir build/<board> -C Release --output-on-failure
#
# Without FLASHER_IMAGE only the unit tests are built.
cmake_minimum_required(VERSION 3.21)
project(ds5_flasher LANGUAGES CXX RC)

if(NOT MSVC)
    message(FATAL_ERROR "the flasher is a Windows program; build it with MSVC")
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# Static CRT: the EXE runs on a stock Windows 10/11 with nothing installed.
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

set(FLASHER_BOARD "haute" CACHE STRING "board the EXE is for: haute or alef")
set(FLASHER_IMAGE "" CACHE FILEPATH "merged production image to embed")
set(FLASHER_FW_VERSION "dev" CACHE STRING "firmware version shown by the wizard")
set(FLASHER_FW_COMMIT "unknown" CACHE STRING "source commit shown by the wizard")
set(FLASHER_FW_BUILD "production build" CACHE STRING "kind of image embedded, shown by the wizard")

if(FLASHER_BOARD STREQUAL "haute")
    set(FLASHER_PRODUCT "Haute42 Adapter 4DS")
elseif(FLASHER_BOARD STREQUAL "alef")
    set(FLASHER_PRODUCT "Maple ESP32-S31 Alef")
else()
    message(FATAL_ERROR "FLASHER_BOARD must be haute or alef, not '${FLASHER_BOARD}'")
endif()

add_library(flasher_core STATIC
    src/common/backup_files.cpp
    src/common/boards.cpp
    src/common/console.cpp
    src/common/hash.cpp
    src/common/operations.cpp
    src/common/self_test.cpp
    src/common/serial_port.cpp
    src/bl616/haute_board.cpp
    src/bl616/haute_image.cpp
    src/bl616/isp_protocol.cpp
    src/bl616/rom_client.cpp
    src/bl616/simulated_rom.cpp
    src/esp32s31/alef_board.cpp
    src/esp32s31/alef_image.cpp
    src/esp32s31/esp_protocol.cpp
    src/esp32s31/esp_rom_client.cpp
    src/esp32s31/simulated_esp_rom.cpp
)
target_include_directories(flasher_core PUBLIC src/common src/bl616 src/esp32s31)
target_compile_definitions(flasher_core PUBLIC NOMINMAX WIN32_LEAN_AND_MEAN UNICODE _UNICODE)
target_compile_options(flasher_core PUBLIC $<$<COMPILE_LANGUAGE:CXX>:/W4 /WX /permissive- /utf-8>)
target_link_libraries(flasher_core PUBLIC bcrypt setupapi advapi32)

enable_testing()
add_executable(flasher_tests
    tests/test_main.cpp
    tests/test_common.cpp
    tests/test_haute.cpp
    tests/test_alef.cpp
)
target_link_libraries(flasher_tests PRIVATE flasher_core)
add_test(NAME unit_tests COMMAND flasher_tests)

if(FLASHER_IMAGE)
    if(NOT EXISTS "${FLASHER_IMAGE}")
        message(FATAL_ERROR "FLASHER_IMAGE does not exist: ${FLASHER_IMAGE}")
    endif()
    # Re-run configure when the image changes, so the recorded hash follows it.
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${FLASHER_IMAGE}")
    file(SHA256 "${FLASHER_IMAGE}" FLASHER_IMAGE_SHA256)
    string(TOUPPER "${FLASHER_IMAGE_SHA256}" FLASHER_IMAGE_SHA256)
    file(SIZE "${FLASHER_IMAGE}" FLASHER_IMAGE_SIZE)
    file(TO_NATIVE_PATH "${FLASHER_IMAGE}" _native)
    string(REPLACE "\\" "\\\\" FLASHER_IMAGE_RC "${_native}")
    message(STATUS "embedding ${FLASHER_IMAGE} for ${FLASHER_BOARD} (${FLASHER_IMAGE_SIZE} bytes, SHA-256 ${FLASHER_IMAGE_SHA256})")

    set(FLASHER_EXE "ds5-bridge-${FLASHER_BOARD}-flasher")
    set(_gen "${CMAKE_CURRENT_BINARY_DIR}/generated")
    configure_file(build_info.h.in "${_gen}/build_info.h" @ONLY)
    configure_file(flasher.rc.in "${_gen}/flasher.rc" @ONLY)
    set_source_files_properties("${_gen}/flasher.rc" PROPERTIES OBJECT_DEPENDS "${FLASHER_IMAGE}")

    add_executable(${FLASHER_EXE} src/common/main.cpp "${_gen}/flasher.rc")
    target_include_directories(${FLASHER_EXE} PRIVATE "${_gen}")
    target_link_libraries(${FLASHER_EXE} PRIVATE flasher_core shell32 ole32)
    add_test(NAME self_test COMMAND ${FLASHER_EXE} --self-test)
endif()
