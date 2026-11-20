# The Haute42 Adapter 4DS flasher: one self-contained Windows console EXE with
# the merged production image embedded as a resource. Built by build.ps1 and by
# CI (.github/workflows/build-firmware.yml, job bl616_haute).
#
#   cmake -S . -B build -A x64 -DFLASHER_IMAGE=<ds5-bridge-haute-merged.bin> \
#         -DFLASHER_FW_VERSION=<version> -DFLASHER_FW_COMMIT=<sha>
#   cmake --build build --config Release
#   ctest --test-dir build -C Release --output-on-failure
#
# Without FLASHER_IMAGE only the unit tests are built.
cmake_minimum_required(VERSION 3.21)
project(ds5_haute_flasher LANGUAGES CXX RC)

if(NOT MSVC)
    message(FATAL_ERROR "the flasher is a Windows program; build it with MSVC")
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# Static CRT: the EXE runs on a stock Windows 10/11 with nothing installed.
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

set(FLASHER_IMAGE "" CACHE FILEPATH "merged production image to embed")
set(FLASHER_FW_VERSION "dev" CACHE STRING "firmware version shown by the wizard")
set(FLASHER_FW_COMMIT "unknown" CACHE STRING "source commit shown by the wizard")

add_library(flasher_core STATIC
    src/image.cpp
    src/isp_protocol.cpp
    src/operations.cpp
    src/rom_client.cpp
    src/self_test.cpp
    src/serial_port.cpp
    src/sha256.cpp
    src/simulated_rom.cpp
)
target_include_directories(flasher_core PUBLIC src)
target_compile_definitions(flasher_core PUBLIC NOMINMAX WIN32_LEAN_AND_MEAN UNICODE _UNICODE)
target_compile_options(flasher_core PUBLIC $<$<COMPILE_LANGUAGE:CXX>:/W4 /WX /permissive- /utf-8>)
target_link_libraries(flasher_core PUBLIC bcrypt setupapi advapi32)

enable_testing()
add_executable(flasher_tests tests/flasher_tests.cpp)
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
    message(STATUS "embedding ${FLASHER_IMAGE} (${FLASHER_IMAGE_SIZE} bytes, SHA-256 ${FLASHER_IMAGE_SHA256})")

    set(_gen "${CMAKE_CURRENT_BINARY_DIR}/generated")
    configure_file(build_info.h.in "${_gen}/build_info.h" @ONLY)
    configure_file(flasher.rc.in "${_gen}/flasher.rc" @ONLY)
    set_source_files_properties("${_gen}/flasher.rc" PROPERTIES OBJECT_DEPENDS "${FLASHER_IMAGE}")

    add_executable(ds5-bridge-haute-flasher src/main.cpp src/console.cpp "${_gen}/flasher.rc")
    target_include_directories(ds5-bridge-haute-flasher PRIVATE "${_gen}")
    target_link_libraries(ds5-bridge-haute-flasher PRIVATE flasher_core shell32 ole32)
    add_test(NAME self_test COMMAND ds5-bridge-haute-flasher --self-test)
endif()
