# Bouffalo SDK (bl_mcu_sdk) project for the BL616 Haute Adapter 4DS target.
#
# Build with build.ps1 (Windows) or build.sh (Linux), which set the SDK,
# toolchain and TinyUSB paths and merge the four flash regions into one image.
# The Pico and ESP32-S31 builds are unaffected by anything here.
#
# Inputs (environment):
#   BL_SDK_BASE   Bouffalo bl_mcu_sdk checkout (pinned in build-firmware.yml)
#   TINYUSB_PATH  TinyUSB checkout (the same ref the Pico build pins)
#   DS5_VERSION   firmware version string (optional, "dev" otherwise)
#   DS5_BL616_DIAG_LOG  1 = debug build: the console log, readable over USB as a
#                       HID feature report (diag_log.c)

cmake_minimum_required(VERSION 3.15)

find_package(bouffalo_sdk REQUIRED HINTS $ENV{BL_SDK_BASE})

set(REPO_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../..")
set(SRC_DIR "${REPO_DIR}/src")
set(BTSTACK_ROOT "${REPO_DIR}/lib/btstack")
set(OPUS_DIR "${REPO_DIR}/lib/opus")
set(WDL_DIR "${REPO_DIR}/lib/WDL/WDL")

if(NOT DEFINED ENV{TINYUSB_PATH} OR NOT EXISTS "$ENV{TINYUSB_PATH}/src/tusb.c")
    message(FATAL_ERROR "TINYUSB_PATH must point at a TinyUSB checkout (got '$ENV{TINYUSB_PATH}')")
endif()
file(TO_CMAKE_PATH "$ENV{TINYUSB_PATH}" TINYUSB_DIR)
foreach(dir "${BTSTACK_ROOT}/src" "${OPUS_DIR}/include" "${WDL_DIR}")
    if(NOT EXISTS "${dir}")
        message(FATAL_ERROR "${dir} is missing; run: git submodule update --init lib/btstack lib/opus lib/WDL")
    endif()
endforeach()

if(DEFINED ENV{DS5_VERSION} AND NOT "$ENV{DS5_VERSION}" STREQUAL "")
    set(DS5_VERSION "$ENV{DS5_VERSION}")
else()
    set(DS5_VERSION "dev")
endif()
set(DS5_BL616_DIAG_LOG 0)
if(DEFINED ENV{DS5_BL616_DIAG_LOG} AND "$ENV{DS5_BL616_DIAG_LOG}" STREQUAL "1")
    set(DS5_BL616_DIAG_LOG 1)
endif()

# ------------------------------------------------------------------ firmware

set(FW_SOURCES
    "${SRC_DIR}/usb_descriptors.cpp"
    "${SRC_DIR}/main.cpp"
    "${SRC_DIR}/usb.cpp"
    "${SRC_DIR}/audio.cpp"
    "${SRC_DIR}/speaker_resample.cpp"
    "${SRC_DIR}/elastic.cpp"
    "${SRC_DIR}/bt.cpp"
    "${SRC_DIR}/button_functions.cpp"
    "${SRC_DIR}/config.cpp"
    "${SRC_DIR}/status_gpio.cpp"
    "${SRC_DIR}/cmd.cpp"
    "${SRC_DIR}/button_remap.cpp"
    "${SRC_DIR}/button_utils.cpp"
    "${SRC_DIR}/battery_led.cpp"
    "${SRC_DIR}/wake.cpp"
    "${SRC_DIR}/button_shortcut.cpp"
    "${SRC_DIR}/touchpad_mouse.cpp"
    "${SRC_DIR}/wdl_resample.cpp"
    "${SRC_DIR}/port/bl616/port_bl616.cpp"
    "${SRC_DIR}/port/bl616/bt_transport_bl616.cpp"
    "${SRC_DIR}/port/bl616/usb_hid_bl616.cpp"
    "${SRC_DIR}/port/bl616/dcd_bl616.c"
    "${SRC_DIR}/port/bl616/audio_pump_bl616.cpp"
    "${SRC_DIR}/port/bl616/haptics_decimate_bl616.cpp"
    "${SRC_DIR}/ram_mem.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/entry_bl616.cpp"
)
# Variant W: memcpy, memset and memmove from RAM (src/ram_mem.c, as on the Pico
# and the ESP32-S31). V's profile had 6.8% of the samples in the SDK libc's
# memcpy, in flash, and its memset and memmove are byte loops (16 and 54 bytes
# of code at -Os). The SDK links its libc whole, so a second definition would
# collide; instead the functions are built under their --wrap names and every
# reference is redirected at link time.
set_source_files_properties("${SRC_DIR}/ram_mem.c" PROPERTIES
    COMPILE_DEFINITIONS "memcpy=__wrap_memcpy;memset=__wrap_memset;memmove=__wrap_memmove"
    COMPILE_OPTIONS "-O2;-fno-builtin;-fno-tree-loop-distribute-patterns")

# The shared main() becomes a task body (main_bl616.c owns main()).
set_source_files_properties("${SRC_DIR}/main.cpp" PROPERTIES
    COMPILE_DEFINITIONS "main=ds5_shared_main")
# Per source, because source options are the only ones placed after the SDK's
# own: the SDK compiles C++ as -std=c++11 through its interface library, and
# the shared firmware needs C++20 (std::clamp, designated initialisers,
# constexpr loops). -fsigned-char: WDL's headers static-assert a signed char,
# as on the Pico and ESP32-S31 builds; RISC-V defaults to unsigned.
set(FW_CXX_SOURCES ${FW_SOURCES})
list(FILTER FW_CXX_SOURCES INCLUDE REGEX "\\.cpp$")
set_source_files_properties(${FW_CXX_SOURCES} PROPERTIES
    COMPILE_OPTIONS "-std=gnu++20;-fsigned-char")
# This toolchain's <cmath> leaves the C99 functions out of namespace std; the
# touchpad mouse calls std::trunc (src/port/bl616/cmath_compat_bl616.h).
set_property(SOURCE "${SRC_DIR}/touchpad_mouse.cpp" APPEND PROPERTY
    COMPILE_OPTIONS "-include;${SRC_DIR}/port/bl616/cmath_compat_bl616.h")

# ------------------------------------------------------------------- BTstack

file(GLOB BTSTACK_SOURCES
    "${BTSTACK_ROOT}/src/*.c"
    "${BTSTACK_ROOT}/src/classic/*.c"
    "${BTSTACK_ROOT}/3rd-party/micro-ecc/uECC.c"
    "${BTSTACK_ROOT}/3rd-party/md5/md5.c"
    "${BTSTACK_ROOT}/3rd-party/yxml/yxml.c"
)
list(APPEND BTSTACK_SOURCES
    "${BTSTACK_ROOT}/platform/embedded/btstack_run_loop_embedded.c"
    "${BTSTACK_ROOT}/platform/embedded/hci_dump_embedded_stdout.c"
    "${BTSTACK_ROOT}/platform/embedded/btstack_tlv_flash_bank.c"
)
set(BTSTACK_INCLUDES
    "${BTSTACK_ROOT}/src"
    "${BTSTACK_ROOT}/src/classic"
    "${BTSTACK_ROOT}/platform/embedded"
    "${BTSTACK_ROOT}/3rd-party/micro-ecc"
    "${BTSTACK_ROOT}/3rd-party/md5"
    "${BTSTACK_ROOT}/3rd-party/yxml"
    # Globbed-in LC3/SBC sources are never referenced (Classic HID only); their
    # headers keep them compiling, and --gc-sections drops the code.
    "${BTSTACK_ROOT}/3rd-party/lc3-google/include"
    "${BTSTACK_ROOT}/3rd-party/bluedroid/encoder/include"
    "${BTSTACK_ROOT}/3rd-party/bluedroid/decoder/include"
)

# ------------------------------------------------------------------- TinyUSB

# The TinyUSB device stack. Its controller driver for the BL616 is
# src/port/bl616/dcd_bl616.c (in FW_SOURCES); TinyUSB has none of its own.
set(TINYUSB_SOURCES
    "${TINYUSB_DIR}/src/tusb.c"
    "${TINYUSB_DIR}/src/common/tusb_fifo.c"
    "${TINYUSB_DIR}/src/device/usbd.c"
    "${TINYUSB_DIR}/src/class/hid/hid_device.c"
    "${TINYUSB_DIR}/src/class/audio/audio_device.c"
    "${TINYUSB_DIR}/src/class/vendor/vendor_device.c"
    "${TINYUSB_DIR}/src/class/cdc/cdc_device.c"
)

# ---------------------------------------------------------------------- Opus

# lib/opus, float, as the Pico and ESP32-S31 builds use -- not the SDK's
# prebuilt archive (CONFIG_OPUS stays off, or the two would collide). Built
# from Opus's own source lists rather than add_subdirectory(): the SDK replaces
# CMake's project() with a macro that sets up a firmware image, so Opus's
# project() call would try to create a second one.
list(APPEND CMAKE_MODULE_PATH "${OPUS_DIR}/cmake")
include(OpusFunctions)
function(ds5_opus_list out mk group)
    get_opus_sources(${group} "${OPUS_DIR}/${mk}" _list)
    set(_abs "")
    foreach(_s ${_list})
        list(APPEND _abs "${OPUS_DIR}/${_s}")
    endforeach()
    set(${out} ${_abs} PARENT_SCOPE)
endfunction()
ds5_opus_list(_opus_src opus_sources.mk OPUS_SOURCES)
ds5_opus_list(_opus_src_float opus_sources.mk OPUS_SOURCES_FLOAT)
ds5_opus_list(_silk_src silk_sources.mk SILK_SOURCES)
ds5_opus_list(_silk_src_float silk_sources.mk SILK_SOURCES_FLOAT)
ds5_opus_list(_celt_src celt_sources.mk CELT_SOURCES)
add_library(ds5_opus STATIC ${_opus_src} ${_opus_src_float} ${_silk_src} ${_silk_src_float} ${_celt_src})
# sdk_intf_lib carries the SDK's -march/-mabi and the rest of its flags.
target_link_libraries(ds5_opus PRIVATE sdk_intf_lib)
target_include_directories(ds5_opus PUBLIC "${OPUS_DIR}/include")
target_include_directories(ds5_opus PRIVATE "${OPUS_DIR}" "${OPUS_DIR}/celt" "${OPUS_DIR}/silk"
                           "${OPUS_DIR}/silk/float" "${OPUS_DIR}/dnn")
# What Opus's CMake would decide for this toolchain: a C99 compiler (VLAs) and
# IEEE-754 floats, so its single-precision approximations are valid.
target_compile_definitions(ds5_opus PRIVATE OPUS_BUILD VAR_ARRAYS FLOAT_APPROX HAVE_LRINT HAVE_LRINTF)
target_compile_options(ds5_opus PRIVATE -O2 -Wno-undef)
# The E907's FPU is single precision only, like the ESP32-S31's, so the same
# CELT single-precision header applies (see ports/esp32s31/components/libopus).
set(_opus_single_srcs ${_celt_src})
foreach(_src ${_opus_src})
    if(_src MATCHES "/src/opus(_encoder|_decoder)?\\.c$")
        list(APPEND _opus_single_srcs "${_src}")
    endif()
endforeach()
set_source_files_properties(${_opus_single_srcs} PROPERTIES
    COMPILE_OPTIONS "-include;${REPO_DIR}/ports/esp32s31/components/libopus/opus_single_precision.h;-fsingle-precision-constant")
# Variant S: the CELT encoder's hot path runs from RAM. R measured one 10 ms
# encode at 2.3 M cycles for 0.55 M instructions (IPC 0.23, 5 I$ and 5 D$
# misses per 1000 instructions) with all of Opus in XIP flash: the encoder
# waited on flash, and the worker managed 52 of the 93.75 encodes a second.
# The Pico build keeps libopus in RAM for the same reason. These members' code
# and constants are renamed into the SDK's .tcm_code.* input sections
# (opus_to_ram.cmake), which its linker script places in RAM and its startup
# copies there. The list is the encoder's per-frame path at complexity 0
# (MDCT/FFT, band energies and quantisation, PVQ search and coding, the range
# coder, bit allocation).
# Variant U adds the rest of what runs every frame. T measured the encode at
# 1.6 M cycles for 0.54 M instructions (IPC 0.32, 4 I$ and 3 D$ misses per 1000
# instructions) and the core ~98% busy, 82-86 encodes a second of 93.75: still
# too slow. Still in flash were the static mode tables every MDCT/FFT and band
# loop reads (modes.c: twiddles, window, band and cache tables, 14.7 KB) and
# opus_encode_float's own frame code (opus_encoder.c, 14.1 KB); and the whole
# mic decoder (celt_decoder.c 7.1 KB, opus_decoder.c 3.7 KB, entdec.c), which
# T never ran because the mic stream never opened. SILK and the analysis stay
# in flash: complexity 0 and CELT-only never reach them. The debug build's log
# ring is halved to make the room (diag_log.c).
set(DS5_OPUS_RAM_MEMBERS
    celt_encoder.c.obj bands.c.obj vq.c.obj cwrs.c.obj quant_bands.c.obj rate.c.obj
    kiss_fft.c.obj mdct.c.obj entenc.c.obj entcode.c.obj laplace.c.obj mathops.c.obj celt.c.obj
    modes.c.obj opus_encoder.c.obj celt_decoder.c.obj opus_decoder.c.obj entdec.c.obj)
string(REPLACE ";" "," _opus_ram_members_arg "${DS5_OPUS_RAM_MEMBERS}")
add_custom_command(TARGET ds5_opus POST_BUILD
    COMMAND ${CMAKE_COMMAND} "-DAR=${CMAKE_AR}" "-DRANLIB=${CMAKE_RANLIB}"
            "-DOBJCOPY=${CMAKE_OBJCOPY}" "-DOBJDUMP=${CMAKE_OBJDUMP}"
            "-DARCHIVE=$<TARGET_FILE:ds5_opus>" "-DMEMBERS=${_opus_ram_members_arg}"
            "-DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}/opus_to_ram"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/opus_to_ram.cmake"
    VERBATIM)

# Variant W. The flags above never reached Opus as written: the SDK's own
# options follow a target's on the compile line, so its -Os came after the -O2
# here and won (the compile lines in build/CMakeFiles/ds5_opus.dir/flags.make
# read "-O2 ... -g -Os ... -fno-builtin"). Options set per source are the only
# ones placed last, so that is where they go now:
# - every Opus source: builtins back on and no errno from the math calls, so
#   sqrtf() is the FPU's instruction and fabsf()/small copies are inline
#   instead of calls into flash;
# - the CELT encoder's inner loops (the PVQ search, band quantisation, MDCT and
#   FFT, pulse and range coding): -O2 in fact. It costs 4.4 KB of RAM; the
#   three larger files it was also tried on (celt_encoder.c, quant_bands.c,
#   rate.c: 4.3 KB more) stay at -Os, the debug image has no room for them.
set(_opus_all_srcs ${_opus_src} ${_opus_src_float} ${_silk_src} ${_silk_src_float} ${_celt_src})
set(_opus_o2_names bands.c vq.c cwrs.c kiss_fft.c mdct.c entenc.c entcode.c laplace.c mathops.c celt.c)
foreach(_src ${_opus_all_srcs})
    get_filename_component(_name "${_src}" NAME)
    set(_opts "-fbuiltin;-fno-math-errno")
    if(_name IN_LIST _opus_o2_names AND _src MATCHES "/celt/")
        list(APPEND _opts "-O2")
    endif()
    set_property(SOURCE "${_src}" APPEND PROPERTY COMPILE_OPTIONS "${_opts}")
endforeach()

# ------------------------------------------------- variant W: code in RAM
#
# What V measured while busy audio played (v-log.txt, [cpu] and [prof], mapped
# with V's ELF): the core has 3.33 M cycles per 10.67 ms speaker block (mcycle
# 312 MHz / 93.75) and was full, 15-18 blocks a second never encoded. Per
# task: audio worker 43% of the samples at IPC 0.33; main loop 31% at IPC 0.10
# with 23 instruction-cache misses per 1000 instructions; Bluetooth controller
# task 26% at IPC 0.04 with 45. An instruction-cache miss on XIP flash costs
# about a microsecond (that figure fits all three tasks' IPC), and each Opus
# encode evicts the cache, so everything that runs between two encodes -- the
# interrupt entry, the scheduler, the USB and Bluetooth packet paths, the main
# loop -- was refetched from flash each time. By code: FreeRTOS queue/task
# blocks 17.6% of the samples (where interrupt handlers and context switches
# end), memcpy 6.8%, the block holding memset/memmove 2.7%, the controller's
# kernel (btble_ke_*) 5.3%, libm for Opus (cosf, rem_pio2f, floorf) about 3%.
#
# So that code is moved to RAM, by the same section renaming opus_to_ram.cmake
# does for the encoder (sections_to_ram.cmake; the SDK's own CONFIG_WFA linker
# option moves libfreertos and memcpy/memset to RAM for the same reason).
# The lists are per library, one member a line: every function, or those a
# regular expression names. Sizes are after --gc-sections, from the map.
set(DS5_RAM_DIR "${CMAKE_CURRENT_BINARY_DIR}/to_ram")
file(MAKE_DIRECTORY "${DS5_RAM_DIR}")
set(DS5_RAM_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/sections_to_ram.cmake")
# ds5_ram_spec(<name> [IN_PLACE <library file>] <line>...)
# A library that is renamed in place (one this build makes) keeps the renames
# of the list it was last linked with. When its list changes, the library file
# is removed here, so the build archives it again from its untouched objects
# and the new list is applied to that.
function(ds5_ram_spec name)
    set(_lines ${ARGN})
    set(_in_place "")
    list(GET _lines 0 _first)
    if(_first STREQUAL "IN_PLACE")
        list(GET _lines 1 _in_place)
        list(REMOVE_AT _lines 0 1)
    endif()
    string(REPLACE ";" "\n" _text "${_lines}")
    set(_new "${_text}\n")
    set(_old "")
    if(EXISTS "${DS5_RAM_DIR}/${name}.spec")
        file(READ "${DS5_RAM_DIR}/${name}.spec" _old)
    endif()
    if(NOT _old STREQUAL _new)
        # Only written when it changes: the copied libraries depend on it.
        file(WRITE "${DS5_RAM_DIR}/${name}.spec" "${_new}")
        if(NOT _in_place STREQUAL "" AND EXISTS "${_in_place}")
            message(STATUS "RAM list '${name}' changed: ${_in_place} will be archived again")
            file(REMOVE "${_in_place}")
        endif()
    endif()
endfunction()
# Where the SDK puts the libraries it builds (cmake/extension.cmake).
set(DS5_SDK_LIB_DIR "${CMAKE_CURRENT_BINARY_DIR}/build_out/lib")

# FreeRTOS: the trap entry, the context switch, the tick, critical sections,
# blocking and waking, and the queue calls the firmware and the controller
# make per packet (about 9 KB; task creation, deletion and the debug build's
# inspection calls stay in flash).
ds5_ram_spec(freertos IN_PLACE "${DS5_SDK_LIB_DIR}/libfreertos.a"
    "tasks.c.obj vTaskSwitchContext|xTaskIncrementTick|xTaskResumeAll|vTaskSuspendAll|vTaskEnterCritical|vTaskExitCritical|xTaskRemoveFromEventList|vTaskPlaceOnEventList.*|xTaskCheckForTimeOut|vTaskInternalSetTimeOutState|xTaskGetSchedulerState|xTaskGetTickCount.*|prvAddCurrentTaskToDelayedList|vTaskDelay.*|xTaskPriorityInherit|xTaskPriorityDisinherit|vTaskPriorityDisinheritAfterTimeout|pvTaskIncrementMutexHeldCount|vTaskMissedYield|xTaskGetCurrentTaskHandle|prvResetNextTaskUnblockTime|xTaskGenericNotify.*|ulTaskGenericNotifyTake|xTaskGenericNotifyWait|prvIdleTask"
    "queue.c.obj xQueueGenericSend|xQueueSemaphoreTake|xQueueReceive|xQueueGenericSendFromISR|xQueueGiveFromISR|xQueueReceiveFromISR|xQueuePeek.*|prvCopyDataToQueue|prvCopyDataFromQueue|prvUnlockQueue|prvIsQueueEmpty|prvIsQueueFull|uxQueueSpacesAvailable|uxQueueMessagesWaiting.*"
    "list.c.obj" "port.c.obj" "portASM.S.obj")
# The SDK's interrupt dispatch (52 bytes). Not its exception entry: the vector
# code in flash reaches that with a short jump.
ds5_ram_spec(std IN_PLACE "${DS5_SDK_LIB_DIR}/libstd.a" "interrupt.c.obj interrupt_entry")
# The firmware's own per-packet and per-pass paths (about 26 KB): the USB
# controller driver and TinyUSB's task, FIFO and audio read; the Bluetooth
# transport, BTstack's run loop and the ACL send/receive path of L2CAP and HCI
# (not HCI's 10 KB event handler and state machine); what the main loop calls
# every pass and what runs for every input report from the pad.
set(_ram_app
    "dcd_bl616.c.obj dcd_int_handler|usb_isr|dcd_edpt_xfer|dcd_edpt_stall|dcd_edpt_clear_stall|bl616_dcd_poll|vdma_.*|complete_out|iso_zlp_.*|cancel_zlp|set_ep_fifomap|reset_fifo|ep0_reset_state|wait_reg_clear.*|dcd_int_enable|dcd_int_disable|diag_usb_.*|usbrec_setup|usbrec_in_data|usbrec_out_data|usbrec_stall|usbrec_wanted"
    "tusb_fifo.c.obj"
    "usbd.c.obj tud_task_ext|dcd_event_handler|usbd_edpt_xfer|usbd_edpt_claim|usbd_edpt_release|usbd_edpt_busy|usbd_edpt_stalled|tud_mounted|tud_suspended"
    "audio_device.c.obj audiod_xfer_isr|audiod_xfer_cb|audiod_sof_isr|tud_audio_n_available|tud_audio_n_read|tud_audio_n_write|tud_audio_n_get_ep_in_ff|tud_audio_n_get_ep_out_ff|tud_audio_n_get_ep_in_fifo_threshold|tud_audio_rx_done_isr|tud_audio_tx_done_isr"
    "bt_transport_bl616.cpp.obj"
    "port_bl616.cpp.obj bl616_.*|_ZN4port15watchdog_updateEv|_ZN4port19boot_button_pressedEv|_ZN4port7led_setEb|_ZN4port10gpio_writeEmb|_ZN4port9gpio_readEm|_ZN4port12_GLOBAL__N_18gpio_devEv|_ZN4port12_GLOBAL__N_112worker_thunkEPv"
    "usb_hid_bl616.cpp.obj __wrap_tud_hid_n_.*"
    "haptics_decimate_bl616.cpp.obj"
    # TinyUSB's HID class driver, the second hid_device.c.obj (BTstack's
    # unused classic one is the first): the input report's way to the host.
    "hid_device.c.obj#2 tud_hid_n_report|tud_hid_n_ready|tud_hid_n_keyboard_report|hidd_xfer_cb"
    "btstack_run_loop_embedded.c.obj"
    "btstack_run_loop.c.obj"
    "btstack_ring_buffer.c.obj"
    "btstack_linked_list.c.obj"
    "btstack_util.c.obj little_endian_.*|big_endian_.*|bd_addr_copy|btstack_min|btstack_max"
    "l2cap.c.obj l2cap_acl_handler|l2cap_send|l2cap_send_prepared|l2cap_run|l2cap_notify_channel_can_send|l2cap_can_send_packet_now|l2cap_get_channel_for_local_cid|l2cap_channel_item_by_cid|l2cap_setup_header|l2cap_reserve_packet_buffer|l2cap_get_outgoing_buffer|l2cap_max_mtu|l2cap_request_can_send_now_event|l2cap_emit_can_send_now|l2cap_classic_packet_boundary_flag|l2cap_is_dynamic_channel_type|l2cap_get_remote_mtu_for_local_cid"
    "hci.c.obj hci_send_acl_packet_buffer|hci_send_acl_packet_fragments|hci_number_free_acl_slots_for_connection_type|hci_number_free_acl_slots_for_handle|hci_connection_for_handle|hci_can_send_acl_classic_packet_now|hci_can_send_prepared_acl_packet_now|hci_can_send_acl_packet_now|hci_release_packet_buffer|hci_reserve_packet_buffer|hci_get_outgoing_packet_buffer|hci_max_acl_data_packet_length|hci_emit_event.*|hci_notify_if_sco_can_send_now|hci_can_send_command_packet_now"
    "main.cpp.obj _Z15ds5_shared_mainv|_ZL21forward_output_report.*"
    "bt.cpp.obj _Z7bt_taskv|_Z16bt_inquiring_ledv|_Z15bt_is_connectedv|_Z12crc32_seededPKhjm|_ZN4port6now_msEv|_ZN4port5Queue10try_removeEPv|_ZN4port5Queue5levelEv"
    # audio.cpp's hot functions are PORT_FAST_FUNC already; these are the
    # inline helpers the compiler left out of line for them.
    "audio.cpp.obj _ZNKSt6atomicIbEcvbEv|_ZN4port5Queue7try_addEPKv|_ZN4port5Queue10try_removeEPv|_ZN4port5Queue5levelEv|_ZN4port5Queue7is_fullEv"
    "usb.cpp.obj _Z18usb_reconnect_taskv|_Z21usb_keyboard_instancev"
    "config.cpp.obj _Z10get_configv|_Z10get_buttonv"
    "wake.cpp.obj _Z9wake_taskv|_Z16wake_on_bt_inputPKht|_Z18wake_keyboard_busyv|_ZN4port15CriticalSection.*"
    "button_shortcut.cpp.obj"
    "touchpad_mouse.cpp.obj _Z19touchpad_mouse_taskv|_Z28touchpad_mouse_filter_reportR15USBGetStateData|_ZN12_GLOBAL__N_115input_availableEv|_ZN12_GLOBAL__N_119mouse_hid_availableEv"
    "button_remap.cpp.obj"
    "button_utils.cpp.obj"
    "battery_led.cpp.obj"
    "button_functions.cpp.obj")
if(DS5_BL616_DIAG_LOG)
    # The debug build's own per-pass and per-interrupt code, so that measuring
    # does not put back the flash fetches being measured.
    list(APPEND _ram_app
        "diag_probes.c.obj"
        "diag_audio.cpp.obj diag_task_switch_out|diag_task_switch_in|diag_prof_sample|diag_audio_note_pump|diag_stage_.*|__wrap_tu_fifo_write_n_access_mode|__wrap_tud_audio_n_read|__wrap__Z24speaker_resample_process.*|__wrap_opus_encode_float|__wrap__Z8bt_writePKht|.*self_now.*|.*slot_now_locked.*|.*read_all.*|.*now_us32.*|.*MinMax.*"
        "diag_log.c.obj hwtimer_isr|diag_set_where|diag_main_pass|diag_note_bt_rx|diag_note_bt_tx|diag_note_usb_isr|diag_note_worker|now_ms|diag_wdt_counter")
    # The two timer-driver calls the sampler's interrupt makes.
    ds5_ram_spec(lhal IN_PLACE "${DS5_SDK_LIB_DIR}/liblhal.a"
        "bflb_timer.c.obj bflb_timer_compint_clear|bflb_timer_get_compint_status")
endif()
ds5_ram_spec(app IN_PLACE "${DS5_SDK_LIB_DIR}/libapp.a" ${_ram_app})
# The SDK libc's memcmp (36 bytes; memcpy, memset and memmove are ram_mem.c).
ds5_ram_spec(libc IN_PLACE "${DS5_SDK_LIB_DIR}/liblibc.a" "lib_memcmp.c.obj")
# The Bluetooth controller's kernel: message and memory pool, task scheduler,
# timers, lists; and its HCI door, which every packet to and from BTstack goes
# through (5 KB). The SDK's prebuilt library is not changed: a copy with these
# members' code renamed takes its place on the link line.
ds5_ram_spec(btctrl
    "ke_mem.c.o" "ke_msg.c.o" "ke_queue.c.o" "ke_task.c.o" "ke_timer.c.o" "ke_event.c.o" "ke.c.o" "co_list.c.o"
    "hci_onchip.c.o")
get_property(_sdk_libs GLOBAL PROPERTY SDK_LIBS)
set(_sdk_libs_new "")
set(DS5_BTCTRL_LIB "")
foreach(_lib ${_sdk_libs})
    if(_lib MATCHES "libbtblecontroller[^/\\\\]*\\.a$")
        set(DS5_BTCTRL_LIB "${_lib}")
        get_filename_component(_btctrl_name "${_lib}" NAME)
        set(DS5_BTCTRL_RAM_LIB "${DS5_RAM_DIR}/${_btctrl_name}")
        list(APPEND _sdk_libs_new "${DS5_BTCTRL_RAM_LIB}")
    else()
        list(APPEND _sdk_libs_new "${_lib}")
    endif()
endforeach()
if(DS5_BTCTRL_LIB STREQUAL "")
    message(FATAL_ERROR "the Bluetooth controller library is not in the SDK's library list")
endif()
set_property(GLOBAL PROPERTY SDK_LIBS ${_sdk_libs_new})
add_custom_command(OUTPUT "${DS5_BTCTRL_RAM_LIB}"
    COMMAND ${CMAKE_COMMAND} "-DAR=${CMAKE_AR}" "-DRANLIB=${CMAKE_RANLIB}"
            "-DOBJCOPY=${CMAKE_OBJCOPY}" "-DOBJDUMP=${CMAKE_OBJDUMP}"
            "-DARCHIVE=${DS5_BTCTRL_RAM_LIB}" "-DSOURCE_ARCHIVE=${DS5_BTCTRL_LIB}" "-DSOURCE_MODE=all"
            "-DSPEC=${DS5_RAM_DIR}/btctrl.spec" "-DWORK_DIR=${DS5_RAM_DIR}/work_btctrl"
            -P "${DS5_RAM_SCRIPT}"
    DEPENDS "${DS5_BTCTRL_LIB}" "${DS5_RAM_DIR}/btctrl.spec" "${DS5_RAM_SCRIPT}"
    VERBATIM)
# libm, for the encoder: cosf() with its argument reduction (exp_rotation,
# twice a band) and floorf(). Copies of the toolchain's own members, linked
# ahead of -lm so the linker takes these and never pulls the originals
# (2.5 KB with their constant tables).
ds5_ram_spec(libm
    "lib_a-sf_cos.o * +rodata" "lib_a-kf_cos.o * +rodata" "lib_a-kf_sin.o * +rodata"
    "lib_a-ef_rem_pio2.o * +rodata" "lib_a-sf_floor.o * +rodata")
get_target_property(_sdk_copts sdk_intf_lib INTERFACE_COMPILE_OPTIONS)
set(_march "")
set(_mabi "")
foreach(_o ${_sdk_copts})
    if(_o MATCHES "^-march=")
        set(_march "${_o}")
    elseif(_o MATCHES "^-mabi=")
        set(_mabi "${_o}")
    endif()
endforeach()
if(_march STREQUAL "" OR _mabi STREQUAL "")
    message(FATAL_ERROR "could not read -march/-mabi from the SDK's options (${_sdk_copts})")
endif()
execute_process(COMMAND "${CMAKE_C_COMPILER}" ${_march} ${_mabi} -print-file-name=libm.a
                OUTPUT_VARIABLE DS5_TOOLCHAIN_LIBM OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE _rc)
if(NOT _rc EQUAL 0 OR NOT EXISTS "${DS5_TOOLCHAIN_LIBM}")
    message(FATAL_ERROR "could not find the toolchain's libm.a for ${_march} ${_mabi} (got '${DS5_TOOLCHAIN_LIBM}')")
endif()
set(DS5_RAM_LIBM "${DS5_RAM_DIR}/libds5_ram_libm.a")
add_custom_command(OUTPUT "${DS5_RAM_LIBM}"
    COMMAND ${CMAKE_COMMAND} "-DAR=${CMAKE_AR}" "-DRANLIB=${CMAKE_RANLIB}"
            "-DOBJCOPY=${CMAKE_OBJCOPY}" "-DOBJDUMP=${CMAKE_OBJDUMP}"
            "-DARCHIVE=${DS5_RAM_LIBM}" "-DSOURCE_ARCHIVE=${DS5_TOOLCHAIN_LIBM}" "-DSOURCE_MODE=members"
            "-DSPEC=${DS5_RAM_DIR}/libm.spec" "-DWORK_DIR=${DS5_RAM_DIR}/work_libm"
            -P "${DS5_RAM_SCRIPT}"
    DEPENDS "${DS5_TOOLCHAIN_LIBM}" "${DS5_RAM_DIR}/libm.spec" "${DS5_RAM_SCRIPT}"
    VERBATIM)
# libgcc: the count-leading-zeros helper the context switch calls to pick the
# next task (this core has no such instruction) and its table, and the 64-bit
# shift the shortcut matcher uses (0.4 KB). Copies, as for libm.
ds5_ram_spec(libgcc "_clzsi2.o * +rodata" "_clz.o * +rodata" "_ashldi3.o")
execute_process(COMMAND "${CMAKE_C_COMPILER}" ${_march} ${_mabi} -print-libgcc-file-name
                OUTPUT_VARIABLE DS5_TOOLCHAIN_LIBGCC OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE _rc)
if(NOT _rc EQUAL 0 OR NOT EXISTS "${DS5_TOOLCHAIN_LIBGCC}")
    message(FATAL_ERROR "could not find the toolchain's libgcc.a for ${_march} ${_mabi} (got '${DS5_TOOLCHAIN_LIBGCC}')")
endif()
set(DS5_RAM_LIBGCC "${DS5_RAM_DIR}/libds5_ram_libgcc.a")
add_custom_command(OUTPUT "${DS5_RAM_LIBGCC}"
    COMMAND ${CMAKE_COMMAND} "-DAR=${CMAKE_AR}" "-DRANLIB=${CMAKE_RANLIB}"
            "-DOBJCOPY=${CMAKE_OBJCOPY}" "-DOBJDUMP=${CMAKE_OBJDUMP}"
            "-DARCHIVE=${DS5_RAM_LIBGCC}" "-DSOURCE_ARCHIVE=${DS5_TOOLCHAIN_LIBGCC}" "-DSOURCE_MODE=members"
            "-DSPEC=${DS5_RAM_DIR}/libgcc.spec" "-DWORK_DIR=${DS5_RAM_DIR}/work_libgcc"
            -P "${DS5_RAM_SCRIPT}"
    DEPENDS "${DS5_TOOLCHAIN_LIBGCC}" "${DS5_RAM_DIR}/libgcc.spec" "${DS5_RAM_SCRIPT}"
    VERBATIM)
add_custom_target(ds5_ram_libs DEPENDS "${DS5_BTCTRL_RAM_LIB}" "${DS5_RAM_LIBM}" "${DS5_RAM_LIBGCC}")
# ----------------------------------------------------------------------- app

target_sources(app PRIVATE ${FW_SOURCES} ${BTSTACK_SOURCES} ${TINYUSB_SOURCES})
target_include_directories(app PRIVATE
    "${SRC_DIR}"
    "${SRC_DIR}/port/bl616"
    "${CMAKE_CURRENT_SOURCE_DIR}"
    ${BTSTACK_INCLUDES}
    "${TINYUSB_DIR}/src"
)
# WDL after every other include path: its queue.h would otherwise shadow
# FreeRTOS's (the shared code includes WDL's resample.h by its bare name).
target_compile_options(app PRIVATE -idirafter "${WDL_DIR}")
target_link_libraries(app ds5_opus "${DS5_RAM_LIBM}" "${DS5_RAM_LIBGCC}")

target_compile_definitions(app PRIVATE
    ENABLE_CLASSIC=1
    # CFG_TUSB_MCU / CFG_TUSB_OS must agree across every TinyUSB translation
    # unit. OPT_OS_NONE as on ESP32-S31: tud_task() is called from the
    # superloop and must not block. 5 endpoints: EP0 plus the BL616's EP1-4.
    CFG_TUSB_MCU=OPT_MCU_NONE
    CFG_TUSB_OS=OPT_OS_NONE
    TUP_DCD_ENDPOINT_MAX=5
    # Full speed, as a real DualSense and the Pico build: the descriptors'
    # bInterval and TinyUSB's audio packet sizing then agree with the bus
    # (dcd_bl616.c forces FS to match port::kUsbSpeed).
    BOARD_TUD_MAX_SPEED=OPT_MODE_FULL_SPEED
    ENABLE_BATT_LED=1
    # Always 0 here: there is no endpoint left for a CDC port (the debug log
    # rides a HID feature report instead, DS5_BL616_DIAG_LOG).
    ENABLE_SERIAL=0
    ENABLE_DEBUG=0
    ENABLE_VERBOSE=0
    # The wake keyboard and consumer control, as on the other targets; here
    # they are collections inside the DualSense HID interface
    # (src/port/bl616/usb_hid_bl616.cpp).
    ENABLE_WAKE_HID
    DISABLE_SPEAKER_PROC=0
    WDL_RESAMPLE_TYPE=float
    DS5_FIRMWARE_VERSION="${DS5_VERSION}"
    DS5_BL616_DIAG_LOG=${DS5_BL616_DIAG_LOG}
)
# TinyUSB's endpoint buffers in non-cacheable RAM (the controller's DMA reads
# and writes them); force-included so every TinyUSB unit agrees.
# SHELL: keeps the pair together -- CMake de-duplicates a bare "-include" against
# the SDK's own "-include autoconf.h" and drops one.
target_compile_options(app PRIVATE "SHELL:-include ${CMAKE_CURRENT_SOURCE_DIR}/bl616_tusb_mem.h")
# The four-endpoint layout (usb_hid_bl616.cpp): these TinyUSB calls are
# wrapped where the shared code and TinyUSB call each other.
sdk_add_link_options(-Wl,--wrap=tud_descriptor_configuration_cb
                     -Wl,--wrap=tud_hid_descriptor_report_cb
                     -Wl,--wrap=tud_hid_n_ready
                     -Wl,--wrap=tud_hid_n_report
                     -Wl,--wrap=tud_hid_n_keyboard_report
                     -Wl,--wrap=tud_hid_get_report_cb)
# The speaker FIFO drained every main-loop pass, not one packet per pass
# (src/port/bl616/audio_pump_bl616.cpp): main.cpp's call to audio_loop().
sdk_add_link_options(-Wl,--wrap=_Z10audio_loopv)
# Variant W: see ram_mem.c above.
sdk_add_link_options(-Wl,--wrap=memcpy -Wl,--wrap=memset -Wl,--wrap=memmove)
# Variant W: the haptics path's 48 kHz -> 3 kHz step without double arithmetic
# (src/port/bl616/haptics_decimate_bl616.cpp): audio.cpp's two calls into
# WDL_Resampler, ResamplePrepare(int, int, float**) and
# ResampleOut(float*, int, int, int).
sdk_add_link_options(-Wl,--wrap=_ZN13WDL_Resampler15ResamplePrepareEiiPPf
                     -Wl,--wrap=_ZN13WDL_Resampler11ResampleOutEPfiii)

target_compile_options(app PRIVATE
    -Wno-undef
    -Wno-missing-field-initializers
    $<$<COMPILE_LANGUAGE:CXX>:-Wno-volatile>
)
# BTstack and TinyUSB are vendored code built with the project's flags;
# downgrade their warnings rather than patch them.
set_source_files_properties(${BTSTACK_SOURCES} ${TINYUSB_SOURCES} PROPERTIES
    COMPILE_OPTIONS "-Wno-maybe-uninitialized;-Wno-unused-variable;-Wno-unused-function")

if(DS5_BL616_DIAG_LOG)
    target_sources(app PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/diag_log.c"
                               "${CMAKE_CURRENT_SOURCE_DIR}/diag_probes.c")
    # Every console byte is copied into the log ring by wrapping the SDK's
    # UART output calls (diag_log.c), so nothing else needs to change.
    sdk_add_link_options(-Wl,--wrap=bflb_uart_putchar
                         -Wl,--wrap=bflb_uart_put
                         -Wl,--wrap=bflb_uart_put_block)
    # CPU exceptions are written into the persistent log, then reset
    # (diag_log.c), instead of the SDK's console core dump.
    sdk_add_link_options(-Wl,--wrap=exception_entry)
    # Main-loop position markers (diag_probes.c): every call the shared main
    # loop makes, wrapped where main.cpp links to it. The C++ names are the
    # ones main.cpp.obj references.
    sdk_add_link_options(-Wl,--wrap=_ZN4port15watchdog_updateEv
                         -Wl,--wrap=_ZN4port17bt_transport_pollEv
                         -Wl,--wrap=_Z7bt_taskv
                         -Wl,--wrap=_Z18usb_reconnect_taskv
                         -Wl,--wrap=tud_task_ext
                         -Wl,--wrap=_Z9wake_taskv
                         -Wl,--wrap=_Z20button_shortcut_taskv
                         -Wl,--wrap=_Z16battery_led_tickv
                         -Wl,--wrap=_Z12button_checkv
                         -Wl,--wrap=_Z16bt_inquiring_ledv)
    # Variant P: every caller that takes the USB device off the bus, logged
    # with its return address (diag_probes.c).
    sdk_add_link_options(-Wl,--wrap=tud_disconnect
                         -Wl,--wrap=tud_connect)
    # Variant T: after a reset those disconnects are not applied, except the
    # one inside usb_reconnect() (diag_probes.c), which this marks.
    sdk_add_link_options(-Wl,--wrap=_Z13usb_reconnectb)
    # Variant Q: the speaker pipeline per stage and CPU per task
    # (diag_audio.cpp). The calls audio.cpp makes out of its own unit, and
    # TinyUSB's FIFO write that audio_device.c makes into tusb_fifo.c.
    target_sources(app PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/diag_audio.cpp")
    set_source_files_properties("${CMAKE_CURRENT_SOURCE_DIR}/diag_audio.cpp" PROPERTIES
        COMPILE_OPTIONS "-std=gnu++20;-fsigned-char")
    sdk_add_link_options(-Wl,--wrap=opus_encode_float
                         -Wl,--wrap=opus_decode
                         -Wl,--wrap=_Z24speaker_resample_processR16SpeakerResamplerPf
                         -Wl,--wrap=tud_audio_n_read
                         -Wl,--wrap=tu_fifo_write_n_access_mode
                         -Wl,--wrap=_Z8bt_writePKht)
    # FreeRTOS's context-switch trace hooks (FreeRTOSConfig.h): defined for
    # every unit that links the SDK's interface library, so the SDK's own
    # tasks.c sees it too.
    sdk_add_compile_definitions(DS5_BL616_TASK_CPU=1)
endif()

sdk_set_main_file(main_bl616.c)

project(ds5_bridge_haute)

# Variant W (see "code in RAM" above). The libraries this build makes are
# renamed in place just before each link; the copies of the controller library
# and of libm's members are made first.
add_dependencies(${proj_name}.elf ds5_ram_libs)
set(_ram_in_place "freertos|$<TARGET_FILE:libfreertos>" "std|$<TARGET_FILE:libstd>" "libc|$<TARGET_FILE:liblibc>"
                  "app|$<TARGET_FILE:app>")
if(DS5_BL616_DIAG_LOG)
    list(APPEND _ram_in_place "lhal|$<TARGET_FILE:liblhal>")
endif()
foreach(_pair ${_ram_in_place})
    string(REPLACE "|" ";" _pair "${_pair}")
    list(GET _pair 0 _spec)
    list(GET _pair 1 _archive)
    add_custom_command(TARGET ${proj_name}.elf PRE_LINK
        COMMAND ${CMAKE_COMMAND} "-DAR=${CMAKE_AR}" "-DRANLIB=${CMAKE_RANLIB}"
                "-DOBJCOPY=${CMAKE_OBJCOPY}" "-DOBJDUMP=${CMAKE_OBJDUMP}"
                "-DARCHIVE=${_archive}" "-DSPEC=${DS5_RAM_DIR}/${_spec}.spec"
                "-DWORK_DIR=${DS5_RAM_DIR}/work_${_spec}"
                -P "${DS5_RAM_SCRIPT}"
        VERBATIM)
endforeach()
