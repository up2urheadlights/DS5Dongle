# Variant S: moves the CELT encoder's hot code and constants from XIP flash to
# RAM, run as a POST_BUILD step of the ds5_opus static library (CMakeLists.txt).
#
#   cmake -DAR=<ar> -DRANLIB=<ranlib> -DOBJCOPY=<objcopy> -DOBJDUMP=<objdump>
#         -DARCHIVE=<libds5_opus.a> -DMEMBERS=<a.c.obj,b.c.obj,...>
#         -DWORK_DIR=<scratch dir> -P opus_to_ram.cmake
#
# Each listed member is extracted, every .text*, .rodata* and .srodata* section
# in it is renamed to .tcm_code.opus<old name>, and the member is put back. The
# SDK's linker script (bsp/board/bl616dk/bl616_common.ld.in) collects
# *(.tcm_code.*) into its itcm output section, which lives in RAM and which the
# startup code (start_load.c) copies from flash before main() -- the same place
# PORT_FAST_FUNC code goes. Only these members are touched, so the rest of
# Opus, and every other library, stays in flash. --gc-sections still applies:
# the sections keep their per-function names after the prefix.
#
# Idempotent: renamed sections no longer start with .text/.rodata/.srodata.

foreach(v AR RANLIB OBJCOPY OBJDUMP ARCHIVE MEMBERS WORK_DIR)
    if(NOT DEFINED ${v} OR "${${v}}" STREQUAL "")
        message(FATAL_ERROR "opus_to_ram.cmake: ${v} is not set")
    endif()
endforeach()

string(REPLACE "," ";" MEMBERS "${MEMBERS}")
file(REMOVE_RECURSE "${WORK_DIR}")
file(MAKE_DIRECTORY "${WORK_DIR}")

set(_total 0)
foreach(m ${MEMBERS})
    execute_process(COMMAND "${AR}" x "${ARCHIVE}" "${m}"
                    WORKING_DIRECTORY "${WORK_DIR}" RESULT_VARIABLE rc ERROR_VARIABLE err)
    if(NOT rc EQUAL 0 OR NOT EXISTS "${WORK_DIR}/${m}")
        message(FATAL_ERROR "opus_to_ram.cmake: could not extract ${m} from ${ARCHIVE}: ${err}")
    endif()
    execute_process(COMMAND "${OBJDUMP}" -h "${WORK_DIR}/${m}"
                    OUTPUT_VARIABLE hdr RESULT_VARIABLE rc)
    if(NOT rc EQUAL 0)
        message(FATAL_ERROR "opus_to_ram.cmake: objdump -h failed on ${m}")
    endif()
    # objdump -h lines: "  3 .text.foo     000001a4  00000000 ..." (index, name, size hex)
    string(REGEX MATCHALL "\n +[0-9]+ +(\\.(text|rodata|srodata)[^ \n]*) +[0-9a-fA-F]+" lines "${hdr}")
    set(args "")
    set(bytes 0)
    foreach(l ${lines})
        string(REGEX REPLACE "\n +[0-9]+ +([^ ]+) +([0-9a-fA-F]+)" "\\1;\\2" pair "${l}")
        list(GET pair 0 name)
        list(GET pair 1 size_hex)
        math(EXPR size "0x${size_hex}")
        math(EXPR bytes "${bytes} + ${size}")
        list(APPEND args "--rename-section" "${name}=.tcm_code.opus${name}")
    endforeach()
    if(args)
        execute_process(COMMAND "${OBJCOPY}" ${args} "${WORK_DIR}/${m}" RESULT_VARIABLE rc ERROR_VARIABLE err)
        if(NOT rc EQUAL 0)
            message(FATAL_ERROR "opus_to_ram.cmake: objcopy failed on ${m}: ${err}")
        endif()
        execute_process(COMMAND "${AR}" rD "${ARCHIVE}" "${WORK_DIR}/${m}" RESULT_VARIABLE rc ERROR_VARIABLE err)
        if(NOT rc EQUAL 0)
            message(FATAL_ERROR "opus_to_ram.cmake: could not replace ${m} in ${ARCHIVE}: ${err}")
        endif()
    endif()
    math(EXPR _total "${_total} + ${bytes}")
    message(STATUS "opus_to_ram: ${m}: ${bytes} B of code/constants renamed to .tcm_code.opus*")
endforeach()
execute_process(COMMAND "${RANLIB}" -D "${ARCHIVE}" RESULT_VARIABLE rc)
if(NOT rc EQUAL 0)
    message(FATAL_ERROR "opus_to_ram.cmake: ranlib failed on ${ARCHIVE}")
endif()
message(STATUS "opus_to_ram: ${_total} B in all (before --gc-sections) in ${ARCHIVE}")
