# Variant W: moves chosen code of a static library from XIP flash to RAM.
#
#   cmake -DAR=<ar> -DRANLIB=<ranlib> -DOBJCOPY=<objcopy> -DOBJDUMP=<objdump>
#         -DARCHIVE=<lib.a> -DSPEC=<spec file> -DWORK_DIR=<scratch dir>
#         [-DSOURCE_ARCHIVE=<prebuilt lib.a>] [-DSOURCE_MODE=<all|members>]
#         -P sections_to_ram.cmake
#
# The spec file has one line per archive member:
#
#   <member>                    every .text* section of the member
#   <member> <regex>            only the .text.<function> sections whose
#                               <function> matches the regex (anchored)
#   <member> <regex> +rodata    also the member's .rodata* and .srodata*
#                               sections (constant tables), whole
#   <member>#<n> ...            the n-th member of that name, for a library
#                               that holds two objects with one name (the
#                               firmware's libapp.a has BTstack's and TinyUSB's
#                               hid_device.c.obj); in-place libraries only
#
# A line with a regex that selects nothing is an error: a list that has
# stopped matching the code must not pass for one that still moves it.
#
# Each selected section is renamed to .tcm_code.ram<old name>. The SDK's linker
# script (bsp/board/bl616dk/bl616_common.ld.in) collects *(.tcm_code.*) into
# its itcm output section, which lives in RAM and which the startup code copies
# from flash before main() -- where PORT_FAST_FUNC code already goes. Sections
# keep their per-function names after the prefix, so --gc-sections still drops
# what nothing references.
#
# Without SOURCE_ARCHIVE the archive is changed in place (a library this build
# made). With SOURCE_ARCHIVE, a library this build did not make (the SDK's
# prebuilt Bluetooth controller, the toolchain's libm) is left untouched and
# ARCHIVE is written new from it: every member with SOURCE_MODE=all (ARCHIVE
# then replaces the original on the link line), or only the listed members with
# SOURCE_MODE=members (ARCHIVE is then linked ahead of the original, so the
# linker takes these copies and never pulls the originals).
#
# Idempotent: renamed sections no longer start with .text/.rodata/.srodata.
# Why this exists and what was measured: see CMakeLists.txt.

foreach(v AR RANLIB OBJCOPY OBJDUMP ARCHIVE SPEC WORK_DIR)
    if(NOT DEFINED ${v} OR "${${v}}" STREQUAL "")
        message(FATAL_ERROR "sections_to_ram.cmake: ${v} is not set")
    endif()
endforeach()
if(NOT EXISTS "${SPEC}")
    message(FATAL_ERROR "sections_to_ram.cmake: spec file ${SPEC} does not exist")
endif()

file(REMOVE_RECURSE "${WORK_DIR}")
file(MAKE_DIRECTORY "${WORK_DIR}")

set(_in_place TRUE)
if(DEFINED SOURCE_ARCHIVE AND NOT "${SOURCE_ARCHIVE}" STREQUAL "")
    set(_in_place FALSE)
    if(NOT EXISTS "${SOURCE_ARCHIVE}")
        message(FATAL_ERROR "sections_to_ram.cmake: ${SOURCE_ARCHIVE} does not exist")
    endif()
    if(NOT DEFINED SOURCE_MODE)
        set(SOURCE_MODE members)
    endif()
    if(SOURCE_MODE STREQUAL "all")
        file(COPY "${SOURCE_ARCHIVE}" DESTINATION "${WORK_DIR}/src")
        get_filename_component(_src_name "${SOURCE_ARCHIVE}" NAME)
        file(REMOVE "${ARCHIVE}")
        file(RENAME "${WORK_DIR}/src/${_src_name}" "${ARCHIVE}")
        set(_extract_from "${ARCHIVE}")
    elseif(SOURCE_MODE STREQUAL "members")
        file(REMOVE "${ARCHIVE}")
        set(_extract_from "${SOURCE_ARCHIVE}")
    else()
        message(FATAL_ERROR "sections_to_ram.cmake: SOURCE_MODE must be all or members")
    endif()
else()
    set(_extract_from "${ARCHIVE}")
endif()

file(STRINGS "${SPEC}" _lines)
set(_total 0)
set(_members_done "")
foreach(line ${_lines})
    string(STRIP "${line}" line)
    if(line STREQUAL "" OR line MATCHES "^#")
        continue()
    endif()
    string(REGEX REPLACE "[ \t]+" ";" parts "${line}")
    list(LENGTH parts nparts)
    list(GET parts 0 m)
    set(instance "")
    if(m MATCHES "^(.*)#([0-9]+)$")
        set(m "${CMAKE_MATCH_1}")
        set(instance "${CMAKE_MATCH_2}")
        if(NOT _in_place)
            message(FATAL_ERROR "sections_to_ram.cmake: ${m}#${instance}: an instance number needs an in-place library")
        endif()
    endif()
    set(fn_regex "")
    set(with_rodata FALSE)
    if(nparts GREATER 1)
        list(GET parts 1 fn_regex)
        if(fn_regex STREQUAL "*")
            set(fn_regex "")
        endif()
    endif()
    if(nparts GREATER 2)
        list(GET parts 2 flag)
        if(flag STREQUAL "+rodata")
            set(with_rodata TRUE)
        else()
            message(FATAL_ERROR "sections_to_ram.cmake: unknown flag '${flag}' for ${m}")
        endif()
    endif()

    file(REMOVE "${WORK_DIR}/${m}")
    if(instance STREQUAL "")
        execute_process(COMMAND "${AR}" x "${_extract_from}" "${m}"
                        WORKING_DIRECTORY "${WORK_DIR}" RESULT_VARIABLE rc ERROR_VARIABLE err)
    else()
        execute_process(COMMAND "${AR}" xN "${instance}" "${_extract_from}" "${m}"
                        WORKING_DIRECTORY "${WORK_DIR}" RESULT_VARIABLE rc ERROR_VARIABLE err)
    endif()
    if(NOT rc EQUAL 0 OR NOT EXISTS "${WORK_DIR}/${m}")
        message(FATAL_ERROR "sections_to_ram.cmake: could not extract ${m} from ${_extract_from}: ${err}")
    endif()
    execute_process(COMMAND "${OBJDUMP}" -h "${WORK_DIR}/${m}"
                    OUTPUT_VARIABLE hdr RESULT_VARIABLE rc)
    if(NOT rc EQUAL 0)
        message(FATAL_ERROR "sections_to_ram.cmake: objdump -h failed on ${m}")
    endif()
    # objdump -h lines: "  3 .text.foo     000001a4  00000000 ..." (index, name, size hex)
    string(REGEX MATCHALL "\n +[0-9]+ +(\\.(text|rodata|srodata)[^ \n]*) +[0-9a-fA-F]+" secs "${hdr}")
    set(args "")
    set(bytes 0)
    set(count 0)
    foreach(l ${secs})
        string(REGEX REPLACE "\n +[0-9]+ +([^ ]+) +([0-9a-fA-F]+)" "\\1;\\2" pair "${l}")
        list(GET pair 0 name)
        list(GET pair 1 size_hex)
        math(EXPR size "0x${size_hex}")
        if(size EQUAL 0)
            continue()
        endif()
        set(take FALSE)
        if(name MATCHES "^\\.text")
            if(fn_regex STREQUAL "")
                set(take TRUE)
            else()
                string(REGEX REPLACE "^\\.text\\.?" "" fn "${name}")
                if(fn MATCHES "^(${fn_regex})$")
                    set(take TRUE)
                endif()
            endif()
        elseif(with_rodata)
            set(take TRUE)
        endif()
        if(take)
            math(EXPR bytes "${bytes} + ${size}")
            math(EXPR count "${count} + 1")
            list(APPEND args "--rename-section" "${name}=.tcm_code.ram${name}")
        endif()
    endforeach()
    if(args)
        execute_process(COMMAND "${OBJCOPY}" ${args} "${WORK_DIR}/${m}" RESULT_VARIABLE rc ERROR_VARIABLE err)
        if(NOT rc EQUAL 0)
            message(FATAL_ERROR "sections_to_ram.cmake: objcopy failed on ${m}: ${err}")
        endif()
    elseif(NOT fn_regex STREQUAL "")
        # Nothing left to rename is fine on a second run over the same
        # library (the sections are already renamed); nothing at all is not.
        string(REGEX MATCHALL "\n +[0-9]+ +\\.tcm_code\\.ram[^ \n]* +[0-9a-fA-F]+" done "${hdr}")
        if(NOT done)
            message(FATAL_ERROR "sections_to_ram.cmake: ${m}: the regex selects no function: ${fn_regex}")
        endif()
    endif()
    if(_in_place OR SOURCE_MODE STREQUAL "all")
        if(args)
            if(instance STREQUAL "")
                execute_process(COMMAND "${AR}" rD "${ARCHIVE}" "${WORK_DIR}/${m}" RESULT_VARIABLE rc ERROR_VARIABLE err)
            else()
                # ar replaces only the first member of a name: take this
                # instance out and add the renamed object at the end (the
                # library is linked whole, so the order does not matter).
                execute_process(COMMAND "${AR}" dN "${instance}" "${ARCHIVE}" "${m}" RESULT_VARIABLE rc ERROR_VARIABLE err)
                if(rc EQUAL 0)
                    execute_process(COMMAND "${AR}" qD "${ARCHIVE}" "${WORK_DIR}/${m}" RESULT_VARIABLE rc ERROR_VARIABLE err)
                endif()
            endif()
            if(NOT rc EQUAL 0)
                message(FATAL_ERROR "sections_to_ram.cmake: could not replace ${m} in ${ARCHIVE}: ${err}")
            endif()
        endif()
    else()
        execute_process(COMMAND "${AR}" qD "${ARCHIVE}" "${WORK_DIR}/${m}" RESULT_VARIABLE rc ERROR_VARIABLE err)
        if(NOT rc EQUAL 0)
            message(FATAL_ERROR "sections_to_ram.cmake: could not add ${m} to ${ARCHIVE}: ${err}")
        endif()
    endif()
    math(EXPR _total "${_total} + ${bytes}")
    message(STATUS "sections_to_ram: ${m}: ${count} sections, ${bytes} B renamed to .tcm_code.ram* (before --gc-sections)")
endforeach()
execute_process(COMMAND "${RANLIB}" -D "${ARCHIVE}" RESULT_VARIABLE rc)
if(NOT rc EQUAL 0)
    message(FATAL_ERROR "sections_to_ram.cmake: ranlib failed on ${ARCHIVE}")
endif()
message(STATUS "sections_to_ram: ${_total} B in all (before --gc-sections) in ${ARCHIVE}")
