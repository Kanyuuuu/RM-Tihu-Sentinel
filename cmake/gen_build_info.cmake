# Generate build provenance header without timestamps so unchanged commits avoid rebuilds.
if(NOT DEFINED REPO_ROOT OR NOT DEFINED OUTPUT_FILE)
    message(FATAL_ERROR "gen_build_info.cmake requires REPO_ROOT and OUTPUT_FILE")
endif()

if(NOT DEFINED BUILD_TYPE OR BUILD_TYPE STREQUAL "")
    set(BUILD_TYPE "Unknown")
endif()

set(GIT_SHA_STR "00000000")
set(GIT_SHA_U32 "0x00000000U")
set(GIT_DIRTY "false")

find_package(Git QUIET)
if(GIT_FOUND)
    execute_process(
        COMMAND "${GIT_EXECUTABLE}" -C "${REPO_ROOT}" rev-parse --short=8 HEAD
        OUTPUT_VARIABLE _raw_sha
        RESULT_VARIABLE _sha_rc
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
    )
    if(_sha_rc EQUAL 0 AND NOT _raw_sha STREQUAL "")
        string(LENGTH "${_raw_sha}" _sha_len)
        if(_sha_len GREATER 8)
            string(SUBSTRING "${_raw_sha}" 0 8 _raw_sha)
        endif()
        if(_raw_sha MATCHES "^[0-9a-fA-F]+$")
            set(GIT_SHA_STR "${_raw_sha}")
            set(GIT_SHA_U32 "0x${_raw_sha}U")
        endif()
    endif()

    execute_process(
        COMMAND "${GIT_EXECUTABLE}" -C "${REPO_ROOT}" status --porcelain=v1 --untracked-files=no
        OUTPUT_VARIABLE _dirty_out
        RESULT_VARIABLE _dirty_rc
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
    )
    if(_dirty_rc EQUAL 0 AND NOT _dirty_out STREQUAL "")
        set(GIT_DIRTY "true")
    endif()
endif()

if(BUILD_TYPE MATCHES "^(Release|RelWithDebInfo|MinSizeRel)$")
    set(IS_RELEASE "true")
else()
    set(IS_RELEASE "false")
endif()

if(GIT_DIRTY STREQUAL "true")
    set(DIRTY_LABEL "dirty")
else()
    set(DIRTY_LABEL "clean")
endif()

get_filename_component(_out_dir "${OUTPUT_FILE}" DIRECTORY)
file(MAKE_DIRECTORY "${_out_dir}")

set(_tmp_file "${OUTPUT_FILE}.tmp")
file(WRITE "${_tmp_file}"
"#pragma once

#include <cstdint>

namespace build_info::generated
{
inline constexpr const char* GIT_SHA_STR = \"${GIT_SHA_STR}\";
inline constexpr uint32_t GIT_SHA_U32 = ${GIT_SHA_U32};
inline constexpr bool GIT_DIRTY = ${GIT_DIRTY};
inline constexpr bool IS_RELEASE = ${IS_RELEASE};
inline constexpr const char* BUILD_TYPE = \"${BUILD_TYPE}\";
inline constexpr const char* BANNER = \"SHAOBING_FW|${BUILD_TYPE}|${GIT_SHA_STR}|${DIRTY_LABEL}\";
}  // namespace build_info::generated
")

execute_process(
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${_tmp_file}" "${OUTPUT_FILE}"
    RESULT_VARIABLE _copy_rc
)
file(REMOVE "${_tmp_file}")

if(NOT _copy_rc EQUAL 0)
    message(FATAL_ERROR "Failed to update ${OUTPUT_FILE}")
endif()
