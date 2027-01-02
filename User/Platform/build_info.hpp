#pragma once

#include <cstdint>

namespace build_info
{
struct BuildInfo
{
    const char* git_sha_str;
    uint32_t git_sha_u32;
    bool git_dirty;
    bool is_release;
    const char* build_type;
    const char* banner;
};

extern const BuildInfo g_build_info;

const BuildInfo& current();
}  // namespace build_info
