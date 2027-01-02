#include "User/Platform/build_info.hpp"

#include "build_info_generated.hpp"

namespace build_info
{
__attribute__((used)) const BuildInfo g_build_info{
    .git_sha_str = generated::GIT_SHA_STR,
    .git_sha_u32 = generated::GIT_SHA_U32,
    .git_dirty = generated::GIT_DIRTY,
    .is_release = generated::IS_RELEASE,
    .build_type = generated::BUILD_TYPE,
    .banner = generated::BANNER
};

const BuildInfo& current()
{
    return g_build_info;
}
}  // namespace build_info
