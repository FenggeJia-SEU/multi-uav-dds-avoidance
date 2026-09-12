#pragma once

#include <cstdint>

namespace multi_uav
{
namespace platform
{

// All production real-UAV ZRDDS processes must share this default. Operators
// may override it explicitly, but a single process must never silently join a
// different domain from the rest of the real-aircraft chain.
constexpr std::uint32_t kDefaultRealUavDdsDomainId = 80;
constexpr std::uint32_t kMaximumRealUavDdsDomainId = 230;

} // namespace platform
} // namespace multi_uav
