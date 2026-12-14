#pragma once
#include <array>
#include <string>

#include "ec_glove/types.h"
namespace ec_glove::web {
inline constexpr std::array<const char*, kFingerCount> kFingerNames{"thumb", "index", "middle", "ring", "little"};

inline constexpr std::array<const char*, kEncodersPerFinger> kJointSuffixes{
    "mcp_yaw", "mcp_1", "mcp_2", "mcp_3", "pip_1", "pip_2", "pip_3", "dip_1", "dip_2", "dip_3"};

inline std::string V1JointName(HandSide side, std::size_t finger, std::size_t channel) {
  return std::string(SideName(side)) + "_glove_" + kFingerNames[finger] + "_" + kJointSuffixes[channel];
}
}  // namespace ec_glove::web
