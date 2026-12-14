#pragma once

#include <filesystem>
#include <string>

#include "ec_glove/types.h"

namespace ec_glove::web {

// Version-only defaults in radians; validates the degree YAML and throws on
// malformed files. Both hands share this table.
JointAngles LoadV2Offsets(const std::filesystem::path& path);
std::filesystem::path V2CalibrationPath(HandSide side, const std::string& type = "v2");
// Original V2 URDF and initial per-hand calibration. Only V2 personal files
// are loaded; current version defaults always win over saved base offsets.
Result V2PreviewCalibrationInfo(const std::string& calibration, HandSide side, JointAngles& zero_angles,
                                bool& skeleton_ready, const std::string& type = "v2", HandPose* zero_pose = nullptr);
Result LoadV2PoseInputs(const std::filesystem::path& resources, HandSide side, std::string& urdf,
                        std::string& calibration);

}  // namespace ec_glove::web
