#include "web/v2_calibration.h"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <fstream>
#include <stdexcept>

#include "ec_glove/pose_detector.h"
#include "ec_glove/resources.h"

namespace ec_glove::web {

JointAngles LoadV2Offsets(const std::filesystem::path& path) {
  try {
    std::ifstream file(path);
    if (!file)
      throw YAML::BadFile(path.u8string());
    const YAML::Node document = YAML::Load(file);
    if (document["glove_type"].as<std::string>() != "v2") {
      throw std::runtime_error("glove_type must be v2");
    }
    if (document["angle_units"].as<std::string>() != "degrees") {
      throw std::runtime_error("angle_units must be degrees");
    }
    // These defaults belong to the glove version, independent of hand side,
    // operator and saved personal pose calibration. Convert to runtime radians.
    const YAML::Node matrix = document["offsets"];
    constexpr double kDegreesToRadians = 3.14159265358979323846 / 180.0;
    if (!matrix.IsSequence() || matrix.size() != kFingerCount) {
      throw std::runtime_error("offsets must have 5 SPI rows");
    }
    JointAngles offsets{};
    for (std::size_t finger = 0; finger < kFingerCount; ++finger) {
      if (!matrix[finger].IsSequence() || matrix[finger].size() != kEncodersPerFinger) {
        throw std::runtime_error("each offsets row must have 10 CS values");
      }
      for (std::size_t cs = 0; cs < kEncodersPerFinger; ++cs) {
        const double value = matrix[finger][cs].as<double>();
        if (!std::isfinite(value))
          throw std::runtime_error("offsets must be finite");
        const double radians = value * kDegreesToRadians;
        if (!std::isfinite(radians))
          throw std::runtime_error("offset conversion must be finite");
        offsets[finger * kEncodersPerFinger + cs] = radians;
      }
    }
    return offsets;
  } catch (const std::exception& error) {
    throw std::runtime_error("invalid V2 calibration " + path.u8string() + ": " + error.what());
  }
}

std::filesystem::path V2CalibrationPath(HandSide side, const std::string& type) {
  const auto v1 = resources::UserCalibrationPath(side);
  return v1.empty() ? std::filesystem::path{} : v1.parent_path() / type / v1.filename();
}

Result V2PreviewCalibrationInfo(const std::string& yaml, HandSide side, JointAngles& zero_angles, bool& skeleton_ready,
                                const std::string& type, HandPose* zero_pose) {
  DetectorOptions options;
  options.side = side;
  std::string initial;
  if (const auto loaded = resources::LoadPoseInputs(type, side, options.urdf_xml, initial); !loaded)
    return loaded;
  options.calibration_yaml = yaml;
  Result error;
  auto detector = PoseDetector::Create(options, &error);
  if (!detector)
    return error;
  if (const auto updated = detector->Update(JointAngles{}, EncoderValidity{}); !updated)
    return updated;
  zero_angles = detector->GetCalibratedAngles();
  skeleton_ready = detector->IsSkeletonReady();
  if (zero_pose && skeleton_ready)
    return detector->GetPose(*zero_pose);
  return {};
}

Result LoadV2PoseInputs(const std::filesystem::path& root, HandSide side, std::string& urdf, std::string& calibration) {
  return resources::LoadPoseInputs("v2", side, urdf, calibration, root);
}

}  // namespace ec_glove::web
