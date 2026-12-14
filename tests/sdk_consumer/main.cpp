// Compile and run against the installed shared SDK, with no internal headers.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <utility>

#include "ec_glove/glove.h"
#include "ec_glove/pose_calibrator.h"
#include "ec_glove/pose_detector.h"
#include "ec_glove/resources.h"

namespace {
void Check(bool condition, const char* message) {
  if (!condition) {
    std::fprintf(stderr, "%s\n", message);
    std::exit(1);
  }
}
}  // namespace

int main() {
  using namespace ec_glove;
  const char* config_override = std::getenv("EC_GLOVE_CONFIG_DIR");
  const char* xdg_override = std::getenv("XDG_CONFIG_HOME");
  const std::string saved_config = config_override ? config_override : "";
  const std::string saved_xdg = xdg_override ? xdg_override : "";
  ::unsetenv("EC_GLOVE_CONFIG_DIR");
  const auto xdg = std::filesystem::temp_directory_path() / "ec-glove-sdk-xdg-test";
  ::setenv("XDG_CONFIG_HOME", xdg.c_str(), 1);
  Check(resources::UserCalibrationPath(HandSide::kLeft) == xdg / "ec-glove/calibration/left.yaml",
        "packaged SDK uses the caller's XDG config directory");
  if (const char* account_root = std::getenv("HOME");
      account_root && std::filesystem::path(account_root).is_absolute()) {
    ::setenv("XDG_CONFIG_HOME", "relative-path-is-invalid", 1);
    Check(resources::UserCalibrationPath(HandSide::kRight) ==
              std::filesystem::path(account_root) / ".config/ec-glove/calibration/right.yaml",
          "relative XDG config roots fall back to the caller's home");
  }
  if (config_override)
    ::setenv("EC_GLOVE_CONFIG_DIR", saved_config.c_str(), 1);
  if (xdg_override)
    ::setenv("XDG_CONFIG_HOME", saved_xdg.c_str(), 1);
  else
    ::unsetenv("XDG_CONFIG_HOME");
  CalibrationCommand command;
  CalibrationCommand copy(command);
  CalibrationCommand moved(std::move(copy));
  copy = command;
  moved = std::move(copy);
  Check(!command.Get().result, "default command must fail");
  Check(command.GetState() == CalibrationCommand::State::kFailed, "default command state");
  Check(command.WaitFor(std::chrono::milliseconds(0)) == std::future_status::ready, "default command readiness");
  for (const auto side : {HandSide::kLeft, HandSide::kRight}) {
    auto glove = Glove::Create(side);
    Check(glove && !glove->IsLinked() && glove->GetHandSide() == side, "offline glove");
    (void)glove->GetPdoDevice();
    EncoderValues values{};
    JointAngles angles{};
    EncoderValidity valid{};
    Check(!glove->ReadEncoderValues(values, &valid), "offline raw read");
    Check(!glove->ReadJointAngles(angles, &valid), "offline angle read");
    Check(!resources::UserCalibrationPath(side).empty(), "personal calibration path");
    for (const auto* version : {"v1", "v2"}) {
      DetectorOptions options;
      options.side = side;
      auto result = resources::LoadPoseInputs(version, side, options.urdf_xml, options.calibration_yaml);
      Check(result.Ok(), result.message.c_str());
      auto detector = PoseDetector::Create(options, &result);
      Check(detector != nullptr, result.message.c_str());
      Check(detector->Update(angles, valid).Ok(), "offline zero update");
      HandPose pose{};
      Check(detector->GetPose(pose).Ok(), "pose output");
      for (const auto coordinate : pose)
        Check(std::isfinite(coordinate), "finite pose coordinates");
      (void)detector->GetCalibratedAngles();
      (void)detector->GetEncoderValidity();
      (void)detector->IsSkeletonReady();
      Check(detector->SetCalibrationYaml(detector->GetCalibrationYaml()).Ok(), "calibration round trip");
      CalibratorOptions calibration;
      calibration.side = side;
      calibration.urdf_xml = options.urdf_xml;
      calibration.initial_calibration_yaml = options.calibration_yaml;
      auto calibrator = PoseCalibrator::Create(calibration, &result);
      Check(calibrator != nullptr, result.message.c_str());
      std::string snapshot;
      Check(calibrator->SnapshotCalibrationYaml(snapshot).Ok(), "calibrator snapshot");
      (void)calibrator->IsComplete();
      std::printf("%s %s SDK OK\n", version, SideName(side));
    }
  }
  std::string urdf, yaml;
  for (const auto side : {HandSide::kLeft, HandSide::kRight})
    Check(!resources::LoadPoseInputs("v2_medium", side, urdf, yaml), "removed model rejected");
  Check(!resources::LoadPoseInputs("invalid", HandSide::kLeft, urdf, yaml), "invalid version rejected");
  Check(!resources::ResourceRoot().empty() && !resources::V2DefaultsPath().empty(), "resource paths");
}
