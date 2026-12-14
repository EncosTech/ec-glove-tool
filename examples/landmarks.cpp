// Native SDK example: angles -> 21 MediaPipe points, in URDF root coordinates.
#include <chrono>
#include <csignal>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <thread>

#include "demo_options.h"
#include "ec_glove/glove.h"
#include "ec_glove/pose_detector.h"
#include "ec_glove/resources.h"
#include "soem_master.h"

namespace {
volatile std::sig_atomic_t stopped = 0;
void Stop(int) {
  stopped = 1;
}
bool Read(const std::string& path, std::string& text) {
  std::ifstream file(path);
  if (!file)
    return false;
  text.assign(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
  return !text.empty();
}
}  // namespace

int main(int argc, char** argv) {
  DemoOptions options;
  if (!ParseDemoOptions(argc, argv, options)) {
    DemoUsage(argv[0]);
    return 1;
  }
  if (options.help) {
    DemoUsage(argv[0]);
    return 0;
  }
  ec_glove::DetectorOptions detector_options;
  detector_options.side = options.side;
  ec_glove::Result result;
  if (options.urdf.empty() || options.calibration.empty()) {
    result = ec_glove::resources::LoadPoseInputs(options.glove_type, options.side, detector_options.urdf_xml,
                                                 detector_options.calibration_yaml);
    if (!result) {
      std::fprintf(stderr, "%s\n", result.message.c_str());
      return 2;
    }
  }
  if ((!options.urdf.empty() && !Read(options.urdf, detector_options.urdf_xml)) ||
      (!options.calibration.empty() && !Read(options.calibration, detector_options.calibration_yaml))) {
    std::fprintf(stderr, "cannot read supplied model/calibration file\n");
    return 2;
  }
  auto detector = ec_glove::PoseDetector::Create(detector_options, &result);
  if (!detector) {
    std::fprintf(stderr, "%s\n", result.message.c_str());
    return 2;
  }
  if (!detector->IsSkeletonReady()) {
    std::fprintf(stderr, "Complete ec-glove-tool calibrate-pose for this version/hand before reading landmarks.\n");
    return 2;
  }
  std::signal(SIGINT, Stop);
  std::signal(SIGTERM, Stop);
  auto glove = ec_glove::Glove::Create(options.side);
  ec_glove::SoemMaster master({options.interface, options.rate});
  result = master.Attach(options.slave, glove->GetPdoDevice());
  if (result)
    result = master.Start();
  if (!result) {
    std::fprintf(stderr, "%s\n", result.message.c_str());
    return 2;
  }
  unsigned long frame = 0;
  while (!stopped && (!options.frames || frame < options.frames)) {
    ec_glove::JointAngles angles{};
    ec_glove::EncoderValidity valid{};
    ec_glove::HandPose pose{};
    if (glove->ReadJointAngles(angles, &valid) && detector->Update(angles, valid) && detector->GetPose(pose)) {
      std::printf("%s %s landmarks_m:", options.glove_type.c_str(), ec_glove::SideName(options.side));
      for (std::size_t point = 0; point < ec_glove::kPoseLandmarkCount; ++point)
        std::printf(" (%.5f %.5f %.5f)", pose[3 * point], pose[3 * point + 1], pose[3 * point + 2]);
      std::printf(" valid:");
      for (bool online : valid)
        std::printf("%d", online ? 1 : 0);
      std::printf("\n");
      std::fflush(stdout);
      ++frame;
    }
    std::this_thread::sleep_for(std::chrono::duration<double>(1.0 / options.rate));
  }
  result = master.Stop();
  if (!result)
    std::fprintf(stderr, "%s\n", result.message.c_str());
  return result ? 0 : 3;
}
