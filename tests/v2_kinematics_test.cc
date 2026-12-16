#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <nlohmann/json.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <random>

#include "ec_glove/pose_calibrator.h"
#include "ec_glove/pose_detector.h"
#include "ec_glove/resources.h"
#include "kinematics/calibration_io.h"
#include "kinematics/equal_length_finger_antidistortion.h"
#include "kinematics/hand_model.h"
#include "kinematics/tip_contact_compensation.h"
#include "temp_directory.h"
#include "web/pose_session.h"
#include "web/v2_calibration.h"

namespace ec_glove::web {
namespace {
void ExpectHumanReferenceLengths(const YAML::Node& document, HandSide side) {
  const std::array<std::array<double, 3>, 5> millimetres{{{46.22, 31.57, 27.34},
                                                          {39.78, 22.38, 19.66},
                                                          {44.63, 26.33, 21.35},
                                                          {41.37, 25.65, 21.25},
                                                          {32.74, 18.11, 19.69}}};
  const std::array<const char*, 3> keys{"long_segment_length", "middle_segment_length", "short_segment_length"};
  for (std::size_t finger = 0; finger < 5; ++finger)
    for (std::size_t segment = 0; segment < 3; ++segment)
      EXPECT_NEAR(document[SideName(side)]["fit_results"][kFingerNames[finger]][keys[segment]].as<double>(),
                  millimetres[finger][segment] / 1000.0, 1e-12);
}

class V2Kinematics : public testing::TestWithParam<HandSide> {
protected:
  std::filesystem::path config;
  std::string previous;
  bool had_previous{false};
  void SetUp() override {
    config = test::CreateTemporaryDirectory();
#ifdef _WIN32
    if (const auto* value = _wgetenv(L"EC_GLOVE_CONFIG_DIR")) {
      previous = std::filesystem::path(value).u8string();
      had_previous = true;
    }
    _wputenv_s(L"EC_GLOVE_CONFIG_DIR", config.c_str());
#else
    if (const char* value = std::getenv("EC_GLOVE_CONFIG_DIR")) {
      previous = value;
      had_previous = true;
    }
    ::setenv("EC_GLOVE_CONFIG_DIR", config.c_str(), 1);
#endif
  }
  void BuildContactSession(PoseSessionOptions& web) {
    const auto side = GetParam();
    ASSERT_TRUE(resources::EnsureV2PersonalCalibration(side));
    CalibratorOptions options;
    options.side = side;
    ASSERT_TRUE(LoadV2PoseInputs(TEST_RESOURCE_ROOT, side, options.urdf_xml, options.initial_calibration_yaml));
    Result error;
    auto calibrator = PoseCalibrator::Create(options, &error);
    ASSERT_NE(calibrator, nullptr) << error.message;
    EXPECT_FALSE(calibrator->IsComplete());
    EncoderValidity valid{};
    valid.fill(true);
    JointAngles angles{};
    for (auto action : {CalibrationAction::kIndexThumbTipContact, CalibrationAction::kMiddleThumbTipContact,
                        CalibrationAction::kRingThumbTipContact, CalibrationAction::kLittleThumbTipContact}) {
      ASSERT_TRUE(calibrator->Begin(action));
      ASSERT_TRUE(calibrator->AppendSample(action, angles, valid));
      ASSERT_TRUE(calibrator->Finish(action));
      angles.fill(angles[0] + 0.7);
    }
    web.glove_type = "v2";
    web.side = side;
    web.urdf_xml = options.urdf_xml;
    web.output_path = (config / "closure.yaml").u8string();
    ASSERT_TRUE(calibrator->ExportCalibration(web.initial_calibration_yaml));
  }

  void TearDown() override {
#ifdef _WIN32
    _wputenv_s(L"EC_GLOVE_CONFIG_DIR", std::filesystem::u8path(previous).c_str());
#else
    if (had_previous)
      ::setenv("EC_GLOVE_CONFIG_DIR", previous.c_str(), 1);
    else
      ::unsetenv("EC_GLOVE_CONFIG_DIR");
#endif
    if (!config.empty())
      std::filesystem::remove_all(config);
  }
};

TEST_P(V2Kinematics, EveryChannelMatchesOriginalUrdfFK) {
  std::string urdf, yaml;
  ASSERT_TRUE(LoadV2PoseInputs(TEST_RESOURCE_ROOT, GetParam(), urdf, yaml));
  std::unique_ptr<HandModel> model;
  ASSERT_TRUE(HandModel::Create(urdf, GetParam(), &model));
  ASSERT_TRUE(model->IsV2());
  EXPECT_TRUE(model->WristPlacement().translation().isApprox(
      Eigen::Vector3d(0, 0, GetParam() == HandSide::kLeft ? -.040 : -.038), 1e-12));
  const double yaw = GetParam() == HandSide::kLeft ? 0 : kPi / 2;
  EXPECT_TRUE(model->WristPlacement().rotation().isApprox(
      Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix(), 1e-12));
  pinocchio::Model reference;
  pinocchio::urdf::buildModelFromXML(urdf, reference);
  pinocchio::Data data(reference);
  constexpr const char* fingers[] = {"thumb", "fore", "middle", "ring", "pinky"};
  constexpr const char* suffixes[] = {"", "2", "3", "4", "5", "6", "7", "8", "9", "10"};
  constexpr const char* segments[] = {"long", "middle", "short"};
  for (std::size_t index = 0; index < kEncoderCount; ++index) {
    JointAngles angles{};
    angles[index] = .31;
    ASSERT_TRUE(model->UpdateKinematics(angles));
    auto q = pinocchio::neutral(reference);
    const std::string joint = std::string(fingers[index / 10]) + suffixes[index % 10];
    q[reference.idx_qs[reference.getJointId(joint)]] = .31;
    pinocchio::forwardKinematics(reference, data, q);
    pinocchio::updateFramePlacements(reference, data);
    EXPECT_TRUE(model->WristPlacement().isApprox(data.oMf[reference.getFrameId("mediapipe_wrist")], 1e-12));
    const auto fade_frame = std::string(SideName(GetParam())) + "_glove_wrist_link";
    EXPECT_TRUE(model->ThumbPositionPlacement().isApprox(data.oMf[reference.getFrameId(fade_frame)], 1e-12));
    for (std::size_t finger = 0; finger < 5; ++finger) {
      for (std::size_t bone = 0; bone < 3; ++bone) {
        const std::string frame = std::string(fingers[finger]) + "_" + segments[bone] + "_back_bone";
        const auto expected = data.oMf[reference.getFrameId(frame)];
        EXPECT_TRUE(model->BonePlacement(finger, bone).isApprox(expected, 1e-12)) << index << ": " << frame;
        EXPECT_TRUE(model->BoneAxis(finger, bone).direction.isApprox(expected.rotation().col(0), 1e-12));
      }
    }
  }
  HandCalibration calibration;
  ASSERT_TRUE(ParseHandCalibrationYaml(yaml, GetParam(), &calibration));
  JointAngles raw{};
  for (std::size_t i = 0; i < raw.size(); ++i)
    raw[i] = i % 2 ? -.2 : .2;
  const auto processed = model->CalibrateAngles(raw, calibration.offsets);
  for (std::size_t i = 0; i < raw.size(); ++i) {
    const auto cs = i % 10;
    const double sign = cs == 3 || cs == 6 || cs == 9 ? -1 : 1;
    EXPECT_NEAR(processed[i], WrapToPi(sign * raw[i] + calibration.offsets[i / 10][cs]), 1e-12);
  }
}

TEST_P(V2Kinematics, ThumbPositionUsesLocalAxisUnderRigidTransforms) {
  std::string urdf, yaml;
  ASSERT_TRUE(LoadV2PoseInputs(TEST_RESOURCE_ROOT, GetParam(), urdf, yaml));
  const auto hand = SideName(GetParam());
  const bool left = GetParam() == HandSide::kLeft;
  for (bool transformed : {false, true}) {
    auto mounted_urdf = urdf;
    if (transformed)
      mounted_urdf.insert(mounted_urdf.rfind("</robot>"),
                          "<link name='test_world'/><joint name='test_mount' type='fixed'>"
                          "<parent link='test_world'/><child link='" +
                              std::string(hand) +
                              "_glove_wrist_link'/><origin xyz='0.13 -0.07 0.09' rpy='-0.2 0.4 0.7'/></joint>");
    std::unique_ptr<HandModel> model;
    ASSERT_TRUE(HandModel::Create(mounted_urdf, GetParam(), &model));
    const auto& reference = model->ThumbPositionPlacement();
    for (double direction : {-1.0, 1.0}) {
      for (double progress : {-0.5, 0.0, 0.25, 0.5, 1.0, 1.5}) {
        for (double other : {-.3, .2}) {
          const double coordinate = .02 + progress * direction * .04;
          const Eigen::Vector3d local =
              left ? Eigen::Vector3d(other, coordinate, 2 * other) : Eigen::Vector3d(coordinate, other, 2 * other);
          const double position = model->ThumbPositionCoordinate(reference.act(local), reference);
          EXPECT_NEAR(position, coordinate, 1e-12);
          EXPECT_NEAR(TipContactPositionCoefficient(position, .02, .02 + direction * .04),
                      std::clamp(progress, 0.0, 1.0), 1e-12);
        }
      }
    }
  }
}

TEST_P(V2Kinematics, WristLandmarkUsesUrdfRatherThanSavedPalm) {
  std::string urdf, yaml;
  ASSERT_TRUE(LoadV2PoseInputs(TEST_RESOURCE_ROOT, GetParam(), urdf, yaml));
  auto doc = YAML::Load(yaml);
  doc[SideName(GetParam())]["palm_open_point"] = YAML::Load("[9, 8, 7]");
  DetectorOptions options;
  options.side = GetParam();
  options.urdf_xml = urdf;
  options.calibration_yaml = YAML::Dump(doc);
  options.z_scale = 2;
  Result error;
  auto detector = PoseDetector::Create(options, &error);
  ASSERT_NE(detector, nullptr) << error.message;
  EncoderValidity valid{};
  valid.fill(true);
  JointAngles raw{};
  for (int frame = 0; frame < 2; ++frame) {
    raw.fill(frame * .4);
    ASSERT_TRUE(detector->Update(raw, valid));
    HandPose pose{};
    ASSERT_TRUE(detector->GetPose(pose));
    EXPECT_NEAR(pose[0], 0, 1e-12);
    EXPECT_NEAR(pose[1], 0, 1e-12);
    EXPECT_NEAR(pose[2], 2 * (GetParam() == HandSide::kLeft ? -.040 : -.038), 1e-12);
    ASSERT_TRUE(detector->SetCalibrationYaml(options.calibration_yaml));
  }
  const auto normalized = YAML::Load(detector->GetCalibrationYaml());
  EXPECT_NEAR(normalized[SideName(GetParam())]["palm_open_point"][2].as<double>(),
              GetParam() == HandSide::kLeft ? -.040 : -.038, 1e-12);
  doc["wrist_reference_frame"] = "unknown_frame";
  EXPECT_EQ(detector->SetCalibrationYaml(YAML::Dump(doc)).code, ResultCode::kInvalidCalibration);
  auto broken = urdf;
  for (std::size_t position = 0; (position = broken.find("mediapipe_wrist", position)) != std::string::npos;)
    broken.replace(position, std::string("mediapipe_wrist").size(), "missing_wrist");
  options.urdf_xml = broken;
  EXPECT_EQ(PoseDetector::Create(options, &error), nullptr);
  EXPECT_EQ(error.code, ResultCode::kModelError);
}

JointAngles Sample(double phase) {
  JointAngles result{};
  for (std::size_t i = 0; i < result.size(); ++i) {
    result[i] = .65 * std::sin(phase * (1 + .07 * (i % 10)) + .31 * i) + .2 * std::cos(1.7 * phase + .13 * i);
  }
  return result;
}

void VerifyFixedMcpOutput(const std::string& urdf, const std::string& yaml, HandSide side) {
  std::unique_ptr<HandModel> model;
  ASSERT_TRUE(HandModel::Create(urdf, side, &model));
  const std::array<Eigen::Vector3d, 4> left_mm{
      {{82.98, -40, 0}, {82.44, -10, 0}, {75.78, 10, -5.04}, {68.40, 32, -9.72}}};
  for (double scale : {1.0, 1.3}) {
    auto document = YAML::Load(yaml);
    auto hand = document[SideName(side)];
    hand.remove("fixed_mcp_output_enabled");  // Default for existing V2 files.
    hand["hand_scale"] = scale;
    DetectorOptions options;
    options.side = side;
    options.urdf_xml = urdf;
    options.z_scale = 1.2;
    options.calibration_yaml = YAML::Dump(document);
    Result error;
    auto fixed = PoseDetector::Create(options, &error);
    ASSERT_TRUE(fixed) << error.message;
    hand["fixed_mcp_output_enabled"] = false;
    options.calibration_yaml = YAML::Dump(document);
    auto dynamic = PoseDetector::Create(options, &error);
    ASSERT_TRUE(dynamic) << error.message;
    EncoderValidity valid;
    valid.fill(true);
    for (double phase : {.1, 1.2, 2.4, 3.7, 5.0}) {
      ASSERT_TRUE(fixed->Update(Sample(phase), valid));
      ASSERT_TRUE(dynamic->Update(Sample(phase), valid));
      HandPose a{}, b{};
      ASSERT_TRUE(fixed->GetPose(a));
      ASSERT_TRUE(dynamic->GetPose(b));
      for (std::size_t point = 0; point < 21; ++point) {
        if (point >= 5 && point % 4 == 1) {
          Eigen::Vector3d local = left_mm[(point - 5) / 4] / 1000.0;
          if (side == HandSide::kRight)
            local.y() = -local.y();
          Eigen::Vector3d expected = model->WristPlacement().act((scale * local).eval());
          expected.z() *= options.z_scale;
          EXPECT_LT((Eigen::Vector3d(&a[point * 3]) - expected).norm(), 1e-10);
        } else {
          for (std::size_t axis = 0; axis < 3; ++axis)
            EXPECT_DOUBLE_EQ(a[point * 3 + axis], b[point * 3 + axis]);
        }
      }
    }
    auto roundtrip = YAML::Load(fixed->GetCalibrationYaml());
    EXPECT_TRUE(roundtrip[SideName(side)]["fixed_mcp_output_enabled"].as<bool>());
    ASSERT_TRUE(fixed->SetCalibrationYaml(YAML::Dump(roundtrip)));
    roundtrip[SideName(side)]["fixed_mcp_output_enabled"] = "invalid";
    EXPECT_FALSE(fixed->SetCalibrationYaml(YAML::Dump(roundtrip)));
  }
}

TEST_P(V2Kinematics, ContactFitUpdatesOnCaptureReloadAndReset) {
  ASSERT_TRUE(resources::EnsureV2PersonalCalibration(GetParam()));
  CalibratorOptions options;
  options.side = GetParam();
  ASSERT_TRUE(LoadV2PoseInputs(TEST_RESOURCE_ROOT, GetParam(), options.urdf_xml, options.initial_calibration_yaml));
  Result error;
  auto calibrator = PoseCalibrator::Create(options, &error);
  ASSERT_TRUE(calibrator) << error.message;
  DetectorOptions detector_options;
  detector_options.side = GetParam();
  detector_options.urdf_xml = options.urdf_xml;
  detector_options.calibration_yaml = options.initial_calibration_yaml;
  auto preview = PoseDetector::Create(detector_options, &error);
  ASSERT_TRUE(preview) << error.message;

  EncoderValidity valid{};
  valid.fill(true);
  // With the thumb near its training poses, a 90-degree offset on the other
  // ten channels gives at least 63.6 degrees RMS, beyond the 60-degree cutoff.
  JointAngles probe{};
  std::fill(probe.begin() + kEncodersPerFinger, probe.end(), kPi / 2);
  auto thumb_at_probe = [&](PoseDetector& detector) {
    HandPose pose{};
    EXPECT_TRUE(detector.Update(probe, valid));
    EXPECT_TRUE(detector.GetPose(pose));
    return Eigen::Vector3d(&pose[12]);
  };
  const Eigen::Vector3d baseline = thumb_at_probe(*preview);
  const std::array<CalibrationAction, 4> actions{
      CalibrationAction::kIndexThumbTipContact, CalibrationAction::kMiddleThumbTipContact,
      CalibrationAction::kRingThumbTipContact, CalibrationAction::kLittleThumbTipContact};
  auto capture = [&](std::size_t i, double target_angle) {
    JointAngles raw{};
    raw[2] = .2 * (static_cast<double>(i) - 1.5);
    raw[(i + 1) * kEncodersPerFinger + 1] = target_angle;
    ASSERT_TRUE(calibrator->Begin(actions[i]));
    ASSERT_TRUE(calibrator->AppendSample(actions[i], raw, valid));
    ASSERT_TRUE(calibrator->Finish(actions[i]));
    std::string yaml;
    ASSERT_TRUE(calibrator->SnapshotCalibrationYaml(yaml));
    ASSERT_TRUE(preview->SetCalibrationYaml(yaml));
    HandPose pose{};
    ASSERT_TRUE(preview->Update(raw, valid));
    ASSERT_TRUE(preview->GetPose(pose));
    EXPECT_LT((Eigen::Vector3d(&pose[12]) - Eigen::Vector3d(&pose[12 * (i + 2)])).norm(), 1e-8);
  };
  for (std::size_t i = 0; i < 3; ++i) {
    capture(i, 0.);
    EXPECT_TRUE(thumb_at_probe(*preview).isApprox(baseline));
  }
  capture(3, 0.);
  const Eigen::Vector3d first = thumb_at_probe(*preview);
  EXPECT_GT((first - baseline).norm(), 1e-6);
  EXPECT_LE((first - baseline).norm(), .020000001);
  capture(0, -.55);
  const Eigen::Vector3d updated = thumb_at_probe(*preview);
  EXPECT_GT((updated - first).norm(), 1e-6);
  ASSERT_TRUE(calibrator->ExportCalibration(detector_options.calibration_yaml));
  auto reloaded = PoseDetector::Create(detector_options, &error);
  ASSERT_TRUE(reloaded) << error.message;
  EXPECT_TRUE(thumb_at_probe(*reloaded).isApprox(updated));
  EXPECT_FALSE(preview->SetCalibrationYaml("invalid"));
  EXPECT_TRUE(thumb_at_probe(*preview).isApprox(updated));
  ASSERT_TRUE(preview->SetCalibrationYaml(options.initial_calibration_yaml));
  EXPECT_TRUE(thumb_at_probe(*preview).isApprox(baseline));
}

TEST_P(V2Kinematics, LegacyClosureAndThresholdsCannotOverrideCore) {
  PoseSessionOptions web;
  ASSERT_NO_FATAL_FAILURE(BuildContactSession(web));
  auto doc = YAML::Load(web.initial_calibration_yaml);
  auto settings = doc[SideName(web.side)]["fit_results"]["symmetric_contacts"];
  DetectorOptions options;
  options.side = web.side;
  options.urdf_xml = web.urdf_xml;
  options.calibration_yaml = YAML::Dump(doc);
  Result error;
  auto detector = PoseDetector::Create(options, &error);
  ASSERT_NE(detector, nullptr) << error.message;
  settings["closure_enabled"] = true;
  settings["full_angle_deg"] = 0;
  settings["cutoff_angle_deg"] = 1;
  settings["closure_full_angle_deg"] = 10;
  settings["closure_cutoff_angle_deg"] = 20;
  auto legacy = PoseDetector::Create({web.side, web.urdf_xml, YAML::Dump(doc)}, &error);
  ASSERT_NE(legacy, nullptr) << error.message;
  EncoderValidity valid{};
  valid.fill(true);
  for (double degrees : {1., 2., 3., 10., 30., 45., 60.}) {
    JointAngles angles{};
    angles.fill(degrees * kPi / 180.);
    HandPose reference{}, actual{};
    ASSERT_TRUE(detector->Update(angles, valid));
    ASSERT_TRUE(legacy->Update(angles, valid));
    ASSERT_TRUE(detector->GetPose(reference));
    ASSERT_TRUE(legacy->GetPose(actual));
    EXPECT_EQ(reference, actual) << degrees;
    if (degrees == 1.) {
      const auto gap = (Eigen::Vector3d(&actual[12]) - Eigen::Vector3d(&actual[24])).norm();
      EXPECT_GT(gap, 1e-6);
    }
  }
  settings["full_angle_deg"] = "invalid";
  settings["closure_cutoff_angle_deg"] = -1;
  web.initial_calibration_yaml = YAML::Dump(doc);
  auto session = PoseSession::Create([] { return nullptr; }, web, &error);
  ASSERT_NE(session, nullptr) << error.message;
  EXPECT_FALSE(session->HandleAction("set_contact_closure", {}, true));
  ASSERT_TRUE(session->HandleAction("set_hand_scale", {}, std::nullopt, 1.1));
  ASSERT_TRUE(session->Exit());
  const auto saved = YAML::LoadFile(web.output_path)[SideName(web.side)]["fit_results"]["symmetric_contacts"];
  EXPECT_FALSE(saved["closure_enabled"]);
  for (const auto* key : {"full_angle_deg", "cutoff_angle_deg", "closure_full_angle_deg", "closure_cutoff_angle_deg"})
    EXPECT_FALSE(saved[key]);
  for (const auto* finger : {"index", "middle", "ring", "little"})
    EXPECT_EQ(YAML::Dump(saved[finger]), YAML::Dump(settings[finger]));
}

TEST_P(V2Kinematics, InitialTemplateNeedsOnlyFourContacts) {
  const auto side = GetParam();
  const auto seeded = resources::EnsureV2PersonalCalibration(side);
  ASSERT_TRUE(seeded) << seeded.message;
  CalibratorOptions options;
  options.side = side;
  ASSERT_TRUE(LoadV2PoseInputs(TEST_RESOURCE_ROOT, side, options.urdf_xml, options.initial_calibration_yaml));
  Result error;
  auto calibrator = PoseCalibrator::Create(options, &error);
  ASSERT_NE(calibrator, nullptr) << error.message;
  EXPECT_FALSE(calibrator->IsComplete());
  EncoderValidity valid{};
  valid.fill(true);
  JointAngles angles{};
  for (auto action : {CalibrationAction::kMiddleThumbTipContact, CalibrationAction::kRingThumbTipContact,
                      CalibrationAction::kLittleThumbTipContact, CalibrationAction::kIndexThumbTipContact}) {
    angles[0] += 0.1;
    ASSERT_TRUE(calibrator->Begin(action));
    ASSERT_TRUE(calibrator->AppendSample(action, angles, valid));
    ASSERT_TRUE(calibrator->Finish(action));
  }
  std::string exported;
  ASSERT_TRUE(calibrator->ExportCalibration(exported));
  const auto baseline = YAML::Load(exported)[SideName(side)]["fit_results"]["symmetric_contacts"];
  EXPECT_FALSE(baseline["closure_enabled"]);
  for (const auto* key : {"full_angle_deg", "cutoff_angle_deg", "closure_full_angle_deg", "closure_cutoff_angle_deg"})
    EXPECT_FALSE(baseline[key]);
  const auto path = V2CalibrationPath(side);
  std::ofstream(path) << exported;
  ASSERT_TRUE(resources::EnsureV2PersonalCalibration(side));
  std::ifstream file(path);
  EXPECT_EQ(std::string(std::istreambuf_iterator<char>(file), {}), exported);
}

TEST_P(V2Kinematics, SyntheticCalibrationExportAndReload) {
  std::string urdf, yaml;
  ASSERT_TRUE(LoadV2PoseInputs(TEST_RESOURCE_ROOT, GetParam(), urdf, yaml));
  auto initial = YAML::Load(yaml);
  const auto hand = SideName(GetParam());
  // Algorithm regression checks below inspect the dynamic kinematic anchors.
  // The output-only template is tested independently with the same fits.
  initial[hand]["fixed_mcp_output_enabled"] = false;
  yaml = YAML::Dump(initial);
  const bool left = GetParam() == HandSide::kLeft;
  const char* index_key = left ? "index_thumb_contact_thumb_tip_wrist_y" : "index_thumb_contact_thumb_tip_wrist_x";
  const char* target_key = left ? "thumb_contact_thumb_tip_wrist_y" : "thumb_contact_thumb_tip_wrist_x";
  const auto defaults = YAML::Clone(initial[hand]["offsets"]);
  CalibratorOptions options;
  options.side = GetParam();
  options.urdf_xml = urdf;
  options.initial_calibration_yaml = yaml;
  Result error;
  auto calibrator = PoseCalibrator::Create(options, &error);
  ASSERT_NE(calibrator, nullptr) << error.message;
  EncoderValidity valid{};
  valid.fill(true);
  JointAngles straight{};
  straight.fill(.2);
  ASSERT_TRUE(calibrator->AlignMcpYawOffsets(straight, valid));
  std::string snapshot;
  ASSERT_TRUE(calibrator->SnapshotCalibrationYaml(snapshot));
  auto doc = YAML::Load(snapshot);
  for (std::size_t finger = 0; finger < 5; ++finger) {
    for (std::size_t cs = 0; cs < 10; ++cs)
      EXPECT_DOUBLE_EQ(doc[hand]["offsets"][finger][cs].as<double>(), defaults[finger][cs].as<double>());
    if (finger) {
      EXPECT_NEAR(doc[hand]["pose_offsets"][finger][0].as<double>(),
                  -.2 * 180.0 / kPi - defaults[finger][0].as<double>(), 1e-10);
    }
  }
  EXPECT_FALSE(calibrator->ExportCalibration(snapshot));
  auto record = [&](CalibrationAction action, double phase, int count) {
    EXPECT_TRUE(calibrator->Begin(action));
    for (int frame = 0; frame < count; ++frame) {
      EXPECT_TRUE(calibrator->AppendSample(action, Sample(phase + frame * .11), valid));
    }
    return calibrator->Finish(action);
  };
  ASSERT_TRUE(record(CalibrationAction::kFourFingersFistPose, 1.3, 1));
  ASSERT_TRUE(record(CalibrationAction::kThumbFistPose, 2.1, 1));
  const auto swing = record(CalibrationAction::kStraightSideSwing, .1, 50);
  ASSERT_TRUE(swing) << swing.message;
  const auto flex = record(CalibrationAction::kFistMcpFlex, .8, 50);
  ASSERT_TRUE(flex) << flex.message;
  const auto thumb = record(CalibrationAction::kThumbMcpMotion, 1.2, 50);
  ASSERT_TRUE(thumb) << thumb.message;
  const auto lengths = calibrator->FitFingerLengths();
  ASSERT_TRUE(lengths) << lengths.message;
  for (const auto action : {CalibrationAction::kPalmOpenPoint, CalibrationAction::kIndexThumbTipContact,
                            CalibrationAction::kMiddleThumbTipContact, CalibrationAction::kRingThumbTipContact,
                            CalibrationAction::kLittleThumbTipContact}) {
    const auto fit = record(action, 2.7 + .17 * static_cast<int>(action), 1);
    ASSERT_TRUE(fit) << fit.message;
  }
  ASSERT_TRUE(calibrator->IsComplete());
  std::string exported;
  ASSERT_TRUE(calibrator->ExportCalibration(exported));
  doc = YAML::Load(exported);
  ExpectHumanReferenceLengths(doc, GetParam());
  VerifyFixedMcpOutput(urdf, exported, GetParam());
  for (const char* malformed : {"{thumb_share: invalid}", "{thumb_share: 1.1}", "{index: [0]}", "[]"}) {
    auto invalid = YAML::Clone(doc);
    invalid[hand]["fit_results"]["symmetric_contacts"] = YAML::Load(malformed);
    HandCalibration parsed;
    EXPECT_FALSE(ParseHandCalibration(invalid, GetParam(), &parsed)) << malformed;
  }
  {
    auto saved_options = options;
    saved_options.initial_calibration_yaml = exported;
    auto reload = PoseCalibrator::Create(saved_options, &error);
    ASSERT_TRUE(reload) << error.message;
    ASSERT_TRUE(reload->IsComplete());
    ASSERT_TRUE(reload->AlignMcpYawOffsets(straight, valid));
    EXPECT_FALSE(reload->IsComplete());
    EXPECT_FALSE(reload->ExportCalibration(snapshot));
  }
  // Replay new contact records with and without equal-length correction and scale.
  for (bool equal : {false, true}) {
    for (double scale : {1.0, 1.3}) {
      auto contact_doc = YAML::Clone(doc);
      contact_doc[hand]["hand_scale"] = scale;
      contact_doc[hand]["fit_results"]["equal_length_finger_antidistortion_enabled"] = equal;
      auto baseline_doc = YAML::Clone(contact_doc);
      baseline_doc[hand]["fit_results"].remove("tip_algorithm");
      baseline_doc[hand]["fit_results"].remove("symmetric_contacts");
      baseline_doc[hand]["fit_results"]["equal_length_finger_antidistortion_enabled"] = false;
      DetectorOptions o;
      o.side = GetParam();
      o.urdf_xml = urdf;
      o.calibration_yaml = YAML::Dump(contact_doc);
      auto corrected = PoseDetector::Create(o, &error);
      ASSERT_TRUE(corrected) << error.message;
      auto unwarped_doc = YAML::Clone(contact_doc);
      unwarped_doc[hand]["fit_results"]["equal_length_finger_antidistortion_enabled"] = false;
      o.calibration_yaml = YAML::Dump(unwarped_doc);
      auto unwarped = PoseDetector::Create(o, &error);
      ASSERT_TRUE(unwarped) << error.message;
      o.calibration_yaml = YAML::Dump(baseline_doc);
      auto baseline = PoseDetector::Create(o, &error);
      ASSERT_TRUE(baseline);
      std::size_t finger = 1;
      for (auto action : {CalibrationAction::kIndexThumbTipContact, CalibrationAction::kMiddleThumbTipContact,
                          CalibrationAction::kRingThumbTipContact, CalibrationAction::kLittleThumbTipContact}) {
        auto raw = Sample(2.7 + .17 * static_cast<int>(action));
        ASSERT_TRUE(corrected->Update(raw, valid));
        ASSERT_TRUE(baseline->Update(raw, valid));
        ASSERT_TRUE(unwarped->Update(raw, valid));
        HandPose a{}, b{}, before_equal{};
        ASSERT_TRUE(corrected->GetPose(a));
        ASSERT_TRUE(baseline->GetPose(b));
        ASSERT_TRUE(unwarped->GetPose(before_equal));
        const Eigen::Vector3d midpoint = .5 * (Eigen::Vector3d(&b[12]) + Eigen::Vector3d(&b[12 * (finger + 1)]));
        EXPECT_LT((Eigen::Vector3d(&a[12]) - midpoint).norm(), 1e-8);
        EXPECT_LT((Eigen::Vector3d(&before_equal[12 * (finger + 1)]) - midpoint).norm(), 1e-8);
        // Equal-length correction must leave both contact reconstruction's
        // internal joints and the thumb/middle tips unchanged. Only the three
        // other fingertips may move after contact has been resolved.
        for (std::size_t point = 0; point < 21; ++point) {
          const double delta = (Eigen::Vector3d(&a[3 * point]) - Eigen::Vector3d(&before_equal[3 * point])).norm();
          if (!equal || (point != 8 && point != 16 && point != 20)) {
            EXPECT_LT(delta, 1e-10);
          }
        }
        for (std::size_t f = 0; f < 5; ++f)
          EXPECT_TRUE(Eigen::Vector3d(&a[3 + f * 12]).isApprox(Eigen::Vector3d(&b[3 + f * 12]), 1e-10));
        for (double value : a)
          EXPECT_TRUE(std::isfinite(value));
        if (const char* root = std::getenv("EC_GLOVE_TEST_ARTIFACT_DIR"); root && equal && scale == 1.0) {
          std::filesystem::create_directories(root);
          std::ofstream frame(std::filesystem::path(root) /
                              (std::string(hand) + "_symmetric_" + std::to_string(finger) + ".json"));
          frame << nlohmann::json({{"angles", corrected->GetCalibratedAngles()}, {"pose", a}, {"baseline", b}}).dump();
        }
        ++finger;
      }
      o.calibration_yaml = corrected->GetCalibrationYaml();
      ASSERT_TRUE(PoseDetector::Create(o, &error)) << error.message;
    }
  }
  const auto symmetric_document = YAML::Clone(doc);
  // Construct the previous backbone-format calibration to retain legacy regression coverage.
  {
    HandCalibration parsed;
    ASSERT_TRUE(ParseHandCalibration(doc, GetParam(), &parsed));
    std::unique_ptr<HandModel> model;
    ASSERT_TRUE(HandModel::Create(urdf, GetParam(), &model));
    auto results = doc[hand]["fit_results"];
    results.remove("symmetric_contacts");
    results["tip_algorithm"] = kBackboneTipAlgorithm;
    std::array<Eigen::Vector3d, 3> displacement;
    std::size_t finger = 1;
    for (auto action : {CalibrationAction::kIndexThumbTipContact, CalibrationAction::kMiddleThumbTipContact,
                        CalibrationAction::kRingThumbTipContact, CalibrationAction::kLittleThumbTipContact}) {
      ASSERT_TRUE(model->UpdateKinematics(
          model->CalibrateAngles(Sample(2.7 + .17 * static_cast<int>(action)), parsed.offsets)));
      Eigen::Vector3d thumb = model->BonePlacement(0, 2).act(parsed.fits[0].tip_local);
      const Eigen::Vector3d tip = model->BonePlacement(finger, 2).act(parsed.fits[finger].tip_local);
      const auto vector = [](const Eigen::Vector3d& v) {
        YAML::Node row(YAML::NodeType::Sequence);
        for (int i = 0; i < 3; ++i)
          row.push_back(v[i]);
        return row;
      };
      if (finger == 1) {
        YAML::Node rows(YAML::NodeType::Sequence);
        for (std::size_t bone = 0; bone < 3; ++bone) {
          displacement[bone] =
              model->BonePlacement(0, bone).rotation().transpose() * ((tip - thumb) * ((bone + 1) / 3.0));
          rows.push_back(vector(displacement[bone]));
        }
        results["thumb"][kBackboneDisplacements] = rows;
        results["thumb"][index_key] = model->ThumbPositionCoordinate(tip, model->ThumbPositionPlacement());
      } else {
        thumb += model->BonePlacement(0, 2).rotation() * displacement[2];
        auto fit = results[kFingerNames[finger]];
        fit["thumb_contact_error_wrist"] = vector(thumb - tip);
        const Eigen::Vector3d axis = model->BoneAxis(finger, 2).direction.normalized();
        fit["thumb_contact_short_back_x_axis_wrist"] = vector(axis);
        fit["thumb_contact_wrist_y_angle_rad"] =
            std::acos(std::clamp(axis.dot(model->WristPlacement().rotation().col(1)), -1.0, 1.0));
        fit[target_key] = model->ThumbPositionCoordinate(thumb, model->ThumbPositionPlacement());
      }
      ++finger;
    }
    exported = YAML::Dump(doc);
  }

  EXPECT_EQ(doc["glove_type"].as<std::string>(), "v2");
  EXPECT_EQ(doc["angle_units"].as<std::string>(), "degrees");
  EXPECT_EQ(doc["wrist_reference_frame"].as<std::string>(), "mediapipe_wrist");
  EXPECT_EQ(doc["thumb_position_reference_frame"].as<std::string>(), std::string(hand) + "_glove_wrist_link");
  if (left) {
    EXPECT_EQ(doc["thumb_position_reference_axis"].as<std::string>(), "y");
    EXPECT_FALSE(doc[hand]["fit_results"]["thumb"]["index_thumb_contact_thumb_tip_wrist_x"]);
    for (const char* finger : {"middle", "ring", "little"})
      EXPECT_FALSE(doc[hand]["fit_results"][finger]["thumb_contact_thumb_tip_wrist_x"]);
  }
  EXPECT_NEAR(doc[hand]["palm_open_point"][2].as<double>(), GetParam() == HandSide::kLeft ? -.040 : -.038, 1e-12);
  EXPECT_TRUE(doc[hand]["pose_offsets"].IsSequence());
  HandCalibration contact_calibration;
  ASSERT_TRUE(ParseHandCalibrationYaml(exported, GetParam(), &contact_calibration));
  std::unique_ptr<HandModel> contact_model;
  ASSERT_TRUE(HandModel::Create(urdf, GetParam(), &contact_model));
  for (const auto action : {CalibrationAction::kIndexThumbTipContact, CalibrationAction::kMiddleThumbTipContact,
                            CalibrationAction::kRingThumbTipContact, CalibrationAction::kLittleThumbTipContact}) {
    const double phase = 2.7 + .17 * static_cast<int>(action);
    ASSERT_TRUE(
        contact_model->UpdateKinematics(contact_model->CalibrateAngles(Sample(phase), contact_calibration.offsets)));
    const auto& thumb_fit = contact_calibration.fits[0];
    ASSERT_TRUE(thumb_fit.backbone_displacements);
    const Eigen::Vector3d thumb_tip =
        contact_model->BonePlacement(0, 2).act((thumb_fit.tip_local + (*thumb_fit.backbone_displacements)[2]).eval());
    // The shipped glove-wrist frames coincide with the URDF root, so this
    // independent expectation selects left Y and right X directly.
    const double expected_position = left ? thumb_tip.y() : thumb_tip.x();
    if (action == CalibrationAction::kIndexThumbTipContact) {
      EXPECT_TRUE(thumb_tip.isApprox(contact_model->BonePlacement(1, 2).act(contact_calibration.fits[1].tip_local)));
      const Eigen::Vector3d contact_shift = thumb_tip - contact_model->BonePlacement(0, 2).act(thumb_fit.tip_local);
      for (std::size_t bone = 0; bone < 3; ++bone) {
        const Eigen::Vector3d shift =
            contact_model->BonePlacement(0, bone).rotation() * (*thumb_fit.backbone_displacements)[bone];
        EXPECT_TRUE(shift.isApprox(contact_shift * ((bone + 1) / 3.0), 1e-9));
      }
      EXPECT_NEAR(contact_calibration.fits[0].index_contact_thumb_position, expected_position, 1e-12);
    } else {
      const std::size_t finger = action == CalibrationAction::kMiddleThumbTipContact ? 2
                                 : action == CalibrationAction::kRingThumbTipContact ? 3
                                                                                     : 4;
      EXPECT_NEAR(contact_calibration.fits[finger].target_contact_thumb_position, expected_position, 1e-12);
      const double expected_angle = std::acos(std::clamp(contact_model->BoneAxis(finger, 2).direction.normalized().dot(
                                                             contact_model->WristPlacement().rotation().col(1)),
                                                         -1.0, 1.0));
      EXPECT_NEAR(contact_calibration.fits[finger].thumb_contact_angle, expected_angle, 1e-12);
    }
  }
  for (std::size_t i = 0; i < kFingerCount; ++i) {
    Eigen::Vector3d fixed;
    ASSERT_TRUE(ReadVec3(initial["fixed_tip_defaults"][i == 0 ? "thumb" : "index"], &fixed));
    EXPECT_TRUE(fixed.isApprox(contact_calibration.fits[i].tip_local));
  }
  // Fixed displacement also supports contact at zero yaw.
  ASSERT_TRUE(calibrator->Begin(CalibrationAction::kIndexThumbTipContact));
  JointAngles zero_yaw{};
  zero_yaw[0] = -contact_calibration.offsets[0][0];
  ASSERT_TRUE(calibrator->AppendSample(CalibrationAction::kIndexThumbTipContact, zero_yaw, valid));
  ASSERT_TRUE(calibrator->Finish(CalibrationAction::kIndexThumbTipContact));
  ASSERT_TRUE(calibrator->SnapshotCalibrationYaml(snapshot));
  HandCalibration zero_capture;
  ASSERT_TRUE(ParseHandCalibrationYaml(snapshot, GetParam(), &zero_capture));
  EXPECT_TRUE(calibrator->IsComplete());
  const auto recaptured = YAML::Load(snapshot)[hand]["fit_results"]["symmetric_contacts"];
  const auto original = symmetric_document[hand]["fit_results"]["symmetric_contacts"];
  EXPECT_NE(YAML::Dump(recaptured["index"]), YAML::Dump(original["index"]));
  for (const char* name : {"middle", "ring", "little"})
    EXPECT_EQ(YAML::Dump(recaptured[name]), YAML::Dump(original[name]));
  ASSERT_TRUE(calibrator->FitFingerLengths());
  ASSERT_TRUE(calibrator->SnapshotCalibrationYaml(snapshot));
  EXPECT_FALSE(YAML::Load(snapshot)[hand]["fit_results"]["thumb"][kBackboneDisplacements]);
  DetectorOptions detector_options;
  detector_options.side = GetParam();
  detector_options.urdf_xml = urdf;
  detector_options.calibration_yaml = exported;
  auto detector = PoseDetector::Create(detector_options, &error);
  ASSERT_NE(detector, nullptr) << error.message;
  {
    const auto raw = Sample(1.3);
    HandPose original{}, scaled{}, reset{};
    ASSERT_TRUE(detector->Update(raw, valid));
    ASSERT_TRUE(detector->GetPose(original));
    auto scaled_doc = YAML::Clone(doc);
    scaled_doc[hand]["hand_scale"] = 1.25;
    ASSERT_TRUE(detector->SetCalibrationYaml(YAML::Dump(scaled_doc)));
    ASSERT_TRUE(detector->Update(raw, valid));
    ASSERT_TRUE(detector->GetPose(scaled));
    EXPECT_DOUBLE_EQ(YAML::Load(detector->GetCalibrationYaml())[hand]["hand_scale"].as<double>(), 1.25);
    for (std::size_t coordinate = 0; coordinate < scaled.size(); ++coordinate) {
      const double wrist = original[coordinate % 3];
      EXPECT_NEAR(scaled[coordinate], wrist + 1.25 * (original[coordinate] - wrist), 1e-12);
    }
    scaled_doc[hand]["hand_scale"] = 0.0;
    EXPECT_FALSE(detector->SetCalibrationYaml(YAML::Dump(scaled_doc)));
    scaled_doc[hand].remove("hand_scale");
    ASSERT_TRUE(detector->SetCalibrationYaml(YAML::Dump(scaled_doc)));
    ASSERT_TRUE(detector->Update(raw, valid));
    ASSERT_TRUE(detector->GetPose(reset));
    EXPECT_EQ(reset, original);
    ASSERT_TRUE(detector->SetCalibrationYaml(exported));
  }
  {
    // Replay the actual calibration captures through the detector, before equal-length correction.
    auto replay_doc = YAML::Clone(doc);
    replay_doc[hand]["fit_results"]["equal_length_finger_antidistortion_enabled"] = false;
    ASSERT_TRUE(detector->SetCalibrationYaml(YAML::Dump(replay_doc)));
    std::size_t target = 1;
    for (const auto action : {CalibrationAction::kIndexThumbTipContact, CalibrationAction::kMiddleThumbTipContact,
                              CalibrationAction::kRingThumbTipContact, CalibrationAction::kLittleThumbTipContact}) {
      ASSERT_TRUE(detector->Update(Sample(2.7 + .17 * static_cast<int>(action)), valid));
      HandPose replay{};
      ASSERT_TRUE(detector->GetPose(replay));
      EXPECT_TRUE(Eigen::Vector3d(&replay[12]).isApprox(Eigen::Vector3d(&replay[12 * (target + 1)]), 1e-8));
      ++target;
    }
    auto baseline_doc_local = YAML::Clone(doc);
    baseline_doc_local[hand]["fit_results"]["thumb"][kBackboneDisplacements] = YAML::Load("[[0,0,0],[0,0,0],[0,0,0]]");
    auto baseline_options_local = detector_options;
    baseline_options_local.calibration_yaml = YAML::Dump(baseline_doc_local);
    auto local_baseline = PoseDetector::Create(baseline_options_local, &error);
    ASSERT_TRUE(local_baseline) << error.message;
    for (double phase : {0.2, 1.8, 3.4}) {
      const auto raw = Sample(phase);
      ASSERT_TRUE(detector->Update(raw, valid));
      ASSERT_TRUE(local_baseline->Update(raw, valid));
      ASSERT_TRUE(contact_model->UpdateKinematics(detector->GetCalibratedAngles()));
      HandPose corrected{}, uncorrected{};
      ASSERT_TRUE(detector->GetPose(corrected));
      ASSERT_TRUE(local_baseline->GetPose(uncorrected));
      for (std::size_t bone = 0; bone < 3; ++bone) {
        const auto offset = 3 * (bone + 2);
        const Eigen::Vector3d shift = Eigen::Vector3d(&corrected[offset]) - Eigen::Vector3d(&uncorrected[offset]);
        EXPECT_TRUE((contact_model->BonePlacement(0, bone).rotation().transpose() * shift)
                        .isApprox((*contact_calibration.fits[0].backbone_displacements)[bone], 1e-9));
      }
    }
    // Exercise both yaw signs and compare the emitted tip to independent FK.
    for (double yaw : {-0.6, 0.6}) {
      auto input = YAML::Clone(doc);
      input[hand]["fit_results"]["tip_algorithm"] = yaw < 0 ? "fixed_yaw_v1" : "fixed_displacement_v1";
      auto thumb_node = input[hand]["fit_results"]["thumb"];
      thumb_node.remove(kBackboneDisplacements);
      thumb_node["contact_yaw_rad"] = yaw;
      thumb_node["yaw_displacement_glove_wrist"] = YAML::Load("[0.03,-0.02,0.01]");
      ASSERT_TRUE(detector->SetCalibrationYaml(YAML::Dump(input)));
      thumb_node["yaw_displacement_glove_wrist"] = YAML::Load("[0,0,0]");
      auto baseline_options = detector_options;
      baseline_options.calibration_yaml = YAML::Dump(input);
      auto baseline = PoseDetector::Create(baseline_options, &error);
      ASSERT_TRUE(baseline) << error.message;
      for (double fraction : {-0.4, 0., 0.5, 1., 1.15, 1.3, 1.4}) {
        auto raw = Sample(1.3);
        raw[0] = fraction * yaw - contact_calibration.offsets[0][0];
        ASSERT_TRUE(detector->Update(raw, valid));
        HandPose pose{};
        ASSERT_TRUE(detector->GetPose(pose));
        ASSERT_TRUE(contact_model->UpdateKinematics(detector->GetCalibratedAngles()));
        ASSERT_TRUE(baseline->Update(raw, valid));
        HandPose uncorrected{};
        ASSERT_TRUE(baseline->GetPose(uncorrected));
        const Eigen::Vector3d delta = Eigen::Vector3d(.03, -.02, .01);
        for (int joint = 0; joint < 4; ++joint) {
          const int offset = 3 * (joint + 1);
          const Eigen::Vector3d shift = Eigen::Vector3d(&pose[offset]) - Eigen::Vector3d(&uncorrected[offset]);
          EXPECT_LT((shift - (joint / 3.0) * delta).norm(), 1e-10);
        }
        const Eigen::Vector3d expected = contact_model->BonePlacement(0, 2).act(contact_calibration.fits[0].tip_local) +
                                         Eigen::Vector3d(.03, -.02, .01);
        EXPECT_TRUE(expected.isApprox(Eigen::Vector3d(&pose[12]), 1e-9));
      }
    }
    ASSERT_TRUE(detector->SetCalibrationYaml(exported));
    // Observe all corrected landmarks at multiple poses, selecting left Y or
    // right X independently of the other position coordinates.
    auto controlled_doc = YAML::Clone(doc);
    controlled_doc[hand]["fit_results"]["equal_length_finger_antidistortion_enabled"] = false;
    controlled_doc[hand]["fit_results"]["thumb"][index_key] = -1.0;
    for (const char* finger : {"middle", "ring", "little"}) {
      auto fit = controlled_doc[hand]["fit_results"][finger];
      fit[target_key] = 1.0;
      fit["thumb_contact_error_wrist"] = YAML::Load("[0.006, 0.003, -0.009]");
    }
    auto baseline_doc = YAML::Clone(controlled_doc);
    for (const char* finger : {"middle", "ring", "little"})
      baseline_doc[hand]["fit_results"][finger]["thumb_contact_error_wrist"] = YAML::Load("[0, 0, 0]");
    auto controlled_options = detector_options;
    controlled_options.calibration_yaml = YAML::Dump(controlled_doc);
    auto compensated = PoseDetector::Create(controlled_options, &error);
    ASSERT_NE(compensated, nullptr) << error.message;
    controlled_options.calibration_yaml = YAML::Dump(baseline_doc);
    auto baseline = PoseDetector::Create(controlled_options, &error);
    ASSERT_NE(baseline, nullptr) << error.message;
    bool distinct_axes = false;
    for (double phase : {1.1, 2.3, 3.1, 4.7}) {
      ASSERT_TRUE(compensated->Update(Sample(phase), valid));
      ASSERT_TRUE(baseline->Update(Sample(phase), valid));
      HandPose with{}, without{};
      ASSERT_TRUE(compensated->GetPose(with));
      ASSERT_TRUE(baseline->GetPose(without));
      ASSERT_TRUE(contact_model->UpdateKinematics(compensated->GetCalibratedAngles()));
      const double position_scale = TipContactPositionCoefficient(without[left ? 13 : 12], -1, 1);
      const double other_scale = TipContactPositionCoefficient(without[left ? 12 : 13], -1, 1);
      distinct_axes = distinct_axes || std::abs(position_scale - other_scale) > .01;
      for (std::size_t finger : {2U, 3U, 4U}) {
        const auto& fit = contact_calibration.fits[finger];
        const double angle =
            AngleBetweenAxes(contact_model->BoneAxis(finger, 2).direction, fit.thumb_contact_short_back_x_axis);
        const double scale = position_scale * TipContactAngleCoefficient(angle, fit.thumb_contact_angle);
        for (std::size_t joint = 0; joint < 4; ++joint) {
          const auto index = (1 + finger * 4 + joint) * 3;
          const Eigen::Vector3d delta = Eigen::Vector3d(&with[index]) - Eigen::Vector3d(&without[index]);
          const Eigen::Vector3d expected = Eigen::Vector3d(.006, .003, -.009) * scale * (joint / 3.0);
          EXPECT_TRUE(delta.isApprox(expected, 1e-9)) << finger << ": joint " << joint << ", phase " << phase;
        }
      }
    }
    EXPECT_TRUE(distinct_axes);
  }
  for (bool symmetric : {false, true}) {
    // Compare full detector output to an independent wrist-local projection:
    // both V2 hands must retain XZ, ignoring lateral Y in their own wrist frame.
    // Exercise both contact algorithms, including poses with active equal-length
    // correction, to verify contact reconstruction precedes anti-distortion.
    auto baseline_doc = YAML::Clone(symmetric ? symmetric_document : doc);
    auto results = baseline_doc[hand]["fit_results"];
    results["equal_length_finger_antidistortion_enabled"] = false;
    if (!symmetric) {
      for (const char* finger : {"middle", "ring", "little"})
        results[finger]["thumb_contact_error_wrist"] = YAML::Load("[0, 0, 0]");
    }
    auto corrected_doc = YAML::Clone(baseline_doc);
    corrected_doc[hand]["fit_results"]["equal_length_finger_antidistortion_enabled"] = true;
    auto comparison_options = detector_options;
    comparison_options.calibration_yaml = YAML::Dump(baseline_doc);
    auto baseline = PoseDetector::Create(comparison_options, &error);
    ASSERT_NE(baseline, nullptr) << error.message;
    comparison_options.calibration_yaml = YAML::Dump(corrected_doc);
    auto corrected = PoseDetector::Create(comparison_options, &error);
    ASSERT_NE(corrected, nullptr) << error.message;
    std::array<bool, kFingerCount> observed_correction{};
    std::mt19937 random(512);
    std::uniform_real_distribution<double> angle(-2.8, 2.8);
    for (int sample = 0; sample < 300; ++sample) {
      auto raw = Sample(.13 * sample);
      if (sample >= 100) {
        for (auto& value : raw)
          value = angle(random);
      }
      ASSERT_TRUE(baseline->Update(raw, valid));
      ASSERT_TRUE(corrected->Update(raw, valid));
      HandPose before{}, after{};
      ASSERT_TRUE(baseline->GetPose(before));
      ASSERT_TRUE(corrected->GetPose(after));
      ASSERT_TRUE(contact_model->UpdateKinematics(corrected->GetCalibratedAngles()));
      const auto& reference = contact_model->WristPlacement();
      const Eigen::Vector3d wrist(before.data());
      const auto length = [&before](std::size_t finger) {
        double value = 0;
        for (std::size_t joint = 0; joint < 3; ++joint) {
          const auto base = 3 * (1 + 4 * finger + joint);
          value += (Eigen::Vector3d(&before[base + 3]) - Eigen::Vector3d(&before[base])).norm();
        }
        return value;
      };
      HandPose expected = before;
      for (std::size_t finger : {1U, 3U, 4U}) {
        const auto base = 3 * (1 + 4 * finger);
        Eigen::Vector3d direction = reference.rotation().transpose() * (Eigen::Vector3d(&before[base]) - wrist);
        direction.y() = 0;
        ASSERT_GT(direction.norm(), 1e-9);
        direction = reference.rotation() * direction.normalized();
        const double increment = EqualLengthFingerAntiDistortionOffsetMeters(
            contact_model->BoneAxis(finger, 2).direction, .09231 - length(finger), direction);
        const Eigen::Vector3d delta = direction * increment;
        observed_correction[finger] = observed_correction[finger] || delta.norm() > 1e-9;
        for (std::size_t axis = 0; axis < 3; ++axis)
          expected[base + 9 + axis] += delta[axis];
      }
      for (std::size_t coordinate = 0; coordinate < expected.size(); ++coordinate)
        EXPECT_NEAR(after[coordinate], expected[coordinate], 1e-10)
            << "sample " << sample << ": coordinate " << coordinate;
    }
    for (std::size_t finger : {1U, 3U, 4U})
      EXPECT_TRUE(observed_correction[finger]) << "no active correction for finger " << finger;
  }
  ASSERT_TRUE(detector->Update(Sample(3.1), valid));
  HandPose pose{};
  ASSERT_TRUE(detector->GetPose(pose));
  EXPECT_NEAR(pose[0], 0, 1e-12);
  EXPECT_NEAR(pose[1], 0, 1e-12);
  EXPECT_NEAR(pose[2], GetParam() == HandSide::kLeft ? -.040 : -.038, 1e-12);
  for (const auto value : pose)
    EXPECT_TRUE(std::isfinite(value));
  bool nonzero = false;
  for (const auto value : pose)
    nonzero = nonzero || std::abs(value) > 1e-6;
  EXPECT_TRUE(nonzero);
  // Every finger must reconstruct all three non-degenerate segments, rather
  // than passing solely because the wrist or one finger is nonzero.
  for (std::size_t finger = 0; finger < kFingerCount; ++finger) {
    for (std::size_t segment = 0; segment < 3; ++segment) {
      const auto point = 1 + finger * 4 + segment;
      double squared = 0;
      for (std::size_t axis = 0; axis < 3; ++axis) {
        const double delta = pose[(point + 1) * 3 + axis] - pose[point * 3 + axis];
        squared += delta * delta;
      }
      EXPECT_GT(squared, 1e-10) << "finger " << finger << " segment " << segment;
    }
  }
  // Optional standalone evidence for the browser smoke check. Normal tests
  // leave no artifacts and never publish simulated calibration to a device.
  if (const char* artifact_root = std::getenv("EC_GLOVE_TEST_ARTIFACT_DIR")) {
    const std::filesystem::path root(artifact_root);
    std::filesystem::create_directories(root / "calibration/v2");
    std::ofstream frame(root / (std::string(hand) + "_v2_pose.json"));
    frame << nlohmann::json({{"angles", detector->GetCalibratedAngles()}, {"pose", pose}}).dump();
    std::ofstream saved(root / "calibration/v2" / (std::string(hand) + ".yaml"));
    saved << exported;
  }
  const auto public_roundtrip = YAML::Load(detector->GetCalibrationYaml());
  EXPECT_EQ(public_roundtrip["glove_type"].as<std::string>(), "v2");
  EXPECT_EQ(public_roundtrip["wrist_reference_frame"].as<std::string>(), "mediapipe_wrist");
  EXPECT_EQ(public_roundtrip["thumb_position_reference_frame"].as<std::string>(),
            std::string(hand) + "_glove_wrist_link");
  if (left) {
    EXPECT_EQ(public_roundtrip["thumb_position_reference_axis"].as<std::string>(), "y");
  }
  HandCalibration roundtrip_calibration;
  ASSERT_TRUE(ParseHandCalibration(public_roundtrip, GetParam(), &roundtrip_calibration));
  EXPECT_DOUBLE_EQ(roundtrip_calibration.fits[0].index_contact_thumb_position,
                   contact_calibration.fits[0].index_contact_thumb_position);
  for (std::size_t finger : {2U, 3U, 4U})
    EXPECT_DOUBLE_EQ(roundtrip_calibration.fits[finger].target_contact_thumb_position,
                     contact_calibration.fits[finger].target_contact_thumb_position);
  EXPECT_TRUE(public_roundtrip[hand]["pose_offsets"].IsSequence());
  // A rigid change of URDF root must move every output point rigidly, including
  // the wrist and all wrist-axis-dependent contact/antidistortion corrections.
  const pinocchio::SE3 world_from_root(
      (Eigen::AngleAxisd(.7, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(.4, Eigen::Vector3d::UnitY()) *
       Eigen::AngleAxisd(-.2, Eigen::Vector3d::UnitX()))
          .toRotationMatrix(),
      Eigen::Vector3d(.13, -.07, .09));
  auto transformed_urdf = urdf;
  transformed_urdf.insert(transformed_urdf.rfind("</robot>"),
                          "<link name='test_world'/><joint name='test_mount' type='fixed'>"
                          "<parent link='test_world'/><child link='" +
                              std::string(hand) +
                              "_glove_wrist_link'/><origin xyz='0.13 -0.07 0.09' rpy='-0.2 0.4 0.7'/></joint>");
  auto transformed_doc = YAML::Clone(doc);
  for (const char* finger : kFingerNames) {
    auto fit = transformed_doc[hand]["fit_results"][finger];
    for (const char* key : {"mcp_point", "pip_point", "dip_point", "thumb_contact_error_wrist",
                            "thumb_contact_short_back_x_axis_wrist"}) {
      const auto vector = fit[key];
      if (!vector)
        continue;
      const Eigen::Vector3d value(vector[0].as<double>(), vector[1].as<double>(), vector[2].as<double>());
      const bool point = std::string(key).find("_point") != std::string::npos;
      const Eigen::Vector3d changed = point ? world_from_root.act(value) : world_from_root.rotation() * value;
      for (int axis = 0; axis < 3; ++axis)
        fit[key][axis] = changed[axis];
    }
  }
  VerifyFixedMcpOutput(transformed_urdf, YAML::Dump(transformed_doc), GetParam());
  {
    auto original_options = options;
    original_options.initial_calibration_yaml = exported;
    auto mounted_options = original_options;
    mounted_options.urdf_xml = transformed_urdf;
    mounted_options.initial_calibration_yaml = YAML::Dump(transformed_doc);
    auto original_calibrator = PoseCalibrator::Create(original_options, &error);
    ASSERT_NE(original_calibrator, nullptr) << error.message;
    auto mounted_calibrator = PoseCalibrator::Create(mounted_options, &error);
    ASSERT_NE(mounted_calibrator, nullptr) << error.message;
    for (const auto action : {CalibrationAction::kIndexThumbTipContact, CalibrationAction::kMiddleThumbTipContact,
                              CalibrationAction::kRingThumbTipContact, CalibrationAction::kLittleThumbTipContact}) {
      for (auto* candidate : {original_calibrator.get(), mounted_calibrator.get()}) {
        ASSERT_TRUE(candidate->Begin(action));
        ASSERT_TRUE(candidate->AppendSample(action, Sample(2.7 + .17 * static_cast<int>(action)), valid));
        const auto result = candidate->Finish(action);
        ASSERT_TRUE(result) << result.message;
      }
    }
    std::string original_yaml, mounted_yaml;
    ASSERT_TRUE(original_calibrator->ExportCalibration(original_yaml));
    ASSERT_TRUE(mounted_calibrator->ExportCalibration(mounted_yaml));
    const auto original_results = YAML::Load(original_yaml)[hand]["fit_results"];
    const auto mounted_results = YAML::Load(mounted_yaml)[hand]["fit_results"];
    EXPECT_EQ(YAML::Dump(original_results["symmetric_contacts"]), YAML::Dump(mounted_results["symmetric_contacts"]));
  }
  for (bool equal_length : {false, true}) {
    detector_options.equal_length_antidistortion = equal_length;
    // Explicit options take effect when the YAML does not override them.
    auto comparison_doc = YAML::Clone(doc);
    comparison_doc[hand]["fit_results"].remove("equal_length_finger_antidistortion_enabled");
    transformed_doc[hand]["fit_results"].remove("equal_length_finger_antidistortion_enabled");
    detector_options.calibration_yaml = YAML::Dump(comparison_doc);
    auto original = PoseDetector::Create(detector_options, &error);
    ASSERT_NE(original, nullptr) << error.message;
    auto transformed_options = detector_options;
    transformed_options.urdf_xml = transformed_urdf;
    transformed_options.calibration_yaml = YAML::Dump(transformed_doc);
    auto transformed = PoseDetector::Create(transformed_options, &error);
    ASSERT_NE(transformed, nullptr) << error.message;
    for (double phase : {1.1, 2.3, 3.1, 4.7}) {
      ASSERT_TRUE(original->Update(Sample(phase), valid));
      ASSERT_TRUE(transformed->Update(Sample(phase), valid));
      HandPose before{}, after{};
      ASSERT_TRUE(original->GetPose(before));
      ASSERT_TRUE(transformed->GetPose(after));
      for (std::size_t point = 0; point < 21; ++point) {
        const Eigen::Vector3d expected = world_from_root.act(Eigen::Vector3d(&before[point * 3]));
        EXPECT_TRUE(expected.isApprox(Eigen::Vector3d(&after[point * 3]), 1e-9)) << point << ": phase " << phase;
      }
    }
  }
  // Legacy V2 files retain their old contact convention in a detector. Starting
  // a new calibration keeps geometry and offsets but requires fresh contacts.
  auto old_tip_doc = YAML::Clone(doc);
  old_tip_doc[hand]["fit_results"].remove("tip_algorithm");
  auto old_thumb = old_tip_doc[hand]["fit_results"]["thumb"];
  old_thumb.remove(kBackboneDisplacements);
  old_thumb.remove("contact_yaw_rad");
  old_thumb.remove("yaw_displacement_glove_wrist");
  {
    // Simulate a contact-only web session with a legacy fitted document and no recorded fist samples.
    auto prior = YAML::Clone(old_tip_doc);
    prior[hand].remove("poses");
    // Personal lengths must be replaced even when no geometry fitting occurs.
    for (const char* finger : kFingerNames) {
      prior[hand]["fit_results"][finger]["long_segment_length"] = .12;
      prior[hand]["fit_results"][finger]["middle_segment_length"] = .08;
      prior[hand]["fit_results"][finger]["short_segment_length"] = .06;
    }
    PoseSessionOptions session_options;
    session_options.side = GetParam();
    session_options.glove_type = "v2";
    session_options.urdf_xml = urdf;
    session_options.initial_calibration_yaml = YAML::Dump(prior);
    const auto output = config / std::filesystem::u8path("手型 contacts.yaml");
    session_options.output_path = output.u8string();

    auto scale_options = session_options;
    const auto scale_output = config / std::filesystem::u8path("标定 scale.yaml");
    scale_options.output_path = scale_output.u8string();
    auto scale_session = PoseSession::Create([] { return nullptr; }, scale_options, &error);
    ASSERT_NE(scale_session, nullptr) << error.message;
    EXPECT_FALSE(scale_session->GetStatus().can_exit);
    ASSERT_TRUE(scale_session->HandleAction("set_hand_scale", {}, std::nullopt, .8));
    EXPECT_TRUE(scale_session->GetStatus().can_exit);
    EXPECT_FALSE(scale_session->HandleAction("set_hand_scale", {}, std::nullopt, -1.0));
    // Replacement failure must preserve the destination and clean up the temporary file.
    std::filesystem::create_directory(scale_output);
    EXPECT_FALSE(scale_session->Exit());
    EXPECT_TRUE(std::filesystem::is_directory(scale_output));
    for (const auto& entry : std::filesystem::directory_iterator(config))
      EXPECT_EQ(entry.path().filename().u8string().find(".tmp."), std::string::npos);
    std::filesystem::remove(scale_output);
    std::ofstream(scale_output) << "previous calibration";
    ASSERT_TRUE(scale_session->Exit());
    std::ifstream scale_file(scale_output);
    const auto saved_scale = YAML::Load(scale_file);
    EXPECT_DOUBLE_EQ(saved_scale[hand]["hand_scale"].as<double>(), .8);
    ExpectHumanReferenceLengths(saved_scale, GetParam());

    std::array<std::uint8_t, kEncoderCount * 14> input{}, output_pdo{};
    std::shared_ptr<Glove> glove = Glove::Create(GetParam());
    auto& device = glove->GetPdoDevice();
    ASSERT_TRUE(device.BindPdoBuffer({output_pdo.data(), output_pdo.size(), input.data(), input.size()}));
    auto session = PoseSession::Create([&glove] { return glove; }, session_options, &error);
    ASSERT_NE(session, nullptr) << error.message;
    std::string live_yaml;
    ASSERT_TRUE(session->SnapshotCalibrationYaml(live_yaml));
    ExpectHumanReferenceLengths(YAML::Load(live_yaml), GetParam());
    EXPECT_FALSE(session->GetStatus().can_exit);
    EXPECT_FALSE(session->Exit());

    const auto capture = [&](const char* finger, double phase) {
      const auto sample = Sample(phase);
      for (std::size_t i = 0; i < sample.size(); ++i) {
        const auto ticks = static_cast<std::uint16_t>(std::lround((sample[i] + kPi) * 65535.0 / (2 * kPi)));
        auto* frame = input.data() + i * 14;
        frame[0] = static_cast<std::uint8_t>(i);
        frame[1] = 0x81;
        frame[4] = 1;
        frame[5] = 8;
        frame[6] = static_cast<std::uint8_t>(ticks);
        frame[7] = static_cast<std::uint8_t>(ticks >> 8);
        frame[8] = 1;
      }
      EXPECT_TRUE(device.ReadPdoHandler());
      return session->HandleAction("fit_tip_contact", {{"finger", finger}}, std::nullopt);
    };
    ASSERT_TRUE(capture("middle", 2.0));
    ASSERT_TRUE(capture("index", 1.8));
    EXPECT_EQ(session->GetStatus().missing, (std::vector<std::string>{"contact_ring", "contact_little"}));
    ASSERT_TRUE(capture("ring", 2.2));
    EXPECT_FALSE(session->Exit());
    EXPECT_FALSE(std::filesystem::exists(output));
    ASSERT_TRUE(capture("little", 2.4));
    EXPECT_TRUE(session->GetStatus().can_exit);
    ASSERT_TRUE(capture("index", 1.9));
    EXPECT_TRUE(session->GetStatus().can_exit);
    EXPECT_TRUE(session->GetStatus().missing.empty());
    ASSERT_TRUE(session->SnapshotCalibrationYaml(live_yaml));
    const auto saved = session->Exit();
    ASSERT_TRUE(saved) << saved.message;
    std::ifstream output_file(output);
    const auto reloaded = YAML::Load(output_file);
    session_options.initial_calibration_yaml = YAML::Dump(reloaded);
    session = PoseSession::Create([&glove] { return glove; }, session_options, &error);
    ASSERT_NE(session, nullptr) << error.message;
    EXPECT_TRUE(session->GetStatus().missing.empty());
    EXPECT_FALSE(session->GetStatus().can_exit);
    ASSERT_TRUE(capture("index", 2.1));
    EXPECT_TRUE(session->GetStatus().can_exit);
    EXPECT_EQ(reloaded[hand]["fit_results"]["tip_algorithm"].as<std::string>(), "symmetric_contact_v1");
    EXPECT_FALSE(reloaded[hand]["poses"]);
    ExpectHumanReferenceLengths(reloaded, GetParam());
    EXPECT_EQ(YAML::Dump(reloaded[hand]["fit_results"]), YAML::Dump(YAML::Load(live_yaml)[hand]["fit_results"]));
    for (const char* finger : kFingerNames) {
      for (const char* key : {"mcp_long_back_axis_offset", "mcp_point", "pip_point", "dip_point",
                              "pip_in_long_back_bone", "dip_in_middle_back_bone", "tip_in_short_back_bone"})
        EXPECT_EQ(YAML::Dump(reloaded[hand]["fit_results"][finger][key]),
                  YAML::Dump(prior[hand]["fit_results"][finger][key]));
    }
    HandCalibration parsed;
    ASSERT_TRUE(ParseHandCalibration(reloaded, GetParam(), &parsed));
    for (std::size_t finger = 0; finger < kFingerCount; ++finger)
      for (std::size_t channel = 0; channel < kEncodersPerFinger; ++channel)
        EXPECT_NEAR(parsed.offsets[finger][channel], contact_calibration.offsets[finger][channel], 1e-12);
  }
  ASSERT_TRUE(detector->SetCalibrationYaml(YAML::Dump(old_tip_doc)));
  ASSERT_TRUE(detector->Update(Sample(1.4), valid));
  ASSERT_TRUE(detector->GetPose(pose));
  ASSERT_TRUE(contact_model->UpdateKinematics(detector->GetCalibratedAngles()));
  EXPECT_TRUE(contact_model->BonePlacement(0, 2)
                  .act(contact_calibration.fits[0].tip_local)
                  .isApprox(Eigen::Vector3d(&pose[12])));
  auto legacy_doc = YAML::Clone(old_tip_doc);
  legacy_doc.remove("wrist_reference_frame");
  legacy_doc.remove("thumb_position_reference_frame");
  legacy_doc.remove("thumb_position_reference_axis");
  options.initial_calibration_yaml = YAML::Dump(legacy_doc);
  auto legacy_calibrator = PoseCalibrator::Create(options, &error);
  ASSERT_NE(legacy_calibrator, nullptr) << error.message;
  ASSERT_TRUE(legacy_calibrator->SnapshotCalibrationYaml(snapshot));
  const auto migrated = YAML::Load(snapshot);
  EXPECT_TRUE(migrated[hand]["fit_results"]["thumb"]["tip_in_short_back_bone"]);
  EXPECT_FALSE(migrated[hand]["fit_results"]["thumb"][index_key]);
  EXPECT_FALSE(migrated[hand]["fit_results"]["middle"]["thumb_contact_error_wrist"]);
  EXPECT_FALSE(legacy_calibrator->IsComplete());
  detector_options.calibration_yaml = YAML::Dump(legacy_doc);
  auto legacy_detector = PoseDetector::Create(detector_options, &error);
  ASSERT_NE(legacy_detector, nullptr) << error.message;
  EXPECT_FALSE(YAML::Load(legacy_detector->GetCalibrationYaml())["wrist_reference_frame"]);
  {
    auto old_wrist_doc = YAML::Clone(old_tip_doc);
    old_wrist_doc.remove("thumb_position_reference_frame");
    old_wrist_doc.remove("thumb_position_reference_axis");
    if (left) {
      auto results = old_wrist_doc[hand]["fit_results"];
      results["thumb"]["index_thumb_contact_thumb_tip_wrist_x"] = results["thumb"][index_key].as<double>();
      results["thumb"].remove(index_key);
      for (const char* finger : {"middle", "ring", "little"}) {
        results[finger]["thumb_contact_thumb_tip_wrist_x"] = results[finger][target_key].as<double>();
        results[finger].remove(target_key);
      }
      HandCalibration old_calibration;
      ASSERT_TRUE(ParseHandCalibration(old_wrist_doc, GetParam(), &old_calibration));
      EXPECT_FALSE(old_calibration.fits[0].index_contact_recorded);
      for (std::size_t finger : {2U, 3U, 4U})
        EXPECT_FALSE(old_calibration.fits[finger].target_contact_recorded);
      EXPECT_FALSE(CalibrationDocumentComplete(old_wrist_doc, GetParam()));
      ASSERT_TRUE(detector->SetCalibrationYaml(YAML::Dump(old_wrist_doc)));
      const auto ignored = YAML::Load(detector->GetCalibrationYaml());
      EXPECT_FALSE(ignored[hand]["fit_results"]["thumb"][index_key]);
      EXPECT_FALSE(ignored[hand]["fit_results"]["thumb"]["index_thumb_contact_thumb_tip_wrist_x"]);
    }
    options.initial_calibration_yaml = YAML::Dump(old_wrist_doc);
    auto corrected_calibrator = PoseCalibrator::Create(options, &error);
    ASSERT_NE(corrected_calibrator, nullptr) << error.message;
    ASSERT_TRUE(corrected_calibrator->SnapshotCalibrationYaml(snapshot));
    const auto corrected = YAML::Load(snapshot);
    EXPECT_EQ(corrected["thumb_position_reference_frame"].as<std::string>(), std::string(hand) + "_glove_wrist_link");
    if (left) {
      EXPECT_EQ(corrected["thumb_position_reference_axis"].as<std::string>(), "y");
    }
    EXPECT_EQ(YAML::Dump(corrected[hand]["offsets"]), YAML::Dump(doc[hand]["offsets"]));
    for (std::size_t finger = 0; finger < kFingerCount; ++finger) {
      for (std::size_t channel = 0; channel < kEncodersPerFinger; ++channel)
        EXPECT_NEAR(corrected[hand]["pose_offsets"][finger][channel].as<double>(),
                    doc[hand]["pose_offsets"][finger][channel].as<double>(), 1e-12);
    }
    for (const char* finger : kFingerNames) {
      for (const char* key : {"mcp_point", "pip_point", "dip_point", "mcp_long_back_axis_offset", "long_segment_length",
                              "middle_segment_length", "short_segment_length"})
        EXPECT_EQ(YAML::Dump(corrected[hand]["fit_results"][finger][key]),
                  YAML::Dump(doc[hand]["fit_results"][finger][key]));
    }
    EXPECT_TRUE(corrected[hand]["fit_results"]["thumb"]["tip_in_short_back_bone"]);
    EXPECT_FALSE(corrected[hand]["fit_results"]["thumb"][index_key]);
    EXPECT_FALSE(corrected[hand]["fit_results"]["thumb"]["index_thumb_contact_thumb_tip_wrist_x"]);
    EXPECT_FALSE(corrected[hand]["fit_results"]["middle"]["thumb_contact_thumb_tip_wrist_x"]);
    EXPECT_FALSE(corrected_calibrator->IsComplete());
    auto wrong_frame = YAML::Clone(doc);
    wrong_frame["thumb_position_reference_frame"] = left ? "right_glove_wrist_link" : "left_glove_wrist_link";
    EXPECT_EQ(detector->SetCalibrationYaml(YAML::Dump(wrong_frame)).code, ResultCode::kInvalidCalibration);
    auto wrong_axis = YAML::Clone(doc);
    wrong_axis["thumb_position_reference_axis"] = left ? "x" : "y";
    EXPECT_EQ(detector->SetCalibrationYaml(YAML::Dump(wrong_axis)).code, ResultCode::kInvalidCalibration);
    if (left) {
      wrong_axis.remove("thumb_position_reference_axis");
      EXPECT_EQ(detector->SetCalibrationYaml(YAML::Dump(wrong_axis)).code, ResultCode::kInvalidCalibration);
    }
  }
  detector_options.urdf_xml.clear();
  EXPECT_EQ(PoseDetector::Create(detector_options, &error), nullptr);  // No silent V1 fallback.
  const auto path = V2CalibrationPath(GetParam());
  EXPECT_EQ(path, config / "calibration/v2" / (std::string(hand) + ".yaml"));
  std::filesystem::create_directories(path.parent_path());
  {
    std::ofstream file(path);
    file << exported;
  }
  std::string reloaded;
  ASSERT_TRUE(LoadV2PoseInputs(TEST_RESOURCE_ROOT, GetParam(), urdf, reloaded));
  HandCalibration parsed;
  ASSERT_TRUE(ParseHandCalibrationYaml(reloaded, GetParam(), &parsed));
  EXPECT_TRUE(parsed.fits[0].tip_recorded);
  JointAngles zero{};
  bool ready = false;
  ASSERT_TRUE(V2PreviewCalibrationInfo(reloaded, GetParam(), zero, ready));
  EXPECT_TRUE(ready);
  for (std::size_t finger = 1; finger < 5; ++finger)
    EXPECT_NEAR(zero[finger * 10], -.2, 1e-10);
}

TEST_P(V2Kinematics, RemovedModelIsRejected) {
  std::string urdf, yaml;
  EXPECT_EQ(resources::LoadPoseInputs("v2_medium", GetParam(), urdf, yaml, TEST_RESOURCE_ROOT).code,
            ResultCode::kInvalidArgument);
  ASSERT_TRUE(LoadV2PoseInputs(TEST_RESOURCE_ROOT, GetParam(), urdf, yaml));
  auto document = YAML::Load(yaml);
  document["glove_type"] = "v2_medium";
  HandCalibration parsed;
  EXPECT_EQ(ParseHandCalibration(document, GetParam(), &parsed).code, ResultCode::kInvalidCalibration);
  EXPECT_FALSE(std::filesystem::exists(std::filesystem::path(TEST_RESOURCE_ROOT) / "robot_description/v2_medium"));
}

INSTANTIATE_TEST_SUITE_P(BothHands, V2Kinematics, testing::Values(HandSide::kLeft, HandSide::kRight));
}  // namespace
}  // namespace ec_glove::web
