#include "web/viz_routes.h"

#include <gtest/gtest.h>
#include <httplib.h>

#include <atomic>
#include <cstdlib>
#include <fstream>
#include <nlohmann/json.hpp>
#include <thread>
#include <vector>

#include "temp_directory.h"
#include "web/v2_calibration.h"

namespace ec_glove::web {
namespace {

class VizRoutes : public testing::TestWithParam<HandSide> {};

TEST_P(VizRoutes, PerRequestModelsAndAngleDirections) {
  DetectorOptions options;
  options.side = GetParam();
  const std::string hand = SideName(options.side);
  auto detector = PoseDetector::Create(options, nullptr);
  ASSERT_NE(detector, nullptr);
  // Use a fixed calibration fixture: users may freely tune the shipped YAML.
  struct FixtureResources {
    std::filesystem::path root;
    ~FixtureResources() {
      std::error_code ignored;
      std::filesystem::remove_all(root, ignored);
    }
  } resources{test::CreateTemporaryDirectory()};
  const auto original = std::filesystem::path(TEST_RESOURCE_ROOT);
  std::filesystem::create_directories(resources.root / "calibration");
  std::filesystem::copy(original / "web", resources.root / "web", std::filesystem::copy_options::recursive);
  std::filesystem::copy(original / "robot_description", resources.root / "robot_description",
                        std::filesystem::copy_options::recursive);
  // Screenshot values, reordered by CS rather than the publisher's XML order.
  const std::array<double, 10> zero_pose{0, 0.238, -0.646, -0.917, 0.917, -0.917, -0.917, 1.936, -1.392, 0.102};
  JointAngles offsets{};
  for (std::size_t i = 0; i < offsets.size(); ++i)
    offsets[i] = zero_pose[i % 10];
  nlohmann::json fixture = {{"glove_type", "v2"}, {"angle_units", "degrees"}};
  auto rows = nlohmann::json::array();
  for (int finger = 0; finger < 5; ++finger) {
    auto row = nlohmann::json::array();
    for (const double angle : zero_pose)
      row.push_back(angle * 180.0 / 3.14159265358979323846);
    rows.push_back(row);
  }
  fixture["offsets"] = rows;
  {
    std::ofstream file(resources.root / "calibration/v2.yaml");
    file << fixture.dump();
  }
  httplib::Server server;
  std::atomic_bool linked{true};
  std::atomic_bool zero_frame{false};
  JointAngles raw{};
  EncoderValidity valid{};
  for (std::size_t i = 0; i < raw.size(); ++i) {
    raw[i] = (i % 2 == 0 ? 0.01 : -0.01) * static_cast<double>(i + 1);
    valid[i] = true;
  }
  RegisterVizRoutes(
      server, options.side,
      [&](JointAngles& angles, EncoderValidity& validity) {
        angles = zero_frame ? JointAngles{} : raw;
        validity = valid;
        return linked ? Result{} : Result::Error(ResultCode::kNotLinked, "offline");
      },
      *detector, resources.root / "web", true);
  const int port = server.bind_to_any_port("127.0.0.1");
  ASSERT_GT(port, 0);
  std::thread worker([&] { server.listen_after_bind(); });
  server.wait_until_ready();
  httplib::Client client("127.0.0.1", port);
  auto get = [&](const std::string& path, int status = 200) {
    const auto response = client.Get(path);
    EXPECT_TRUE(response);
    if (!response)
      return nlohmann::json{};
    EXPECT_EQ(response->status, status);
    return nlohmann::json::parse(response->body);
  };
  const auto v2 = get("/api/viz/model?glove_type=v2");
  EXPECT_EQ(v2["calibration_table_url"], "/cali/v2/calibration_steps.json");
  EXPECT_EQ(v2["side"], hand);
  EXPECT_EQ(v2["urdf_url"], "/viz/robot_description/v2/" + hand + ".urdf");
  EXPECT_EQ(v2["label"], GetParam() == HandSide::kLeft ? "V2 左手" : "V2 右手");
  EXPECT_EQ(v2["joint_names"].size(), 50);
  // YAML stores degrees; runtime radians must retain the screenshot pose.
  auto expect_angles = [](const nlohmann::json& actual, const JointAngles& target) {
    EXPECT_TRUE(actual.is_array());
    EXPECT_EQ(actual.size(), target.size());
    if (!actual.is_array() || actual.size() != target.size())
      return;
    for (std::size_t i = 0; i < target.size(); ++i) {
      EXPECT_NEAR(actual[i].get<double>(), target[i], 1e-12) << "channel " << i;
    }
  };
  expect_angles(v2["offsets_rad"], offsets);
  EXPECT_EQ(v2["joint_names"][3], "thumb4");
  EXPECT_EQ(v2["joint_names"][16], "fore7");
  EXPECT_EQ(v2["joint_names"][49], "pinky10");
  const auto v1 = get("/api/viz/model");
  EXPECT_EQ(v1["calibration_table_url"], "/api/calibration/table");
  EXPECT_EQ(v1["side"], hand);
  EXPECT_EQ(v1["joint_names"][0], hand + "_glove_thumb_mcp_yaw");
  EXPECT_FALSE(get("/api/viz/model?glove_type=invalid", 400)["ok"]);
  EXPECT_FALSE(get("/api/viz/state?glove_type=invalid", 400)["ok"]);
  const auto state = get("/api/viz/state?glove_type=v2");
  // Pin all 15 affected positions explicitly to catch one-based CS mistakes
  // and accidental reversal of finger order. Inputs cover both signs.
  JointAngles expected = raw;
  for (const std::size_t index : {3U, 6U, 9U, 13U, 16U, 19U, 23U, 26U, 29U, 33U, 36U, 39U, 43U, 46U, 49U}) {
    expected[index] = -raw[index];
  }
  for (std::size_t i = 0; i < expected.size(); ++i)
    expected[i] += offsets[i];
  expect_angles(state["angles"], expected);
  EXPECT_EQ(state["side"], hand);
  EXPECT_FALSE(state["skeleton"]);
  EXPECT_TRUE(state["pose"].is_null());
  const auto calibrated = get("/api/viz/state");
  EXPECT_EQ(calibrated["side"], hand);
  EXPECT_EQ(calibrated["angles"], calibrated["angles_calibrated"]);
  EXPECT_NE(calibrated["angles"], state["angles"]);
  EXPECT_EQ(get("/api/viz/state?glove_type=v2")["angles"], state["angles"]);
  zero_frame = true;
  expect_angles(get("/api/viz/state?glove_type=v2")["angles"], offsets);
  linked = false;
  EXPECT_FALSE(get("/api/viz/state?glove_type=v2")["ok"]);
  EXPECT_EQ(get("/api/viz/model?glove_type=v2"), v2);
  server.stop();
  worker.join();
}

TEST_P(VizRoutes, InvalidV2YamlDoesNotAffectV1) {
  struct TemporaryResources {
    std::filesystem::path root;
    ~TemporaryResources() {
      std::error_code ignored;
      std::filesystem::remove_all(root, ignored);
    }
  } resources{test::CreateTemporaryDirectory()};
  const auto original = std::filesystem::path(TEST_RESOURCE_ROOT);
  std::filesystem::create_directories(resources.root / "calibration");
  std::filesystem::copy(original / "web", resources.root / "web", std::filesystem::copy_options::recursive);
  std::filesystem::copy(original / "robot_description", resources.root / "robot_description",
                        std::filesystem::copy_options::recursive);
  DetectorOptions options;
  options.side = GetParam();
  auto detector = PoseDetector::Create(options, nullptr);
  ASSERT_NE(detector, nullptr);
  for (const std::string kind : {"missing", "syntax", "version", "units", "rows", "columns", "nonfinite"}) {
    SCOPED_TRACE(kind);
    if (kind != "missing") {
      nlohmann::json doc = {{"glove_type", "v2"}, {"angle_units", "degrees"}};
      auto rows = nlohmann::json::array();
      for (int row = 0; row < 5; ++row)
        rows.push_back(std::vector<double>(10, 0));
      doc["offsets"] = rows;
      if (kind == "version")
        doc["glove_type"] = "v1";
      if (kind == "units")
        doc["angle_units"] = "radians";
      if (kind == "rows")
        doc["offsets"] = nlohmann::json::array();
      if (kind == "columns")
        doc["offsets"][0] = std::vector<double>(9, 0);
      if (kind == "nonfinite")
        doc["offsets"][0][0] = ".nan";
      std::ofstream file(resources.root / "calibration/v2.yaml");
      file << (kind == "syntax" ? "offsets: [" : doc.dump());
    }
    httplib::Server server;
    RegisterVizRoutes(
        server, GetParam(), [](JointAngles&, EncoderValidity&) { return Result{}; }, *detector, resources.root / "web",
        true);
    const int port = server.bind_to_any_port("127.0.0.1");
    ASSERT_GT(port, 0);
    std::thread worker([&] { server.listen_after_bind(); });
    server.wait_until_ready();
    httplib::Client client("127.0.0.1", port);
    for (const std::string endpoint : {"model", "state"}) {
      const auto bad = client.Get("/api/viz/" + endpoint + "?glove_type=v2");
      EXPECT_TRUE(bad);
      if (bad) {
        EXPECT_EQ(bad->status, 500);
      }
      const auto good = client.Get("/api/viz/" + endpoint + "?glove_type=v1");
      EXPECT_TRUE(good);
      if (good) {
        EXPECT_EQ(good->status, 200);
      }
    }
    server.stop();
    worker.join();
  }
}

TEST(VizHandSelection, PerTabModelsDetectorsAndConnectedHand) {
  DetectorOptions options;
  options.side = HandSide::kLeft;
  auto left = PoseDetector::Create(options, nullptr);
  options.side = HandSide::kRight;
  auto right = PoseDetector::Create(options, nullptr);
  ASSERT_NE(left, nullptr);
  ASSERT_NE(right, nullptr);
  std::atomic<HandSide> connected_side{HandSide::kLeft};
  httplib::Server server;
  RegisterVizRoutes(
      server, HandSide::kLeft,
      [](JointAngles&, EncoderValidity&) { return Result::Error(ResultCode::kNotLinked, "unused default source"); },
      *left, std::filesystem::path(TEST_RESOURCE_ROOT) / "web", false,
      {right.get(), [&](HandSide side, JointAngles& angles, EncoderValidity& valid) {
         if (side != connected_side.load())
           return Result::Error(ResultCode::kInvalidArgument, "wrong connected hand");
         angles.fill(0.2);
         valid.fill(true);
         return Result{};
       }});
  const int port = server.bind_to_any_port("127.0.0.1");
  ASSERT_GT(port, 0);
  std::thread worker([&] { server.listen_after_bind(); });
  server.wait_until_ready();
  httplib::Client client("127.0.0.1", port);
  auto get = [&](const std::string& path, int status = 200) {
    const auto response = client.Get(path);
    EXPECT_TRUE(response);
    if (!response)
      return nlohmann::json{};
    EXPECT_EQ(response->status, status);
    return nlohmann::json::parse(response->body);
  };
  const auto left_v2 = get("/api/viz/model?glove_type=v2&side=left");
  const auto right_v2 = get("/api/viz/model?glove_type=v2&side=right");
  EXPECT_EQ(left_v2["urdf_url"], "/viz/robot_description/v2/left.urdf");
  EXPECT_EQ(right_v2["urdf_url"], "/viz/robot_description/v2/right.urdf");
  EXPECT_EQ(left_v2["offsets_rad"], right_v2["offsets_rad"]);
  EXPECT_EQ(get("/api/viz/model?side=left")["joint_names"][0], "left_glove_thumb_mcp_yaw");
  EXPECT_EQ(get("/api/viz/model?side=right")["joint_names"][0], "right_glove_thumb_mcp_yaw");
  const auto left_state = get("/api/viz/state?side=left");
  EXPECT_TRUE(left_state["ok"]);
  EXPECT_EQ(left_state["angles"], nlohmann::json(left->GetCalibratedAngles()));
  EXPECT_FALSE(get("/api/viz/state?side=right")["ok"]);
  connected_side = HandSide::kRight;
  const auto right_state = get("/api/viz/state?side=right");
  EXPECT_TRUE(right_state["ok"]);
  EXPECT_EQ(right_state["side"], "right");
  EXPECT_EQ(right_state["angles"], nlohmann::json(right->GetCalibratedAngles()));
  EXPECT_FALSE(get("/api/viz/state?glove_type=v2&side=left")["ok"]);
  EXPECT_TRUE(get("/api/viz/state?glove_type=v2&side=right")["ok"]);
  EXPECT_EQ(get("/api/viz/model?glove_type=v2&side=left"), left_v2);
  EXPECT_FALSE(get("/api/viz/model?side=invalid", 400)["ok"]);
  EXPECT_FALSE(get("/api/viz/state?side=invalid", 400)["ok"]);
  server.stop();
  worker.join();
}

TEST_P(VizRoutes, V2PosePreviewUsesProcessedAnglesWithoutDoubleCalibration) {
  DetectorOptions v1_options;
  v1_options.side = GetParam();
  auto v1 = PoseDetector::Create(v1_options, nullptr);
  ASSERT_NE(v1, nullptr);
  DetectorOptions v2_options;
  v2_options.side = GetParam();
  ASSERT_TRUE(LoadV2PoseInputs(TEST_RESOURCE_ROOT, GetParam(), v2_options.urdf_xml, v2_options.calibration_yaml));
  auto v2 = PoseDetector::Create(v2_options, nullptr);
  ASSERT_NE(v2, nullptr);
  JointAngles raw{};
  raw.fill(.2);
  EncoderValidity valid{};
  valid.fill(true);
  JointAngles zero{};
  bool ready = false;
  ASSERT_TRUE(V2PreviewCalibrationInfo(v2_options.calibration_yaml, GetParam(), zero, ready));
  std::atomic_bool emit_pose{false};
  VizHandSelection hand;
  hand.v2_zero_angles = [zero](const std::string&, HandSide) { return std::optional<JointAngles>{zero}; };
  hand.v2_pose = [&](const std::string&, HandSide side, const JointAngles& sample, const EncoderValidity& online,
                     JointAngles& processed, std::optional<HandPose>& pose) {
    EXPECT_EQ(side, GetParam());
    const auto result = v2->Update(sample, online);
    processed = v2->GetCalibratedAngles();
    if (emit_pose) {
      HandPose points{};
      points.fill(.123);
      pose = points;
    }
    return result;
  };
  httplib::Server server;
  RegisterVizRoutes(
      server, GetParam(),
      [&](JointAngles& sample, EncoderValidity& online) {
        sample = raw;
        online = valid;
        return Result{};
      },
      *v1, std::filesystem::path(TEST_RESOURCE_ROOT) / "web", true, hand);
  const int port = server.bind_to_any_port("127.0.0.1");
  ASSERT_GT(port, 0);
  std::thread worker([&] { server.listen_after_bind(); });
  server.wait_until_ready();
  httplib::Client client("127.0.0.1", port);
  const auto config_response = client.Get("/api/viz/model?glove_type=v2");
  EXPECT_TRUE(config_response);
  if (config_response) {
    const auto config = nlohmann::json::parse(config_response->body);
    EXPECT_TRUE(config["skeleton"]);
    EXPECT_EQ(config["offsets_rad"], nlohmann::json(zero));
  }
  for (const bool available : {false, true}) {
    emit_pose = available;
    const auto response = client.Get("/api/viz/state?glove_type=v2");
    EXPECT_TRUE(response);
    if (!response)
      continue;
    const auto state = nlohmann::json::parse(response->body);
    EXPECT_TRUE(state["skeleton"]);
    EXPECT_EQ(state["angles"], nlohmann::json(v2->GetCalibratedAngles()));
    EXPECT_EQ(state["pose"].is_null(), !available);
    if (available) {
      EXPECT_EQ(state["pose"].size(), 63);
      EXPECT_EQ(state["pose"][0], .123);
    }
  }
  server.stop();
  worker.join();
}

INSTANTIATE_TEST_SUITE_P(BothHands, VizRoutes, testing::Values(HandSide::kLeft, HandSide::kRight));

}  // namespace
}  // namespace ec_glove::web
