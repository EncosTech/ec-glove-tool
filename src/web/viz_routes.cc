#include "web/viz_routes.h"

#include <yaml-cpp/yaml.h>

#include <array>
#include <cmath>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <utility>

#include "ec_glove/glove_model.h"
#include "ec_glove/resources.h"
#include "web/http_common.h"
#include "web/model_names.h"
#include "web/v2_calibration.h"

namespace ec_glove::web {
namespace {

// SPI order and CS order are explicit, independent of the branched URDF tree.
// V2 adds its own radian offsets after reversing these zero-based CS channels
// on every finger, independently of the V1 calibration conventions.
constexpr std::array<std::size_t, 3> kV2NegatedCs{3, 6, 9};

nlohmann::json ModelConfig(const std::string& type, HandSide side, bool skeleton, const JointAngles& v2_offsets) {
  const bool v2 = IsV2Family(type);
  const std::string hand = SideName(side);
  nlohmann::json names = nlohmann::json::array();
  for (std::size_t finger = 0; finger < kFingerCount; ++finger) {
    for (std::size_t channel = 0; channel < kEncodersPerFinger; ++channel) {
      names.push_back(v2 ? V2JointName(finger, channel) : V1JointName(side, finger, channel));
    }
  }
  nlohmann::json config = {{"ok", true},
                           {"glove_type", type},
                           {"side", hand},
                           {"label", (v2 ? "V2 " : "V1 ") + std::string(hand == "left" ? "左手" : "右手")},
                           {"urdf_url", "/viz/robot_description/" + (v2 ? type + "/" + hand : hand) + ".urdf"},
                           {"joint_names", names},
                           {"calibration_table_url", v2 ? "/cali/v2/calibration_steps.json" : "/api/calibration/table"},
                           {"skeleton", !v2 && skeleton}};
  if (v2)
    config["offsets_rad"] = v2_offsets;
  return config;
}

std::string GloveType(const httplib::Request& request) {
  return request.has_param("glove_type") ? request.get_param_value("glove_type") : "v1";
}

bool ValidateType(const std::string& type, httplib::Response& response) {
  if (type == "v1" || IsV2Family(type))
    return true;
  SendJson(response, 400, {{"ok", false}, {"message", "unknown glove_type: " + type}});
  return false;
}

}  // namespace

void RegisterVizRoutes(httplib::Server& server, HandSide side, VizAngleSource read_angles, PoseDetector& detector,
                       const std::filesystem::path& web_root, bool show_skeleton, VizHandSelection hand_selection) {
  const std::filesystem::path robot_description = web_root.parent_path() / "robot_description";

  // Initialize version defaults once at startup, for either hand.
  // A V2 configuration error is reported only for V2;
  // the V1 encoder and pose pages can still run with their own calibration.
  JointAngles v2_offsets{};
  std::string v2_error;
  try {
    v2_offsets = LoadV2Offsets(resources::V2DefaultsPath(web_root.parent_path()));
  } catch (const std::exception& error) {
    v2_error = error.what();
  }
  const auto validate_model = [v2_error](const std::string& type, httplib::Response& response) {
    if (!ValidateType(type, response))
      return false;
    if (IsV2Family(type) && !v2_error.empty()) {
      SendJson(response, 500, {{"ok", false}, {"message", v2_error}});
      return false;
    }
    return true;
  };

  const auto read_side = [side, hand_selection](const httplib::Request& request,
                                                httplib::Response& response) -> std::optional<HandSide> {
    const std::string value = request.has_param("side") ? request.get_param_value("side") : SideName(side);
    if (value != "left" && value != "right") {
      SendJson(response, 400, {{"ok", false}, {"message", "side must be left or right"}});
      return std::nullopt;
    }
    const HandSide selected = value == "left" ? HandSide::kLeft : HandSide::kRight;
    if (!SupportsHand(GloveType(request), selected)) {
      SendJson(response, 400, {{"ok", false}, {"message", "unsupported glove type"}});
      return std::nullopt;
    }
    if (selected != side && !hand_selection.alternate_detector) {
      SendJson(response, 400, {{"ok", false}, {"message", "this page uses a fixed hand side"}});
      return std::nullopt;
    }
    return selected;
  };

  server.Get("/viz/viewer.js", [web_root](const httplib::Request&, httplib::Response& response) {
    response.set_file_content((web_root / "viz" / "viewer.js").u8string(), "text/javascript; charset=utf-8");
  });

  server.Get("/api/viz/model", [show_skeleton, v2_offsets, validate_model, read_side, hand_selection](
                                   const httplib::Request& request, httplib::Response& response) {
    const auto type = GloveType(request);
    if (!validate_model(type, response))
      return;
    const auto selected = read_side(request, response);
    if (selected) {
      auto initial = v2_offsets;
      if (IsV2Family(type) && hand_selection.v2_zero_angles) {
        const auto pose = hand_selection.v2_zero_angles(type, *selected);
        if (pose)
          initial = *pose;
      }
      auto config = ModelConfig(type, *selected, show_skeleton, initial);
      if (IsV2Family(type) && show_skeleton && hand_selection.v2_pose)
        config["skeleton"] = true;
      if (IsV2Family(type) && hand_selection.v2_initial_pose) {
        if (auto pose = hand_selection.v2_initial_pose(*selected))
          config["initial_pose"] = *pose;
      }
      SendJson(response, 200, config);
    }
  });

  // httplib serves tabs concurrently; serialize V1 detector updates and reads.
  const auto detector_mutex = std::make_shared<std::mutex>();
  server.Get("/api/viz/state",
             [side, read_angles = std::move(read_angles), &detector, show_skeleton, detector_mutex, v2_offsets,
              validate_model, read_side, hand_selection](const httplib::Request& request, httplib::Response& response) {
               const auto type = GloveType(request);
               if (!validate_model(type, response))
                 return;
               const auto selected = read_side(request, response);
               if (!selected)
                 return;
               if (hand_selection.validate_selection) {
                 const Result selected_model = hand_selection.validate_selection(type, *selected);
                 if (!selected_model) {
                   SendJson(response, 200, {{"ok", false}, {"message", selected_model.message}});
                   return;
                 }
               }
               PoseDetector& selected_detector = *selected == side ? detector : *hand_selection.alternate_detector;
               JointAngles angles{};
               EncoderValidity valid{};
               const Result read = hand_selection.read_angles ? hand_selection.read_angles(*selected, angles, valid)
                                                              : read_angles(angles, valid);
               if (!read) {
                 SendJson(response, 200, {{"ok", false}, {"message", read.message}});
                 return;
               }
               if (IsV2Family(type) && show_skeleton && hand_selection.v2_pose) {
                 JointAngles processed{};
                 std::optional<HandPose> pose;
                 const Result updated = hand_selection.v2_pose(type, *selected, angles, valid, processed, pose);
                 if (!updated) {
                   SendJson(response, 200, {{"ok", false}, {"message", updated.message}});
                   return;
                 }
                 SendJson(response, 200,
                          {{"ok", true},
                           {"glove_type", type},
                           {"side", SideName(*selected)},
                           {"valid", valid},
                           {"angles", processed},
                           {"skeleton", true},
                           {"pose", pose ? nlohmann::json(*pose) : nlohmann::json(nullptr)}});
                 return;
               }
               if (IsV2Family(type)) {
                 for (std::size_t finger = 0; finger < kFingerCount; ++finger) {
                   for (const std::size_t cs : kV2NegatedCs) {
                     angles[finger * kEncodersPerFinger + cs] *= -1.0;
                   }
                 }
                 for (std::size_t index = 0; index < kEncoderCount; ++index) {
                   angles[index] += v2_offsets[index];
                 }
                 SendJson(response, 200,
                          {{"ok", true},
                           {"side", SideName(*selected)},
                           {"glove_type", type},
                           {"valid", valid},
                           {"angles", angles},
                           {"skeleton", false},
                           {"pose", nullptr}});
                 return;
               }
               const std::lock_guard<std::mutex> lock(*detector_mutex);
               nlohmann::json pose = nullptr;
               // Update always runs: the URDF model is driven by the calibrated angles
               // even when the skeleton overlay is disabled.
               if (selected_detector.Update(angles, valid).Ok() && show_skeleton) {
                 HandPose landmarks{};
                 if (selected_detector.GetPose(landmarks).Ok()) {
                   pose = landmarks;
                 }
               }
               SendJson(response, 200,
                        {{"ok", true},
                         {"side", SideName(*selected)},
                         {"valid", valid},
                         {"angles_calibrated", selected_detector.GetCalibratedAngles()},
                         {"angles", selected_detector.GetCalibratedAngles()},
                         {"glove_type", type},
                         {"skeleton", show_skeleton},
                         {"pose", pose}});
             });

  // httplib's mount handler rejects ".." path segments, so these cannot escape.
  if (!server.set_mount_point("/viz/robot_description", robot_description.u8string()) ||
      !server.set_mount_point("/vendor", (web_root / "vendor").u8string())) {
    // Fail loudly at startup: the viewer cannot work without its static assets.
    throw std::runtime_error("could not mount viewer static directories under " + web_root.u8string());
  }
}

}  // namespace ec_glove::web
