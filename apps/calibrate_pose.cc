// MediaPipe calibration UI. Device discovery shares the encoder bus lifecycle;
// V1 and V2 use their own model, offset conventions and per-hand pose sessions.
#include <httplib.h>

#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <thread>

#include "cli_args.h"
#include "ec_glove/glove_model.h"
#include "ec_glove/pose_detector.h"
#include "ec_glove/resources.h"
#include "web/discovery_routes.h"
#include "web/encoder_session.h"
#include "web/http_common.h"
#include "web/pose_session.h"
#include "web/v2_calibration.h"
#include "web/viz_routes.h"

namespace ec_glove::app {
namespace {
std::atomic_bool g_stop_requested{false};
extern "C" void RequestPoseServerStop(int) {
  g_stop_requested = true;
}
void PrintUsage() {
  std::fprintf(stderr,
               "usage: ec-glove-tool calibrate-pose [ethernet-interface] [--slave N] [--side left|right] "
               "[--port PORT] [--output FILE] [--debug-tip-distance]\n"
               "  --slave    optional initial slave position (1-based)\n"
               "  --side     initial hand selection (default: left; change in page)\n"
               "  --port     HTTP listen port (default: 8138; all IPv4 interfaces)\n"
               "  --output   YAML destination (default: config/calibration/[v2/]<side>.yaml)\n"
               "  --debug-tip-distance  show live thumb-to-fingertip distances in mm on the page\n"
               "  Select interface, slave, hand side and V1/V2 in the page.\n");
}
}  // namespace

int RunCalibratePose(Args args) {
  if (args.TakeFlag("--help")) {
    PrintUsage();
    return 0;
  }
  const auto slave_text = args.Take("--slave");
  const auto side_text = args.Take("--side").value_or("left");
  const auto port_text = args.Take("--port").value_or("8138");
  const auto output = args.Take("--output").value_or("");
  const bool debug_tip_distance = args.TakeFlag("--debug-tip-distance");
  const auto interface = args.TakePositional();
  const auto slave_id = slave_text ? ParseSlaveId(*slave_text) : std::optional<std::uint16_t>{0};
  const auto port = ParsePort(port_text);
  if (!args.Empty() || !slave_id || !port || (side_text != "left" && side_text != "right")) {
    PrintUsage();
    return 1;
  }
  const auto initial_side = side_text == "left" ? HandSide::kLeft : HandSide::kRight;
  const auto web_root = resources::ResourceRoot() / "web";
  if (!std::filesystem::is_directory(web_root)) {
    std::fprintf(stderr, "web resources not found under %s\n", web_root.u8string().c_str());
    return 2;
  }
  for (const auto side : {HandSide::kLeft, HandSide::kRight}) {
    if (const auto seeded = resources::EnsureV2PersonalCalibration(side); !seeded) {
      std::fprintf(stderr, "V2 calibration setup failed: %s\n", seeded.message.c_str());
      return 2;
    }
  }
  EncoderSession bus({interface.value_or(""), *slave_id, initial_side});
  std::mutex workflow_mutex;
  HandSide selected_side = initial_side;
  std::string selected_type = "v2";
  bool has_progress = false;
  std::unique_ptr<PoseSession> session;
  Result error;
  DetectorOptions detector_options;
  detector_options.side = initial_side;
  auto detector = PoseDetector::Create(detector_options, &error);
  detector_options.side = initial_side == HandSide::kLeft ? HandSide::kRight : HandSide::kLeft;
  auto alternate_detector = PoseDetector::Create(detector_options, &error);
  if (!detector || !alternate_detector) {
    std::fprintf(stderr, "pose detector failed: %s\n", error.message.c_str());
    return 2;
  }
  std::array<std::unique_ptr<PoseDetector>, 2> v2_detectors;
  std::array<JointAngles, 2> v2_zero_angles{};
  std::array<HandPose, 2> v2_zero_pose{};
  std::array<bool, 2> v2_ready{};
  const auto hand_index = [](HandSide hand) { return hand == HandSide::kLeft ? 0U : 1U; };
  const auto detector_for = [&](const std::string& type, HandSide hand) -> PoseDetector& {
    if (IsV2Family(type))
      return *v2_detectors[hand_index(hand)];
    return hand == initial_side ? *detector : *alternate_detector;
  };
  // Caller holds workflow_mutex. Sampling never takes it, so replacing a
  // session can safely stop its worker before changing the bus target.
  const auto configure = [&](const std::string& type, HandSide hand, bool reset) -> Result {
    const bool changed = selected_type != type || selected_side != hand;
    if (!changed && !reset && session)
      return {};
    if (bus.GetSnapshot().linked)
      return Result::Error(ResultCode::kInvalidArgument, "请先断开主站再更换手侧或版本");
    if (session && !session->GetStatus().active_motion.empty())
      return Result::Error(ResultCode::kInvalidArgument, "请先结束当前运动采样");
    if (has_progress && !reset)
      return Result::Error(ResultCode::kInvalidArgument, "更换配置会清空当前标定，请确认重置进度");
    PoseSessionOptions options;
    options.side = hand;
    options.output_path = output;
    options.glove_type = type;
    if (IsV2Family(type)) {
      const Result loaded = resources::LoadPoseInputs(type, hand, options.urdf_xml, options.initial_calibration_yaml);
      if (!loaded)
        return loaded;
    }
    Result result;
    auto next = PoseSession::Create(
        [&bus, hand] {
          auto glove = bus.GetGlove();
          return glove && glove->GetHandSide() == hand ? glove : std::shared_ptr<Glove>{};
        },
        options, &result);
    if (!next)
      return result;
    std::string yaml;
    if (const Result snapshot = next->SnapshotCalibrationYaml(yaml); !snapshot)
      return snapshot;
    if (IsV2Family(type)) {
      DetectorOptions preview;
      preview.side = hand;
      preview.urdf_xml = options.urdf_xml;
      preview.calibration_yaml = yaml;
      auto next_detector = PoseDetector::Create(preview, &result);
      if (!next_detector)
        return result;
      JointAngles zero{};
      bool ready = false;
      if (const auto info =
              web::V2PreviewCalibrationInfo(yaml, hand, zero, ready, type, &v2_zero_pose[hand_index(hand)]);
          !info)
        return info;
      v2_detectors[hand_index(hand)] = std::move(next_detector);
      v2_zero_angles[hand_index(hand)] = zero;
      v2_ready[hand_index(hand)] = ready;
    } else if (const Result preview = detector_for(type, hand).SetCalibrationYaml(yaml); !preview) {
      return preview;
    }
    session = std::move(next);
    selected_side = hand;
    selected_type = type;
    has_progress = false;
    return {};
  };
  if (const Result result = configure("v2", initial_side, false); !result) {
    std::fprintf(stderr, "calibration session failed: %s\n", result.message.c_str());
    return 2;
  }
  const auto read_selection = [&](const nlohmann::json& body, std::string& type, HandSide& hand,
                                  bool& reset) -> Result {
    if (!body.is_object())
      return Result::Error(ResultCode::kInvalidArgument, "request body must be an object");
    type = selected_type;
    hand = selected_side;
    reset = false;
    if (body.contains("glove_type")) {
      if (!body["glove_type"].is_string())
        return Result::Error(ResultCode::kInvalidArgument, "glove_type must be a string");
      type = body["glove_type"].get<std::string>();
    }
    if (body.contains("side")) {
      if (!body["side"].is_string() || (body["side"] != "left" && body["side"] != "right"))
        return Result::Error(ResultCode::kInvalidArgument, "side must be left or right");
      hand = body["side"] == "left" ? HandSide::kLeft : HandSide::kRight;
    }
    if (!SupportsHand(type, hand))
      return Result::Error(ResultCode::kInvalidArgument, "unsupported glove_type for selected hand");
    if (body.contains("reset_progress")) {
      if (!body["reset_progress"].is_boolean())
        return Result::Error(ResultCode::kInvalidArgument, "reset_progress must be boolean");
      reset = body["reset_progress"].get<bool>();
    }
    return {};
  };
  const auto match_selection = [&](const nlohmann::json& body) -> Result {
    std::string type;
    HandSide hand;
    bool reset;
    if (const Result read = read_selection(body, type, hand, reset); !read)
      return read;
    if (type != selected_type || hand != selected_side)
      return Result::Error(ResultCode::kInvalidArgument, "页面选择与当前标定会话不一致，请刷新状态后重试");
    return {};
  };

  auto server = web::MakeServer();
  web::RegisterDiscoveryRoutes(*server, bus);
  server->Get("/", [web_root](const httplib::Request&, httplib::Response& response) {
    response.set_file_content((web_root / "pose/index.html").u8string(), "text/html; charset=utf-8");
  });
  const auto status_handler = [&](const httplib::Request&, httplib::Response& response) {
    std::lock_guard<std::mutex> lock(workflow_mutex);
    const auto snapshot = bus.GetSnapshot();
    PoseSessionStatus status;
    if (session)
      status = session->GetStatus();
    web::SendJson(response, 200,
                  {{"ok", true},
                   {"linked", snapshot.linked},
                   {"interface", snapshot.interface},
                   {"slave_id", snapshot.slave_id},
                   {"side", SideName(selected_side)},
                   {"glove_type", selected_type},
                   {"debug_tip_distance", debug_tip_distance},
                   {"calibration_supported", true},
                   {"skeleton_ready", selected_type == "v1" || v2_ready[hand_index(selected_side)]},
                   {"has_progress", has_progress},
                   {"message", status.message},
                   {"active_motion",
                    status.active_motion.empty() ? nlohmann::json(nullptr) : nlohmann::json(status.active_motion)},
                   {"sample_count", status.sample_count},
                   {"rejected_samples", status.rejected_samples},
                   {"yaml_valid", session && status.yaml_valid},
                   {"can_exit", session && status.can_exit},
                   {"hand_scale", status.hand_scale},
                   {"equal_length_finger_antidistortion_enabled", status.equal_length_finger_antidistortion_enabled},
                   {"can_enable_equal_length_finger_antidistortion",
                    session && status.can_enable_equal_length_finger_antidistortion},
                   {"missing", status.missing}});
  };
  server->Get("/v1/status", status_handler);
  server->Get("/api/status", status_handler);
  server->Post("/api/pose/setup", [&](const httplib::Request& request, httplib::Response& response) {
    const auto body = web::ParseJsonBody(request, response);
    if (!body)
      return;
    std::lock_guard<std::mutex> lock(workflow_mutex);
    std::string type;
    HandSide hand;
    bool reset;
    const Result read = read_selection(*body, type, hand, reset);
    if (!read) {
      web::SendJson(response, 400, {{"ok", false}, {"message", read.message}});
      return;
    }
    web::SendResult(response, configure(type, hand, reset));
  });
  server->Post("/v1/action", [&](const httplib::Request& request, httplib::Response& response) {
    const auto body = web::ParseJsonBody(request, response);
    if (!body)
      return;
    std::lock_guard<std::mutex> lock(workflow_mutex);
    if (const Result match = match_selection(*body); !match) {
      web::SendResult(response, match);
      return;
    }
    if (!body->contains("action") || !(*body)["action"].is_string()) {
      web::SendJson(response, 400, {{"ok", false}, {"message", "missing action"}});
      return;
    }
    std::map<std::string, std::string> params;
    for (const char* key : {"pose", "motion", "finger", "joint"})
      if (body->contains(key) && (*body)[key].is_string())
        params[key] = (*body)[key].get<std::string>();
    std::optional<bool> flag;
    if (body->contains("enabled") && (*body)["enabled"].is_boolean())
      flag = (*body)["enabled"].get<bool>();
    std::optional<double> scale;
    if (body->contains("hand_scale") && (*body)["hand_scale"].is_number())
      scale = (*body)["hand_scale"].get<double>();
    const Result result = session->HandleAction((*body)["action"].get<std::string>(), params, flag, scale);
    if (result) {
      has_progress = true;
      std::string yaml;
      if (session->SnapshotCalibrationYaml(yaml)) {
        (void)detector_for(selected_type, selected_side).SetCalibrationYaml(yaml);
        if (IsV2Family(selected_type)) {
          (void)web::V2PreviewCalibrationInfo(yaml, selected_side, v2_zero_angles[hand_index(selected_side)],
                                              v2_ready[hand_index(selected_side)], selected_type,
                                              &v2_zero_pose[hand_index(selected_side)]);
        }
      }
    }
    web::SendResult(response, result);
  });
  server->Post("/v1/exit", [&](const httplib::Request& request, httplib::Response& response) {
    const auto body = request.body.empty() ? std::optional<nlohmann::json>{nlohmann::json::object()}
                                           : web::ParseJsonBody(request, response);
    if (!body)
      return;
    std::lock_guard<std::mutex> lock(workflow_mutex);
    if (const Result match = match_selection(*body); !match) {
      web::SendResult(response, match);
      return;
    }
    web::SendResult(response, session->Exit());
  });
  server->Get("/api/encoders", [&](const httplib::Request&, httplib::Response& response) {
    const auto snapshot = bus.GetSnapshot();
    if (!snapshot.linked) {
      web::SendJson(response, 409, {{"ok", false}, {"message", "EtherCAT 主站未连接"}});
      return;
    }
    auto encoders = nlohmann::json::array();
    for (std::size_t i = 0; i < kEncoderCount; ++i)
      encoders.push_back({{"index", i},
                          {"spi", i / kEncodersPerFinger},
                          {"encoder", i % kEncodersPerFinger},
                          {"online", snapshot.valid[i]},
                          {"angle_deg", snapshot.angles[i] * 180.0 / 3.14159265358979323846}});
    web::SendJson(response, 200, {{"ok", true}, {"encoders", encoders}});
  });
  server->Post("/api/master/connect", [&](const httplib::Request& request, httplib::Response& response) {
    const auto body = request.body.empty() ? std::optional<nlohmann::json>{nlohmann::json::object()}
                                           : web::ParseJsonBody(request, response);
    if (!body)
      return;
    std::lock_guard<std::mutex> lock(workflow_mutex);
    auto snapshot = bus.GetSnapshot();
    std::string interface_name = snapshot.interface;
    std::uint16_t slave = snapshot.slave_id;
    if (body->contains("interface") || body->contains("slave_id")) {
      if (!body->contains("interface") || !(*body)["interface"].is_string() || !body->contains("slave_id") ||
          !(*body)["slave_id"].is_number_unsigned()) {
        web::SendJson(response, 400, {{"ok", false}, {"message", "interface and unsigned slave_id required"}});
        return;
      }
      interface_name = (*body)["interface"].get<std::string>();
      const auto value = (*body)["slave_id"].get<std::uint64_t>();
      if (!ValidInterfaceName(interface_name) || value == 0 || value > 65535) {
        web::SendJson(response, 400, {{"ok", false}, {"message", "invalid interface or slave_id"}});
        return;
      }
      slave = static_cast<std::uint16_t>(value);
    }
    std::string type;
    HandSide hand;
    bool reset;
    if (const Result read = read_selection(*body, type, hand, reset); !read) {
      web::SendJson(response, 400, {{"ok", false}, {"message", read.message}});
      return;
    }
    if (has_progress && (interface_name != snapshot.interface || slave != snapshot.slave_id)) {
      if (!reset) {
        web::SendJson(response, 409, {{"ok", false}, {"message", "更换网卡或从站需要确认重置标定进度"}});
        return;
      }
    }
    if (const Result configured = configure(type, hand, reset); !configured) {
      web::SendResult(response, configured);
      return;
    }
    const Result result = bus.Connect(interface_name, slave, hand);
    if (result)
      web::SendJson(response, 200, {{"ok", true}, {"message", "EtherCAT 主站已连接"}});
    else
      web::SendResult(response, result);
  });
  server->Post("/api/master/disconnect", [&](const httplib::Request& request, httplib::Response& response) {
    if (!web::ValidateDisconnectRequest(request, response))
      return;
    std::lock_guard<std::mutex> lock(workflow_mutex);
    web::SendResult(response, bus.Disconnect());
  });
  const auto read_angles = [&bus](HandSide hand, JointAngles& angles, EncoderValidity& valid) -> Result {
    const auto snapshot = bus.GetSnapshot();
    if (!snapshot.linked)
      return Result::Error(ResultCode::kNotLinked, "EtherCAT 主站未连接");
    if (snapshot.side != hand)
      return Result::Error(ResultCode::kInvalidArgument, "所选手侧与连接不一致");
    if (!snapshot.sampled)
      return Result::Error(ResultCode::kNotLinked, "等待编码器数据…");
    angles = snapshot.angles;
    valid = snapshot.valid;
    return {};
  };
  try {
    web::VizHandSelection preview;
    preview.alternate_detector = alternate_detector.get();
    preview.read_angles = read_angles;
    preview.validate_selection = [&](const std::string& type, HandSide hand) {
      std::lock_guard<std::mutex> lock(workflow_mutex);
      if (bus.GetSnapshot().linked && (type != selected_type || hand != selected_side))
        return Result::Error(ResultCode::kInvalidArgument, "模型选择与当前连接不一致");
      return Result{};
    };
    preview.v2_pose = [&](const std::string& type, HandSide hand, const JointAngles& raw, const EncoderValidity& valid,
                          JointAngles& processed, std::optional<HandPose>& pose) -> Result {
      std::lock_guard<std::mutex> lock(workflow_mutex);
      auto& model = v2_detectors[hand_index(hand)];
      if (!model || selected_type != type || selected_side != hand)
        return Result::Error(ResultCode::kInvalidArgument, "请先选择对应手侧的 V2 标定会话");
      if (const Result updated = model->Update(raw, valid); !updated)
        return updated;
      processed = model->GetCalibratedAngles();
      if (v2_ready[hand_index(hand)]) {
        HandPose points{};
        if (const Result fitted = model->GetPose(points); !fitted)
          return fitted;
        pose = points;
      }
      return {};
    };
    preview.v2_initial_pose = [&](HandSide hand) -> std::optional<HandPose> {
      std::lock_guard<std::mutex> lock(workflow_mutex);
      if (selected_type != "v2" || selected_side != hand || !v2_ready[hand_index(hand)])
        return std::nullopt;
      return v2_zero_pose[hand_index(hand)];
    };
    preview.v2_zero_angles = [&](const std::string& type, HandSide hand) -> std::optional<JointAngles> {
      std::lock_guard<std::mutex> lock(workflow_mutex);
      if (selected_type != type || selected_side != hand || !v2_detectors[hand_index(hand)])
        return std::nullopt;
      return v2_zero_angles[hand_index(hand)];
    };
    web::RegisterVizRoutes(
        *server, initial_side,
        [initial_side, read_angles](JointAngles& angles, EncoderValidity& valid) {
          return read_angles(initial_side, angles, valid);
        },
        *detector, web_root, true, preview);
  } catch (const std::exception& exception) {
    std::fprintf(stderr, "%s\n", exception.what());
    return 2;
  }
  if (const Result bound = web::BindHttpServer(*server, *port); !bound) {
    std::fprintf(stderr, "%s\n", bound.message.c_str());
    return 2;
  }
  std::signal(SIGINT, RequestPoseServerStop);
  std::signal(SIGTERM, RequestPoseServerStop);
#ifdef _WIN32
  std::signal(SIGBREAK, RequestPoseServerStop);
#endif
  std::printf(
      "Pose calibration UI binds 0.0.0.0:%u (all IPv4 interfaces)\n  Local: http://127.0.0.1:%u\n  Remote: "
      "http://<server-ip>:%u\n",
      *port, *port, *port);
  std::atomic_bool listen_failed{false};
  std::thread server_thread([&] {
    if (!server->listen_after_bind()) {
      listen_failed = true;
      std::fprintf(stderr, "HTTP accept loop failed on port %u\n", *port);
      g_stop_requested = true;
    }
  });
  while (!g_stop_requested.load()) {
    {
      std::lock_guard<std::mutex> lock(workflow_mutex);
      if (session && session->ExitRequested())
        break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  server->stop();
  server_thread.join();
  session.reset();
  if (const Result stopped = bus.Disconnect(); !stopped) {
    std::fprintf(stderr, "master stop failed: %s\n", stopped.message.c_str());
    return 3;
  }
  return listen_failed ? 2 : 0;
}
}  // namespace ec_glove::app
