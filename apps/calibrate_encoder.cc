// `calibrate-encoder` subcommand: web UI for encoder zero calibration.
//
// Routes (kept compatible with resources/web/encoder/index.html):
//   GET  /                        -> the calibration page (embeds the 3D view)
//   GET  /api/interfaces          -> local adapter names (no bus traffic)
//   POST /api/slaves/scan         -> scan the selected interface while disconnected
//   GET  /api/status              -> link state and online count
//   GET  /api/encoders            -> all 50 encoder angles in degrees
//   GET  /api/calibration         -> state of the in-flight command
//   POST /api/calibration         -> queue {spi, encoder} calibration
//   GET  /api/calibration/table   -> calibration_steps.json (poses + prompts)
//   GET  /cali/*.jpg              -> step photos
//   POST /api/master/connect      -> bring the bus up
//   POST /api/master/disconnect   -> request PRE_OP and release the bus
//   plus the shared viewer routes from RegisterVizRoutes (/api/viz/state,
//   /viz/viewer.js, /viz/robot_description/*, /vendor/*)
#include <httplib.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <thread>

#include "cli_args.h"
#include "ec_glove/pose_detector.h"
#include "ec_glove/resources.h"
#include "web/discovery_routes.h"
#include "web/encoder_session.h"
#include "web/http_common.h"
#include "web/viz_routes.h"

namespace ec_glove::app {
namespace {

std::atomic_bool g_stop_requested{false};
extern "C" void RequestEncoderServerStop(int) {
  g_stop_requested = true;
}

// State strings must match the page's waitCommand() vocabulary; in particular
// the firmware ACK turns kCompleted into "applied" only when it was applied.
const char* StateName(CalibrationCommand::State state, bool applied) {
  switch (state) {
    case CalibrationCommand::State::kQueued:
      return "queued";
    case CalibrationCommand::State::kSent:
      return "sent";
    case CalibrationCommand::State::kCompleted:
      return applied ? "applied" : "failed";
    case CalibrationCommand::State::kTimedOut:
      return "timeout";
    case CalibrationCommand::State::kRateLimited:
      return "rate_limited";
    case CalibrationCommand::State::kFailed:
    default:
      return "failed";
  }
}

void PrintUsage() {
  std::fprintf(stderr,
               "usage: ec-glove-tool calibrate-encoder [ethernet-interface] [--slave N] [--side left|right] "
               "[--port PORT]\n"
               "  --slave   optional startup slave position (1-based); select interface/slave in the page\n"
               "  --side    initial hand selection (default: left; change in page)\n"
               "  --port    HTTP listen port (default: 8137)\n");
}

}  // namespace

int RunCalibrateEncoder(Args args) {
  if (args.TakeFlag("--help")) {
    PrintUsage();
    return 0;
  }
  const auto slave_text = args.Take("--slave");
  const auto side_text = args.Take("--side").value_or("left");
  const auto port_text = args.Take("--port").value_or("8137");
  const auto interface = args.TakePositional();
  if (!args.Empty()) {
    PrintUsage();
    return 1;
  }
  const auto slave_id = slave_text ? ParseSlaveId(*slave_text) : std::optional<std::uint16_t>{0};
  const auto port = ParsePort(port_text);
  if (!slave_id || !port || (side_text != "left" && side_text != "right")) {
    PrintUsage();
    return 1;
  }

  const std::filesystem::path web_root = resources::ResourceRoot() / "web";
  if (!std::filesystem::is_directory(web_root)) {
    std::fprintf(stderr, "web resources not found under %s\n", web_root.u8string().c_str());
    return 2;
  }

  const HandSide side = side_text == "left" ? HandSide::kLeft : HandSide::kRight;
  EncoderSession session(EncoderSessionOptions{interface.value_or(""), *slave_id, side});

  // The page embeds the live 3D view. The detector is needed for the
  // calibrated angles that drive the URDF model; the MediaPipe skeleton
  // overlay is disabled — encoder calibration has no use for it.
  Result error;
  DetectorOptions detector_options;
  detector_options.side = side;
  std::unique_ptr<PoseDetector> detector = PoseDetector::Create(detector_options, &error);
  if (!detector) {
    std::fprintf(stderr, "pose detector failed: %s\n", error.message.c_str());
    return 2;
  }

  detector_options.side = side == HandSide::kLeft ? HandSide::kRight : HandSide::kLeft;
  auto alternate_detector = PoseDetector::Create(detector_options, &error);
  if (!alternate_detector) {
    std::fprintf(stderr, "alternate pose detector failed: %s\n", error.message.c_str());
    return 2;
  }

  auto server = web::MakeServer();
  web::RegisterDiscoveryRoutes(*server, session);

  server->Get("/", [&web_root](const httplib::Request&, httplib::Response& response) {
    response.set_file_content((web_root / "encoder" / "index.html").u8string(), "text/html; charset=utf-8");
  });
  server->Get("/api/status", [&session](const httplib::Request&, httplib::Response& response) {
    const EncoderSessionSnapshot snapshot = session.GetSnapshot();
    web::SendJson(response, 200,
                  {{"ok", true},
                   {"linked", snapshot.linked},
                   {"online_count", snapshot.online_count},
                   {"interface", snapshot.interface},
                   {"slave_id", snapshot.slave_id},
                   {"side", SideName(snapshot.side)}});
  });
  server->Get("/api/encoders", [&session](const httplib::Request&, httplib::Response& response) {
    const EncoderSessionSnapshot snapshot = session.GetSnapshot();
    nlohmann::json encoders = nlohmann::json::array();
    constexpr double kRadiansToDegrees = 180.0 / 3.14159265358979323846;
    for (std::size_t index = 0; index < kEncoderCount; ++index) {
      encoders.push_back({{"index", index},
                          {"spi", index / kEncodersPerFinger},
                          {"encoder", index % kEncodersPerFinger},
                          {"online", snapshot.valid[index]},
                          {"angle_deg", snapshot.angles[index] * kRadiansToDegrees}});
    }
    web::SendJson(response, 200, {{"ok", true}, {"encoders", encoders}});
  });
  server->Get("/api/calibration", [&session](const httplib::Request&, httplib::Response& response) {
    const EncoderSessionSnapshot snapshot = session.GetSnapshot();
    const auto& command = snapshot.command;
    web::SendJson(response, 200,
                  {{"ok", true},
                   {"request_id", command.request_id},
                   {"state", StateName(command.state, command.ack.Applied())},
                   {"spi", command.finger},
                   {"encoder", command.encoder},
                   {"response_code", command.ack.code},
                   {"response_status", command.ack.status},
                   {"applied", command.ack.Applied()}});
  });
  server->Post("/api/calibration", [&session](const httplib::Request& request, httplib::Response& response) {
    const auto body = web::ParseJsonBody(request, response);
    if (!body) {
      return;
    }
    if (!body->contains("spi") || !body->contains("encoder") || !(*body)["spi"].is_number_unsigned() ||
        !(*body)["encoder"].is_number_unsigned()) {
      web::SendJson(response, 400, {{"ok", false}, {"message", "spi and encoder must be unsigned integers"}});
      return;
    }
    const std::uint64_t spi = (*body)["spi"].get<std::uint64_t>();
    const std::uint64_t encoder = (*body)["encoder"].get<std::uint64_t>();
    if (spi >= kFingerCount || encoder >= kEncodersPerFinger) {
      web::SendJson(response, 400, {{"ok", false}, {"message", "spi must be 0..4 and encoder 0..9"}});
      return;
    }
    std::uint32_t request_id = 0;
    const Result submitted =
        session.SubmitCalibration(static_cast<std::uint8_t>(spi), static_cast<std::uint8_t>(encoder), &request_id);
    if (!submitted) {
      web::SendJson(response, submitted.code == ResultCode::kNotLinked ? 409 : 400,
                    {{"ok", false}, {"message", submitted.message}});
      return;
    }
    web::SendJson(response, 202, {{"ok", true}, {"request_id", request_id}, {"state", "queued"}});
  });
  server->Get("/api/calibration/table", [&web_root](const httplib::Request&, httplib::Response& response) {
    response.set_file_content((web_root / "cali" / "calibration_steps.json").u8string(),
                              "application/json; charset=utf-8");
  });
  // set_mount_point rejects ".." path segments, so /cali cannot escape.
  if (!server->set_mount_point("/cali", (web_root / "cali").u8string())) {
    std::fprintf(stderr, "could not mount %s\n", (web_root / "cali").u8string().c_str());
    return 2;
  }
  server->Post("/api/master/connect", [&session](const httplib::Request& request, httplib::Response& response) {
    std::string target_interface;
    std::uint16_t target_slave = 0;
    std::optional<HandSide> target_side;
    if (!request.body.empty()) {
      const auto body = web::ParseJsonBody(request, response);
      if (!body)
        return;
      if (!body->contains("interface") || !(*body)["interface"].is_string() || !body->contains("slave_id") ||
          !(*body)["slave_id"].is_number_unsigned()) {
        web::SendJson(response, 400, {{"ok", false}, {"message", "interface and unsigned slave_id required"}});
        return;
      }
      if (body->contains("side")) {
        if (!(*body)["side"].is_string() || ((*body)["side"] != "left" && (*body)["side"] != "right")) {
          web::SendJson(response, 400, {{"ok", false}, {"message", "side must be left or right"}});
          return;
        }
        target_side = (*body)["side"] == "left" ? HandSide::kLeft : HandSide::kRight;
      }
      target_interface = (*body)["interface"].get<std::string>();
      const auto value = (*body)["slave_id"].get<std::uint64_t>();
      if (!ValidInterfaceName(target_interface) || value == 0 || value > 65535) {
        web::SendJson(response, 400, {{"ok", false}, {"message", "invalid interface or slave_id"}});
        return;
      }
      target_slave = static_cast<std::uint16_t>(value);
    }
    const Result connected = session.Connect(target_interface, target_slave, target_side);
    if (connected) {
      web::SendJson(response, 200, {{"ok", true}, {"message", "EtherCAT master connected"}});
    } else {
      web::SendJson(response, 409, {{"ok", false}, {"message", connected.message}});
    }
  });
  server->Post("/api/master/disconnect", [&session](const httplib::Request& request, httplib::Response& response) {
    if (!web::ValidateDisconnectRequest(request, response))
      return;
    web::SendResult(response, session.Disconnect());
  });

  // The embedded viewer reads the session snapshot instead of the glove
  // directly: the session owns the bus lifecycle (connect on demand).
  const auto read_side_angles = [&session](HandSide requested, JointAngles& angles, EncoderValidity& valid) -> Result {
    const auto snapshot = session.GetSnapshot();
    if (!snapshot.linked)
      return Result::Error(ResultCode::kNotLinked, "EtherCAT 主站未连接");
    if (snapshot.side != requested)
      return Result::Error(ResultCode::kInvalidArgument, "所选手侧与当前连接不一致");
    if (!snapshot.sampled)
      return Result::Error(ResultCode::kNotLinked, "等待编码器数据…");
    angles = snapshot.angles;
    valid = snapshot.valid;
    return {};
  };
  try {
    web::RegisterVizRoutes(*server, side,
                           [side, read_side_angles](JointAngles& angles, EncoderValidity& valid) {
                             return read_side_angles(side, angles, valid);
                           },
                           *detector, web_root, /*show_skeleton=*/false, {alternate_detector.get(), read_side_angles});
  } catch (const std::exception& mount_error) {
    std::fprintf(stderr, "%s\n", mount_error.what());
    return 2;
  }

  if (const Result bound = web::BindHttpServer(*server, *port); !bound) {
    std::fprintf(stderr, "%s\n", bound.message.c_str());
    return 2;
  }
  std::signal(SIGINT, RequestEncoderServerStop);
  std::signal(SIGTERM, RequestEncoderServerStop);
#ifdef _WIN32
  std::signal(SIGBREAK, RequestEncoderServerStop);
#endif
  std::printf(
      "Encoder calibration UI binds 0.0.0.0:%u (all IPv4 interfaces)\n"
      "  Local: http://127.0.0.1:%u\n"
      "  Remote: http://<server-ip>:%u (connect EtherCAT from the page)\n",
      *port, *port, *port);

  std::atomic_bool listen_failed{false};
  std::thread server_thread([&server, port, &listen_failed] {
    if (!server->listen_after_bind()) {
      listen_failed = true;
      std::fprintf(stderr, "HTTP accept loop failed on port %u\n", *port);
      g_stop_requested = true;
    }
  });
  while (!g_stop_requested.load(std::memory_order_relaxed)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  server->stop();
  server_thread.join();
  if (const Result stopped = session.Disconnect(); !stopped) {
    std::fprintf(stderr, "master stop failed: %s\n", stopped.message.c_str());
    return 3;
  }
  return listen_failed ? 2 : 0;
}

}  // namespace ec_glove::app
