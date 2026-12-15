#include "web/pose_session.h"

#ifdef _WIN32
#include <windows.h>
#else
#include <sys/stat.h>
#include <unistd.h>
#endif
#include <yaml-cpp/yaml.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <mutex>
#include <thread>
#include <utility>

#include "ec_glove/glove_model.h"
#include "ec_glove/pose_calibrator.h"
#include "ec_glove/resources.h"
#include "web/model_names.h"
#include "web/v2_calibration.h"

namespace ec_glove {
namespace {

// Sample cadence for motion recording. The glove delivers fresh encoder frames
// every bus cycle (100 Hz), so faster sampling would only duplicate values.
constexpr auto kSamplePeriod = std::chrono::milliseconds(10);

struct MotionName {
  CalibrationAction action;
  const char* name;
};
constexpr MotionName kMotions[] = {{CalibrationAction::kStraightSideSwing, "straight_side_swing"},
                                   {CalibrationAction::kFistMcpFlex, "fist_mcp_flex"},
                                   {CalibrationAction::kThumbMcpMotion, "thumb_mcp_motion"}};

struct PoseName {
  CalibrationAction action;
  const char* name;
};
constexpr PoseName kPoses[] = {{CalibrationAction::kFourFingersFistPose, "four_fingers_fist"},
                               {CalibrationAction::kThumbFistPose, "thumb_fist"}};

struct ContactName {
  CalibrationAction action;
  const char* name;
};
constexpr ContactName kContacts[] = {{CalibrationAction::kIndexThumbTipContact, "index"},
                                     {CalibrationAction::kMiddleThumbTipContact, "middle"},
                                     {CalibrationAction::kRingThumbTipContact, "ring"},
                                     {CalibrationAction::kLittleThumbTipContact, "little"}};

template <typename Entry>
std::optional<CalibrationAction> FindByName(const Entry* entries, std::size_t count, const std::string& name) {
  for (std::size_t i = 0; i < count; ++i) {
    if (name == entries[i].name) {
      return entries[i].action;
    }
  }
  return std::nullopt;
}

Result NotConnected() {
  return Result::Error(ResultCode::kNotLinked, "EtherCAT 主站未连接，请先在页面顶部连接");
}

}  // namespace

struct PoseSessionImpl {
  PoseSessionImpl(std::function<std::shared_ptr<Glove>()> glove_source_in, PoseSessionOptions opts,
                  std::unique_ptr<PoseCalibrator> calib)
      : glove_source(std::move(glove_source_in)), options(std::move(opts)), calibrator(std::move(calib)) {}

  void SampleLoop() {
    auto wake = std::chrono::steady_clock::now();
    while (!stop_requested.load(std::memory_order_relaxed)) {
      wake += kSamplePeriod;
      CalibrationAction action;
      bool active = false;
      {
        std::lock_guard<std::mutex> lock(mutex);
        active = active_motion.has_value();
        if (active) {
          action = *active_motion;
        }
      }
      const std::shared_ptr<Glove> glove = glove_source();
      if (active && glove) {
        JointAngles angles{};
        EncoderValidity valid{};
        const Result read = glove->ReadJointAngles(angles, &valid);
        if (read.Ok()) {
          const Result appended = calibrator->AppendSample(action, angles, valid);
          std::lock_guard<std::mutex> lock(mutex);
          if (appended.Ok()) {
            sample_count += 1;
          } else {
            rejected_samples += 1;
            last_message = appended.message;
          }
        }
      }
      std::this_thread::sleep_until(wake);
    }
  }

  std::function<std::shared_ptr<Glove>()> glove_source;
  PoseSessionOptions options;
  std::unique_ptr<PoseCalibrator> calibrator;

  std::thread sample_thread;
  std::atomic_bool stop_requested{false};
  std::atomic_bool exit_requested{false};

  mutable std::mutex mutex;
  std::optional<CalibrationAction> active_motion;
  std::string active_motion_name;
  std::map<std::string, bool> completed;
  bool hand_scale_changed{false};
  std::size_t sample_count{0};
  std::size_t rejected_samples{0};
  std::string last_message{"not started"};
};

PoseSession::PoseSession(std::unique_ptr<PoseSessionImpl> impl) : impl_(std::move(impl)) {
}

std::unique_ptr<PoseSession> PoseSession::Create(std::function<std::shared_ptr<Glove>()> glove_source,
                                                 const PoseSessionOptions& options, Result* error) {
  if (!glove_source) {
    if (error) {
      *error = Result::Error(ResultCode::kInvalidArgument, "glove source is empty");
    }
    return nullptr;
  }
  if (!SupportsHand(options.glove_type, options.side)) {
    if (error)
      *error = Result::Error(ResultCode::kInvalidArgument, "unknown glove type");
    return nullptr;
  }
  if (!options.initial_calibration_yaml.empty()) {
    try {
      const auto yaml = YAML::Load(options.initial_calibration_yaml);
      const auto type = yaml["glove_type"] ? yaml["glove_type"].as<std::string>() : "v1";
      if (type != options.glove_type) {
        if (error)
          *error = Result::Error(ResultCode::kInvalidCalibration, "session glove_type does not match calibration");
        return nullptr;
      }
    } catch (const std::exception& exception) {
      if (error)
        *error = Result::Error(ResultCode::kInvalidCalibration, exception.what());
      return nullptr;
    }
  }
  CalibratorOptions calibrator_options;
  calibrator_options.side = options.side;
  calibrator_options.urdf_xml = options.urdf_xml;
  calibrator_options.initial_calibration_yaml = options.initial_calibration_yaml;
  calibrator_options.min_motion_samples = 20;
  std::unique_ptr<PoseCalibrator> calibrator = PoseCalibrator::Create(calibrator_options, error);
  if (!calibrator) {
    return nullptr;
  }
  auto impl = std::make_unique<PoseSessionImpl>(std::move(glove_source), options, std::move(calibrator));
  impl->sample_thread = std::thread([impl = impl.get()] { impl->SampleLoop(); });
  return std::unique_ptr<PoseSession>(new PoseSession(std::move(impl)));
}

PoseSession::~PoseSession() {
  impl_->stop_requested = true;
  if (impl_->sample_thread.joinable()) {
    impl_->sample_thread.join();
  }
}

Result PoseSession::HandleAction(const std::string& action, const std::map<std::string, std::string>& params,
                                 const std::optional<bool>& flag, std::optional<double> scale) {
  auto param = [&params](const char* key) -> std::optional<std::string> {
    const auto it = params.find(key);
    return it == params.end() ? std::nullopt : std::optional<std::string>(it->second);
  };
  Result result;
  std::string completed_key;

  if (action == "record_pose") {
    const auto pose = param("pose");
    const auto target = pose ? FindByName(kPoses, 2, *pose) : std::nullopt;
    if (!target) {
      return Result::Error(ResultCode::kInvalidArgument, "unknown pose");
    }
    {
      std::lock_guard<std::mutex> lock(impl_->mutex);
      if (impl_->active_motion) {
        return Result::Error(ResultCode::kInvalidArgument, "finish the active motion first");
      }
    }
    result = impl_->calibrator->Begin(*target);
    const std::shared_ptr<Glove> glove = impl_->glove_source();
    if (result && !glove) {
      result = NotConnected();
    }
    JointAngles angles{};
    EncoderValidity valid{};
    if (result) {
      result = glove->ReadJointAngles(angles, &valid);
    }
    if (result) {
      result = impl_->calibrator->AppendSample(*target, angles, valid);
    }
    if (result) {
      result = impl_->calibrator->Finish(*target);
    }
    completed_key = "pose_" + *pose;
  } else if (action == "start_motion") {
    const auto motion = param("motion");
    const auto target = motion ? FindByName(kMotions, 3, *motion) : std::nullopt;
    if (!target) {
      return Result::Error(ResultCode::kInvalidArgument, "unknown motion");
    }
    // Check the active motion BEFORE Begin(): Begin clears the target's sample
    // buffer, so checking afterwards would let a repeated start wipe the
    // samples the active recording has already collected. The claim and the
    // clear run under the session lock so two concurrent starts cannot both
    // win (the SDK server serialized all actions on one mutex).
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->active_motion) {
      return Result::Error(ResultCode::kInvalidArgument, "a motion recording is already active");
    }
    result = impl_->calibrator->Begin(*target);
    if (result) {
      impl_->active_motion = target;
      impl_->active_motion_name = *motion;
      impl_->sample_count = impl_->rejected_samples = 0;
    }
  } else if (action == "finish_motion") {
    const auto motion = param("motion");
    std::optional<CalibrationAction> target;
    {
      std::lock_guard<std::mutex> lock(impl_->mutex);
      if (!motion || !impl_->active_motion || *motion != impl_->active_motion_name) {
        return Result::Error(ResultCode::kInvalidArgument, "this motion recording was not started");
      }
      target = impl_->active_motion;
      impl_->active_motion.reset();
      impl_->active_motion_name.clear();
    }
    result = impl_->calibrator->Finish(*target);
    completed_key = "motion_" + *motion;
  } else if (action == "fit_finger_lengths") {
    result = impl_->calibrator->FitFingerLengths();
    completed_key = "fit_finger_lengths";
  } else if (action == "fit_tip_contact") {
    const auto finger = param("finger");
    const auto target = finger ? FindByName(kContacts, 4, *finger) : std::nullopt;
    if (!target) {
      return Result::Error(ResultCode::kInvalidArgument, "unknown contact finger");
    }
    result = impl_->calibrator->Begin(*target);
    const std::shared_ptr<Glove> glove = impl_->glove_source();
    if (result && !glove) {
      result = NotConnected();
    }
    JointAngles angles{};
    EncoderValidity valid{};
    if (result) {
      result = glove->ReadJointAngles(angles, &valid);
    }
    if (result) {
      result = impl_->calibrator->AppendSample(*target, angles, valid);
    }
    if (result) {
      result = impl_->calibrator->Finish(*target);
    }
    completed_key = "contact_" + *finger;
  } else if (action == "set_equal_length_finger_antidistortion") {
    if (!flag) {
      return Result::Error(ResultCode::kInvalidArgument, "enabled must be boolean");
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->active_motion)
      return Result::Error(ResultCode::kInvalidArgument, "finish the active motion first");
    result = impl_->calibrator->SetEqualLengthAntiDistortion(*flag);
  } else if (action == "set_hand_scale") {
    if (!scale)
      return Result::Error(ResultCode::kInvalidArgument, "整体缩放系数必须是数值");
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->active_motion)
      return Result::Error(ResultCode::kInvalidArgument, "finish the active motion first");
    result = impl_->calibrator->SetHandScale(*scale);
    impl_->hand_scale_changed = impl_->hand_scale_changed || result.Ok();
  } else if (action == "encoder_calibrate") {
    const auto finger = param("finger");
    const auto joint = param("joint");
    std::size_t finger_index = kFingerCount;
    std::size_t joint_index = kEncodersPerFinger;
    for (std::size_t i = 0; i < kFingerCount; ++i) {
      if (finger && *finger == web::kFingerNames[i]) {
        finger_index = i;
      }
    }
    for (std::size_t i = 0; i < kEncodersPerFinger; ++i) {
      if (joint && *joint == web::kJointSuffixes[i]) {
        joint_index = i;
      }
    }
    if (finger_index == kFingerCount || joint_index == kEncodersPerFinger) {
      return Result::Error(ResultCode::kInvalidArgument, "unknown encoder finger or joint");
    }
    const std::shared_ptr<Glove> glove = impl_->glove_source();
    if (!glove) {
      return NotConnected();
    }
    result =
        glove->CalibrateEncoder(static_cast<std::uint8_t>(finger_index), static_cast<std::uint16_t>(1U << joint_index));
  } else if (action == "calibrate_four_mcp_yaw") {
    // The straight-pose yaw zero is a per-operator offset maintained in the
    // calibration document, not a firmware write: encoder zeroing is the
    // factory step, pose calibration is redone per operator and the mediapipe
    // pipeline consumes only the file.
    const std::shared_ptr<Glove> glove = impl_->glove_source();
    if (!glove) {
      return NotConnected();
    }
    JointAngles angles{};
    EncoderValidity valid{};
    result = glove->ReadJointAngles(angles, &valid);
    if (result) {
      result = impl_->calibrator->AlignMcpYawOffsets(angles, valid);
    }
    completed_key = "pose_mcp_yaw_align";
  } else {
    return Result::Error(ResultCode::kInvalidArgument, "unknown action");
  }

  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->last_message = result ? "ok" : result.message;
  if (result && !completed_key.empty()) {
    // V1 uses the index contact as a shared reference for the other fingers.
    if (!IsV2Family(impl_->options.glove_type) && completed_key == "contact_index") {
      for (const char* key : {"contact_middle", "contact_ring", "contact_little"})
        impl_->completed.erase(key);
    }
    impl_->completed[completed_key] = true;
  }
  return result;
}

PoseSessionStatus PoseSession::GetStatus() const {
  PoseSessionStatus status;
  std::lock_guard<std::mutex> lock(impl_->mutex);
  status.message = impl_->last_message;
  status.linked = impl_->glove_source() != nullptr;
  if (impl_->active_motion) {
    status.active_motion = impl_->active_motion_name;
  }
  status.sample_count = impl_->sample_count;
  status.rejected_samples = impl_->rejected_samples;
  const bool v2 = IsV2Family(impl_->options.glove_type);
  if (!v2) {
    for (const char* step :
         {"pose_mcp_yaw_align", "pose_four_fingers_fist", "pose_thumb_fist", "motion_straight_side_swing",
          "motion_fist_mcp_flex", "motion_thumb_mcp_motion", "fit_finger_lengths"}) {
      if (!impl_->completed.count(step))
        status.missing.emplace_back(step);
    }
  }
  status.yaml_valid = impl_->calibrator->IsComplete();
  YAML::Node saved_contacts;
  // Read the live document, including defaults and unsaved changes, rather
  // than keeping a second copy of the option in the web layer.
  std::string yaml;
  if (impl_->calibrator->SnapshotCalibrationYaml(yaml)) {
    try {
      const auto hand = YAML::Load(yaml)[SideName(impl_->options.side)];
      status.hand_scale = hand["hand_scale"].as<double>(1.0);
      const auto fit = hand["fit_results"];
      if (v2 && fit["tip_algorithm"].as<std::string>("") == "symmetric_contact_v1")
        saved_contacts = fit["symmetric_contacts"];
      const auto flag = fit["equal_length_finger_antidistortion_enabled"];
      status.equal_length_finger_antidistortion_enabled = flag && flag.as<bool>();
      bool ready = true;
      for (const char* finger : {"index", "middle", "ring", "little"}) {
        const auto node = fit[finger];
        const double total = node["long_segment_length"].as<double>(0) + node["middle_segment_length"].as<double>(0) +
                             node["short_segment_length"].as<double>(0);
        ready = ready && std::isfinite(total) && total > 1.0e-4;
      }
      status.can_enable_equal_length_finger_antidistortion = ready;
    } catch (const YAML::Exception&) {
      status.can_enable_equal_length_finger_antidistortion = false;
    }
  }
  // The V2 snapshot includes both previously saved and newly captured poses.
  bool all_contacts = true;
  bool contact_changed = false;
  for (const auto& contact : kContacts) {
    const auto key = std::string("contact_") + contact.name;
    const bool recorded = impl_->completed.count(key) != 0;
    contact_changed |= recorded;
    const bool present = v2 ? saved_contacts.IsMap() && saved_contacts[contact.name].IsSequence() &&
                                  saved_contacts[contact.name].size() == kEncoderCount
                            : recorded;
    if (!present) {
      status.missing.push_back(key);
      all_contacts = false;
    }
  }
  const bool scale_only = impl_->hand_scale_changed && impl_->completed.empty();
  status.can_exit = !impl_->active_motion && status.yaml_valid && ((all_contacts && contact_changed) || scale_only);
  return status;
}

Result PoseSession::SnapshotCalibrationYaml(std::string& yaml_out) const {
  return impl_->calibrator->SnapshotCalibrationYaml(yaml_out);
}

Result PoseSession::Exit() {
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->active_motion) {
      return Result::Error(ResultCode::kInvalidArgument, "finish the active motion first");
    }
  }
  if (!GetStatus().can_exit) {
    return Result::Error(ResultCode::kInsufficientSamples,
                         "请确认手指几何有效、四组指尖接触齐全，并已修改标定或缩放系数");
  }
  std::string yaml;
  if (const Result exported = impl_->calibrator->ExportCalibration(yaml); !exported) {
    return exported;
  }
  const std::filesystem::path output =
      impl_->options.output_path.empty() ? (IsV2Family(impl_->options.glove_type)
                                                ? web::V2CalibrationPath(impl_->options.side, impl_->options.glove_type)
                                                : resources::UserCalibrationPath(impl_->options.side))
                                         : std::filesystem::u8path(impl_->options.output_path);
  if (output.empty()) {
    return Result::Error(ResultCode::kTransportError, "could not resolve the tool config directory");
  }
  try {
    if (!output.parent_path().empty())
      std::filesystem::create_directories(output.parent_path());
#ifdef _WIN32
    static std::atomic_uint64_t sequence{0};
    HANDLE file;
    std::filesystem::path temporary;
    do {
      temporary = output;
      temporary += L".tmp." + std::to_wstring(GetCurrentProcessId()) + L"." + std::to_wstring(sequence++);
      file = CreateFileW(temporary.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW, FILE_ATTRIBUTE_NORMAL, nullptr);
    } while (file == INVALID_HANDLE_VALUE && GetLastError() == ERROR_FILE_EXISTS);
    if (file == INVALID_HANDLE_VALUE)
      return Result::Error(ResultCode::kTransportError, "cannot create temporary calibration file");
    DWORD written = 0;
    bool success = yaml.size() <= MAXDWORD &&
                   WriteFile(file, yaml.data(), static_cast<DWORD>(yaml.size()), &written, nullptr) &&
                   written == yaml.size() && FlushFileBuffers(file);
    success = CloseHandle(file) && success;
    if (!success ||
        !MoveFileExW(temporary.c_str(), output.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)) {
      const auto error = GetLastError();
      DeleteFileW(temporary.c_str());
      return Result::Error(ResultCode::kTransportError,
                           "cannot replace calibration file (Windows error " + std::to_string(error) + ")");
    }
#else
    // Write a new file so every authorized group member can replace a
    // previous user's calibration. mkstemp avoids following a guessed link.
    std::string temporary = output.string() + ".tmp.XXXXXX";
    const int descriptor = ::mkstemp(temporary.data());
    if (descriptor < 0)
      return Result::Error(ResultCode::kTransportError,
                           "cannot create calibration output: " + std::string(std::strerror(errno)));
    bool success = true;
    std::size_t written = 0;
    while (written < yaml.size()) {
      const auto count = ::write(descriptor, yaml.data() + written, yaml.size() - written);
      if (count < 0 && errno == EINTR)
        continue;
      if (count <= 0) {
        success = false;
        break;
      }
      written += static_cast<std::size_t>(count);
    }
    success = (::fchmod(descriptor, 0664) == 0) && success;
    success = (::fsync(descriptor) == 0) && success;
    success = (::close(descriptor) == 0) && success;
    if (!success || ::rename(temporary.c_str(), output.c_str()) != 0) {
      ::unlink(temporary.c_str());
      return Result::Error(ResultCode::kTransportError, "cannot write calibration output");
    }
#endif
  } catch (const std::exception& error) {
    return Result::Error(ResultCode::kTransportError, error.what());
  }
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->last_message = "calibration saved to " + output.u8string();
  }
  impl_->exit_requested = true;
  return {};
}

bool PoseSession::ExitRequested() const {
  return impl_->exit_requested;
}

}  // namespace ec_glove
