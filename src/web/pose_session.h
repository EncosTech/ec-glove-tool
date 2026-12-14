// Pose-calibration session: drives a PoseCalibrator from live glove samples
// and tracks which wizard steps are done. Transport-agnostic — the HTTP layer
// in apps/ translates JSON to HandleAction calls.
//
// Sampling runs on a private 100 Hz worker: while a motion action is active,
// every sample is forwarded to the calibrator.
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "ec_glove/glove.h"
#include "ec_glove/types.h"

namespace ec_glove {

struct PoseSessionOptions {
  HandSide side{HandSide::kLeft};
  std::string glove_type{"v1"};
  std::string urdf_xml;
  std::string initial_calibration_yaml;
  /// Where Exit() writes the finished calibration; empty = the tool's config
  /// directory (V1: calibration/<side>.yaml; V2: calibration/v2/<side>.yaml).
  std::string output_path;
};

struct PoseSessionStatus {
  bool ok{true};
  std::string message{"not started"};
  bool linked{false};         // a live glove is available
  std::string active_motion;  // empty when idle
  std::size_t sample_count{0};
  std::size_t rejected_samples{0};
  bool yaml_valid{false};
  bool can_exit{false};
  bool equal_length_finger_antidistortion_enabled{false};
  bool can_enable_equal_length_finger_antidistortion{false};
  double hand_scale{1.0};
  std::vector<std::string> missing;
};

class PoseSession final {
public:
  /// `glove_source` returns the live glove, or nullptr while the EtherCAT bus
  /// is down — the web page connects on demand, so the session is created
  /// before any glove exists. Actions that need samples fail with kNotLinked
  /// until the source yields a glove.
  static std::unique_ptr<PoseSession> Create(std::function<std::shared_ptr<Glove>()> glove_source,
                                             const PoseSessionOptions& options, Result* error);
  ~PoseSession();
  PoseSession(const PoseSession&) = delete;
  PoseSession& operator=(const PoseSession&) = delete;

  /// Handles one wizard action; `params` carries action-specific fields
  /// (pose/motion/finger/enabled/joint). See apps/calibrate_pose.cc for the
  /// action vocabulary.
  Result HandleAction(const std::string& action, const std::map<std::string, std::string>& params,
                      const std::optional<bool>& flag, std::optional<double> scale = std::nullopt);

  PoseSessionStatus GetStatus() const;

  /// The in-progress calibration as YAML, available mid-wizard — push it into
  /// a PoseDetector so the 3D skeleton tracks the calibration as steps finish.
  Result SnapshotCalibrationYaml(std::string& yaml_out) const;

  /// Writes the finished calibration to options.output_path (or the tool's
  /// config directory) and asks the process to stop. Requires a complete
  /// document and either new contact captures or a scale-only edit.
  Result Exit();

  /// True after Exit() succeeded; the app should shut the server down.
  bool ExitRequested() const;

private:
  explicit PoseSession(std::unique_ptr<struct PoseSessionImpl> impl);
  std::unique_ptr<PoseSessionImpl> impl_;
};

}  // namespace ec_glove
