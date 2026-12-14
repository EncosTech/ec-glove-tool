// Shared embedded viewer routes. Encoder requests may include side=left|right.
// GET /api/viz/model?glove_type=v1|v2&side=left|right
// GET /api/viz/state?glove_type=v1|v2&side=left|right
// GET /viz/viewer.js, /viz/robot_description/*, /vendor/*
// Omitted type/side use V1 and the startup hand. The pose page keeps its fixed
// side and detector. V2 reverses zero-based CS 3/6/9, then adds YAML offsets.
#pragma once

#include <httplib.h>

#include <filesystem>
#include <functional>
#include <optional>

#include "ec_glove/pose_detector.h"
#include "ec_glove/types.h"

namespace ec_glove::web {

/// Angle source for the state endpoint: fills `angles`/`valid` or returns an
/// error (e.g. kNotLinked while the EtherCAT bus is down).
using VizAngleSource = std::function<Result(JointAngles& angles, EncoderValidity& valid)>;

// Enables per-request hand selection on the encoder page. The pose page
// leaves this empty and continues to use its fixed detector and hand.
struct VizHandSelection {
  PoseDetector* alternate_detector{nullptr};
  std::function<Result(HandSide, JointAngles&, EncoderValidity&)> read_angles;
  std::function<Result(const std::string&, HandSide)> validate_selection{};
  std::function<Result(const std::string&, HandSide, const JointAngles&, const EncoderValidity&, JointAngles&,
                       std::optional<HandPose>&)>
      v2_pose{};
  std::function<std::optional<HandPose>(HandSide)> v2_initial_pose{};
  std::function<std::optional<JointAngles>(const std::string&, HandSide)> v2_zero_angles{};
};

/// `side` is the default hand the viewer shows; `read_angles` and `detector` must
/// outlive the server. `web_root` is <resources>/web; the robot description
/// directory is derived as its sibling. `show_skeleton` controls the MediaPipe
/// landmark overlay for V1 (the default when glove_type is omitted). V2
/// uses the configured hand side and reverses zero-based CS 3/6/9 per finger,
/// then adds version-level offsets from resources/calibration/v2.yaml (degrees
/// converted to runtime radians). The encoder page uses direct angles; the
/// pose page supplies v2_pose to use the V2 detector and fitted skeleton. Both
/// hands share the V2 version defaults.
/// Model selection is per request, so browser tabs remain independent.
/// The encoder page turns it off (the detector still runs —
/// the URDF model needs its calibrated angles), the pose page keeps it.
void RegisterVizRoutes(httplib::Server& server, HandSide side, VizAngleSource read_angles, PoseDetector& detector,
                       const std::filesystem::path& web_root, bool show_skeleton, VizHandSelection hand_selection = {});

}  // namespace ec_glove::web
