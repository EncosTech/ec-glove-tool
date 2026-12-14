// Encoder-calibration session: owns the EtherCAT master lifecycle and a 100 Hz
// snapshot worker, and tracks one in-flight calibration command. Transport
// (HTTP) lives in apps/; this class only speaks Result and plain structs.
//
// Thread-safe: every public method takes internal locks. The worker thread is
// the only writer of the snapshot; HTTP readers see a consistent copy.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "ec_glove/glove.h"
#include "ec_glove/types.h"
#include "soem_master.h"

namespace ec_glove {

struct EncoderSessionOptions {
  std::string interface;
  std::uint16_t slave_id{0};
  HandSide side{HandSide::kLeft};
};

/// Point-in-time copy of the session state, safe to render as JSON.
struct EncoderSessionSnapshot {
  bool linked{false};
  HandSide side{HandSide::kLeft};
  std::string interface;
  std::uint16_t slave_id{0};
  /// True once the worker has read at least one angle frame.
  bool sampled{false};
  int online_count{0};
  JointAngles angles{};
  EncoderValidity valid{};

  struct Command {
    std::uint32_t request_id{0};
    std::uint8_t finger{0};
    std::uint8_t encoder{0};
    CalibrationCommand::State state{CalibrationCommand::State::kFailed};
    CalibrationCommand::Ack ack{};
    bool active{false};
  };
  Command command;
};

class EncoderSession final {
public:
  using SlaveScanner = std::function<Result(const std::string&, std::vector<SoemSlaveInfo>&)>;
  explicit EncoderSession(EncoderSessionOptions options, SlaveScanner scanner = SoemMaster::Scan);
  ~EncoderSession();
  EncoderSession(const EncoderSession&) = delete;
  EncoderSession& operator=(const EncoderSession&) = delete;

  /// Brings the bus up and starts the snapshot worker. Idempotent.
  /// Optional target overrides the startup defaults. A connected session
  /// rejects a different target until disconnected.
  Result Connect(const std::string& interface = {}, std::uint16_t slave_id = 0,
                 std::optional<HandSide> side = std::nullopt);
  /// Serialized with connect/disconnect; never scans a connected bus.
  Result ScanSlaves(const std::string& interface, std::vector<SoemSlaveInfo>& slaves);
  /// Stops the worker and requests PRE_OP before releasing the bus.
  Result Disconnect();

  /// Queues one encoder calibration. Fails with kInvalidArgument when another
  /// command is still in flight.
  Result SubmitCalibration(std::uint8_t finger, std::uint8_t encoder, std::uint32_t* request_id);

  EncoderSessionSnapshot GetSnapshot() const;
  /// Shared live glove for pose sampling; null while disconnected.
  std::shared_ptr<Glove> GetGlove() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace ec_glove
