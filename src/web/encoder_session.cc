#include "web/encoder_session.h"

#include <atomic>
#include <mutex>
#include <thread>
#include <utility>

namespace ec_glove {
namespace {

// The worker samples the glove at 100 Hz; the web UI polls at 1 Hz.
constexpr auto kSamplePeriod = std::chrono::milliseconds(10);

}  // namespace

struct EncoderSession::Impl {
  struct PendingCommand {
    std::uint32_t request_id{0};
    std::uint8_t finger{0};
    std::uint8_t encoder{0};
    CalibrationCommand command;
  };

  Impl(EncoderSessionOptions opts, SlaveScanner scan) : options(std::move(opts)), scanner(std::move(scan)) {
    snapshot.side = options.side;
    snapshot.interface = options.interface;
    snapshot.slave_id = options.slave_id;
  }

  void WorkerLoop() {
    auto wake = std::chrono::steady_clock::now();
    while (!stop_requested.load(std::memory_order_relaxed)) {
      wake += kSamplePeriod;
      JointAngles angles{};
      EncoderValidity valid{};
      if (glove && glove->ReadJointAngles(angles, &valid).Ok()) {
        std::lock_guard<std::mutex> lock(state_mutex);
        snapshot.angles = angles;
        snapshot.valid = valid;
        snapshot.sampled = true;
      }
      std::this_thread::sleep_until(wake);
    }
  }

  EncoderSessionOptions options;
  SlaveScanner scanner;
  std::unique_ptr<SoemMaster> master;
  std::shared_ptr<Glove> glove;

  std::mutex lifecycle_mutex;
  std::thread worker;
  std::atomic_bool stop_requested{false};

  mutable std::mutex state_mutex;
  EncoderSessionSnapshot snapshot;
  PendingCommand pending;
  std::uint32_t next_request_id{0};
};

EncoderSession::EncoderSession(EncoderSessionOptions options, SlaveScanner scanner)
    : impl_(std::make_unique<Impl>(std::move(options), std::move(scanner))) {
}
EncoderSession::~EncoderSession() {
  (void)Disconnect();
}

Result EncoderSession::Connect(const std::string& interface, std::uint16_t slave_id, std::optional<HandSide> side) {
  std::lock_guard<std::mutex> lifecycle_lock(impl_->lifecycle_mutex);
  const std::string target_interface = interface.empty() && slave_id == 0 ? impl_->options.interface : interface;
  const std::uint16_t target_slave = interface.empty() && slave_id == 0 ? impl_->options.slave_id : slave_id;
  const HandSide target_side = side.value_or(impl_->options.side);
  if (target_interface.empty() || target_slave == 0) {
    return Result::Error(ResultCode::kInvalidArgument, "请先选择网卡和手套从站");
  }
  if (impl_->snapshot.linked) {
    if (target_interface != impl_->options.interface || target_slave != impl_->options.slave_id ||
        target_side != impl_->options.side) {
      return Result::Error(ResultCode::kInvalidArgument, "请先断开当前主站再更换网卡、从站或手侧");
    }
    return {};
  }
  auto glove = Glove::Create(target_side);
  auto master = std::make_unique<SoemMaster>(SoemMasterOptions{target_interface, 100.0});
  if (const Result attached = master->Attach(target_slave, glove->GetPdoDevice()); !attached) {
    return attached;
  }
  if (const Result started = master->Start(); !started) {
    return started;
  }
  impl_->options.side = target_side;
  impl_->options.interface = target_interface;
  impl_->options.slave_id = target_slave;
  {
    std::lock_guard<std::mutex> lock(impl_->state_mutex);
    impl_->snapshot = EncoderSessionSnapshot{};
    impl_->snapshot.linked = true;
    impl_->snapshot.side = target_side;
    impl_->snapshot.interface = target_interface;
    impl_->snapshot.slave_id = target_slave;
    impl_->pending = Impl::PendingCommand{};
  }
  impl_->glove = std::move(glove);
  impl_->master = std::move(master);
  impl_->stop_requested = false;
  impl_->worker = std::thread([this] { impl_->WorkerLoop(); });
  return {};
}

Result EncoderSession::ScanSlaves(const std::string& interface, std::vector<SoemSlaveInfo>& slaves) {
  std::lock_guard<std::mutex> lifecycle_lock(impl_->lifecycle_mutex);
  if (impl_->snapshot.linked) {
    return Result::Error(ResultCode::kInvalidArgument, "主站已连接，请先断开再扫描从站");
  }
  if (interface.empty())
    return Result::Error(ResultCode::kInvalidArgument, "请先选择网卡");
  return impl_->scanner(interface, slaves);
}

Result EncoderSession::Disconnect() {
  std::lock_guard<std::mutex> lifecycle_lock(impl_->lifecycle_mutex);
  if (!impl_->snapshot.linked) {
    return {ResultCode::kOk, "总线已断开"};
  }
  impl_->stop_requested = true;
  if (impl_->worker.joinable()) {
    impl_->worker.join();
  }
  const Result stopped = impl_->master->Stop();
  {
    std::lock_guard<std::mutex> lock(impl_->state_mutex);
    impl_->snapshot.linked = false;
  }
  impl_->glove.reset();
  impl_->master.reset();
  if (!stopped)
    return stopped;
  return {ResultCode::kOk, "从站已进入 PRE_OP，总线已断开。固件将保存待写入的编码器零点。"};
}

Result EncoderSession::SubmitCalibration(std::uint8_t finger, std::uint8_t encoder, std::uint32_t* request_id) {
  if (!request_id) {
    return Result::Error(ResultCode::kInvalidArgument, "request id output is null");
  }
  if (finger >= kFingerCount || encoder >= kEncodersPerFinger) {
    return Result::Error(ResultCode::kInvalidArgument, "finger must be 0..4 and encoder must be 0..9");
  }
  std::lock_guard<std::mutex> lifecycle_lock(impl_->lifecycle_mutex);
  if (!impl_->snapshot.linked) {
    return Result::Error(ResultCode::kNotLinked, "EtherCAT master is not connected");
  }
  std::lock_guard<std::mutex> lock(impl_->state_mutex);
  const auto state = impl_->pending.command.GetState();
  if (impl_->pending.request_id != 0 &&
      (state == CalibrationCommand::State::kQueued || state == CalibrationCommand::State::kSent)) {
    return Result::Error(ResultCode::kRateLimited, "a calibration command is already in progress");
  }
  Impl::PendingCommand next;
  next.request_id = ++impl_->next_request_id == 0 ? ++impl_->next_request_id : impl_->next_request_id;
  next.finger = finger;
  next.encoder = encoder;
  next.command = impl_->glove->SubmitEncoderCalibration(finger, static_cast<std::uint16_t>(1U << encoder));
  impl_->pending = std::move(next);
  *request_id = impl_->pending.request_id;
  return {};
}

std::shared_ptr<Glove> EncoderSession::GetGlove() const {
  std::lock_guard<std::mutex> lock(impl_->lifecycle_mutex);
  return impl_->glove;
}

EncoderSessionSnapshot EncoderSession::GetSnapshot() const {
  std::lock_guard<std::mutex> lock(impl_->state_mutex);
  EncoderSessionSnapshot copy = impl_->snapshot;
  copy.online_count = 0;
  for (bool ok : copy.valid) {
    copy.online_count += ok ? 1 : 0;
  }
  const Impl::PendingCommand& pending = impl_->pending;
  copy.command.request_id = pending.request_id;
  copy.command.finger = pending.finger;
  copy.command.encoder = pending.encoder;
  copy.command.active = pending.request_id != 0;
  if (pending.request_id != 0) {
    copy.command.state = pending.command.GetState();
    if (pending.command.WaitFor(std::chrono::milliseconds(0)) == std::future_status::ready) {
      copy.command.ack = pending.command.Get();
    }
  }
  return copy;
}

}  // namespace ec_glove
