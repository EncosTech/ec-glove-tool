#include "stream/session.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <utility>

#include "ec_glove/pose_detector.h"
#include "ec_glove/resources.h"
#include "stream/network.h"

namespace ec_glove::stream {

Session::Session(SourceFactory factory, PoseFunction pose)
    : factory_(std::move(factory)), pose_function_(std::move(pose)) {
}
Session::~Session() {
  Stop();
}

Status Session::GetStatus() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return status_;
}

void Session::InvalidateReference(std::size_t hand) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!status_.active && hand < references_.size()) {
    references_[hand] = {};
    status_.zero_ready[hand] = false;
  }
}

Result Session::Capture(std::size_t hand, const HandConfig& config, const std::atomic_bool& cancel) {
  if (hand >= references_.size())
    return Result::Error(ResultCode::kInvalidArgument, "Invalid hand side");
  if (GetStatus().active)
    return Result::Error(ResultCode::kInvalidArgument, "Cannot capture zero while connected");
  Config capture;
  capture.hands[hand] = config;
  capture.hands[hand].outputs = {};
  capture.frequency = 100;
  if (const auto check = Validate(capture, {}); !check)
    return check;
  auto source = factory_();
  std::mutex mutex;
  std::condition_variable arrived;
  Sample sample;
  std::string error;
  const auto deadline = Clock::now() + std::chrono::seconds(3);
  const auto started = source->Start(capture, [&](const Samples& values) {
    std::lock_guard<std::mutex> lock(mutex);
    error = values[hand].error;
    if (!AllValid(sample) && AllValid(values[hand]))
      sample = values[hand];
    arrived.notify_all();
  });
  {
    std::unique_lock<std::mutex> lock(mutex);
    while (started && !AllValid(sample) && !cancel.load() && Clock::now() < deadline)
      arrived.wait_for(lock, std::chrono::milliseconds(50));
  }
  const Result stopped = source->Stop();
  if (!started)
    return started;
  if (!stopped)
    return stopped;
  if (cancel.load())
    return Result::Error(ResultCode::kTimeout, "Zero capture canceled");
  if (!AllValid(sample))
    return Result::Error(ResultCode::kInsufficientSamples,
                         "Zero capture failed: all 50 channels must be valid. " + error);
  std::lock_guard<std::mutex> lock(mutex_);
  references_[hand] = {true, config, sample.angles};
  status_.zero_ready[hand] = true;
  return {};
}

Result Session::Start(const Config& config) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (status_.active)
      return Result::Error(ResultCode::kInvalidArgument, "The client is already running");
    if (const auto check = Validate(config, references_); !check)
      return check;
    config_ = config;
    samples_ = {};
    frame_.clear();
    generation_ = frame_generation_ = 0;
    status_.active = true;
    status_.actual_frequency = 0;
    status_.network = "Connecting";
    status_.hands = {{"Disabled", "Disabled"}};
    for (std::size_t hand = 0; hand < 2; ++hand)
      if (config.hands[hand].enabled)
        status_.hands[hand] = "Waiting for device";
    stop_ = false;
  }
  try {
    collector_ = std::thread([this] { Collect(); });
    processor_ = std::thread([this] { Process(); });
    sender_ = std::thread([this] { Send(); });
  } catch (const std::exception& error) {
    Stop();
    return Result::Error(ResultCode::kTransportError, error.what());
  }
  return {};
}

Result Session::Stop() {
  stop_ = true;
  changed_.notify_all();
  for (auto* worker : {&collector_, &processor_, &sender_})
    if (worker->joinable())
      worker->join();
  std::lock_guard<std::mutex> lock(mutex_);
  status_.active = false;
  status_.network = "Disconnected";
  status_.hands = {{"Disconnected", "Disconnected"}};
  status_.actual_frequency = 0;
  return std::exchange(stop_result_, Result{});
}

bool Session::Pause(std::chrono::milliseconds duration) {
  std::unique_lock<std::mutex> lock(mutex_);
  return changed_.wait_for(lock, duration, [this] { return stop_.load(); });
}

void Session::NetworkStatus(const std::string& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  status_.network = message;
}

void Session::Collect() {
  try {
    auto source = factory_();
    const auto started = source->Start(config_, [this](const Samples& samples) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        samples_ = samples;
        ++generation_;
      }
      changed_.notify_all();
    });
    if (!started) {
      std::lock_guard<std::mutex> lock(mutex_);
      for (auto& sample : samples_)
        sample.error = started.message;
    }
    while (!Pause(std::chrono::milliseconds(100))) {
    }
    stop_result_ = source->Stop();
  } catch (const std::exception& error) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& sample : samples_)
      sample.error = error.what();
  }
}

void Session::Process() {
  try {
    std::array<std::unique_ptr<PoseDetector>, 2> detectors;
    std::array<std::string, 2> pose_errors;
    for (std::size_t hand = 0; hand < 2; ++hand) {
      const auto& item = config_.hands[hand];
      if (!item.enabled || !item.outputs.mediapipe || pose_function_)
        continue;
      DetectorOptions options;
      options.side = hand == 0 ? HandSide::kLeft : HandSide::kRight;
      Result result =
          resources::LoadPoseInputs(item.glove_type, options.side, options.urdf_xml, options.calibration_yaml);
      if (result)
        detectors[hand] = PoseDetector::Create(options, &result);
      if (!result || !detectors[hand] || !detectors[hand]->IsSkeletonReady()) {
        pose_errors[hand] = result ? "MediaPipe pose calibration is incomplete" : "MediaPipe: " + result.message;
        detectors[hand].reset();
      }
    }
    const auto period =
        std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / config_.frequency));
    auto next = Clock::now();
    std::uint64_t processed = 0;
    std::array<bool, 2> previously_online{};
    bool first = true;
    while (!stop_.load()) {
      Samples samples;
      std::uint64_t generation;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        // A bounded poll also detects stale samples when a bus worker dies.
        changed_.wait_until(lock, next, [this] { return stop_.load(); });
        if (stop_.load())
          break;
        samples = samples_;
        generation = generation_;
      }
      const auto now = Clock::now();
      bool online_changed = false;
      for (std::size_t hand = 0; hand < 2; ++hand) {
        samples[hand].connected = config_.hands[hand].enabled && Fresh(samples[hand], config_.frequency, now);
        if (config_.hands[hand].enabled && !samples[hand].connected && samples[hand].error.empty())
          samples[hand].error = "Waiting for device or sample timeout";
        online_changed |= previously_online[hand] != samples[hand].connected;
        previously_online[hand] = samples[hand].connected;
      }
      const bool anyone_online = samples[0].connected || samples[1].connected;
      // Status-only offline frames continue at the target rate. Live poses
      // are never repeated merely to inflate the reported send frequency.
      if (first || generation != processed || online_changed || !anyone_online) {
        first = false;
        processed = generation;
        auto document = nlohmann::json{
            {"version", 1},
            {"sequence", sequence_},
            {"timestamp_us", std::chrono::duration_cast<std::chrono::microseconds>(now - epoch_).count()}};
        std::array<std::string, 2> descriptions;
        for (std::size_t hand = 0; hand < 2; ++hand) {
          const auto& sample = samples[hand];
          const auto& item = config_.hands[hand];
          HandPose pose{};
          const HandPose* pose_ptr = nullptr;
          // Each enabled output below is derived from this exact sample.
          if (item.outputs.mediapipe && sample.connected && AllValid(sample)) {
            const bool computed = pose_function_
                                      ? pose_function_(hand, sample, pose).Ok()
                                      : detectors[hand] && detectors[hand]->Update(sample.angles, sample.valid) &&
                                            detectors[hand]->GetPose(pose);
            if (computed && std::all_of(pose.begin(), pose.end(), [](double value) { return std::isfinite(value); }))
              pose_ptr = &pose;
          }
          document[hand == 0 ? "left" : "right"] = HandJson(item, sample, references_[hand], pose_ptr, epoch_);
          const auto valid = std::count(sample.valid.begin(), sample.valid.end(), true);
          descriptions[hand] = !item.enabled      ? "Disabled"
                               : sample.connected ? "Online " + std::to_string(valid) + "/50"
                                                  : "Offline: " + sample.error;
          if (!pose_errors[hand].empty())
            descriptions[hand] += "; " + pose_errors[hand];
        }
        // A long FK computation may exceed the sampling period. Its outputs
        // remain one coherent historical sample, but must not resurrect a bus
        // which has stopped producing valid data while FK was running.
        {
          std::lock_guard<std::mutex> lock(mutex_);
          for (std::size_t hand = 0; hand < 2; ++hand) {
            if (samples[hand].connected && !Fresh(samples_[hand], config_.frequency, Clock::now())) {
              samples[hand].connected = false;
              document[hand == 0 ? "left" : "right"] =
                  HandJson(config_.hands[hand], samples[hand], references_[hand], nullptr, epoch_);
              descriptions[hand] = "Offline: device data was lost during processing";
            }
          }
        }
        auto encoded = EncodeFrame(document, sequence_++);
        {
          std::lock_guard<std::mutex> lock(mutex_);
          status_.hands = std::move(descriptions);
          frame_ = std::move(encoded);
          // Queue age starts when the complete frame is ready. Slow FK must
          // reduce the actual rate, rather than discard every completed pose.
          frame_time_ = Clock::now();
          ++frame_generation_;
        }
        changed_.notify_all();
      }
      next = std::max(next + period, Clock::now());
    }
  } catch (const std::exception& error) {
    // Keep network/status alive, but never retain a pose after processing fails.
    std::lock_guard<std::mutex> lock(mutex_);
    frame_.clear();
    status_.hands = {
        {std::string("Processing error: ") + error.what(), std::string("Processing error: ") + error.what()}};
  }
}

void Session::Send() {
  try {
    Network network;
    bool open = false;
    std::uint64_t sent_generation = 0;
    std::uint64_t count = 0;
    auto measured = Clock::now();
    auto next_send = Clock::now();
    const auto period =
        std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / config_.frequency));
    while (!stop_.load()) {
      if (!open) {
        std::string error;
        NetworkStatus(config_.tcp ? "Connecting" : "Preparing to send");
        open = network.Open(config_, stop_, error);
        if (!open) {
          NetworkStatus("Error: " + error + "; reconnecting in 1 s");
          {
            std::lock_guard<std::mutex> lock(mutex_);
            status_.actual_frequency = 0;
          }
          if (Pause(std::chrono::seconds(1)))
            break;
          continue;
        }
        if (config_.tcp)
          NetworkStatus("Connected");
        measured = Clock::now();
        count = 0;
      }
      std::vector<std::uint8_t> frame;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        changed_.wait_for(lock, std::chrono::milliseconds(10), [this, sent_generation] {
          return stop_.load() || (!frame_.empty() && frame_generation_ != sent_generation);
        });
        if (stop_.load())
          break;
        if (Clock::now() < next_send)
          changed_.wait_until(lock, next_send, [this] { return stop_.load(); });
        if (stop_.load())
          break;
        const auto now = Clock::now();
        if (!frame_.empty() && frame_generation_ != sent_generation &&
            now - frame_time_ <=
                std::max(std::chrono::duration<double>(0.1), std::chrono::duration<double>(3.0 / config_.frequency))) {
          frame = frame_;
          sent_generation = frame_generation_;
        }
      }
      if (!frame.empty()) {
        std::string error;
        const bool sent = network.Send(frame, stop_, error);
        next_send = Clock::now() + period;
        if (sent) {
          ++count;
          NetworkStatus(config_.tcp ? "Connected" : "Sending OK");
        } else {
          NetworkStatus("Error: " + error + (config_.tcp ? "; reconnecting in 1 s" : ""));
          network.Close();
          open = false;
          if (Pause(std::chrono::seconds(1)))
            break;
        }
      }
      const auto elapsed = std::chrono::duration<double>(Clock::now() - measured).count();
      if (elapsed >= 1.0) {
        std::lock_guard<std::mutex> lock(mutex_);
        status_.actual_frequency = count / elapsed;
        count = 0;
        measured = Clock::now();
      }
    }
  } catch (const std::exception& error) {
    NetworkStatus(std::string("Network error: ") + error.what());
  }
}

}  // namespace ec_glove::stream
