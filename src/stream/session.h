#pragma once

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>

#include "stream/source.h"

namespace ec_glove::stream {

struct Status {
  bool active{false};
  std::string network{"Disconnected"};
  std::array<std::string, 2> hands{{"Disconnected", "Disconnected"}};
  std::array<bool, 2> zero_ready{};
  double actual_frequency{0.0};
};

class Session final {
public:
  using PoseFunction = std::function<Result(std::size_t hand, const Sample& sample, HandPose& pose)>;
  explicit Session(SourceFactory factory = MakeSoemSource, PoseFunction pose = {});
  ~Session();
  Result Start(const Config& config);
  Result Stop();
  Result Capture(std::size_t hand, const HandConfig& config, const std::atomic_bool& cancel);
  void InvalidateReference(std::size_t hand);
  Status GetStatus() const;

private:
  void Collect();
  void Process();
  void Send();
  bool Pause(std::chrono::milliseconds duration);
  void NetworkStatus(const std::string& message);

  SourceFactory factory_;
  PoseFunction pose_function_;
  const Clock::time_point epoch_{Clock::now()};
  Config config_;
  std::array<Reference, 2> references_;
  std::atomic_bool stop_{true};
  mutable std::mutex mutex_;
  std::condition_variable changed_;
  Status status_;
  Samples samples_;
  std::uint64_t generation_{0};
  std::vector<std::uint8_t> frame_;
  std::uint64_t frame_generation_{0};
  Clock::time_point frame_time_{};
  std::uint32_t sequence_{0};
  Result stop_result_;  // Written by Collect and read after joining the collector.
  std::thread collector_;
  std::thread processor_;
  std::thread sender_;
};

}  // namespace ec_glove::stream
