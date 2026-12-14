#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "ec_glove/types.h"

namespace ec_glove::stream {

using Clock = std::chrono::steady_clock;

struct Outputs {
  bool angles{false};
  bool delta{false};
  bool mediapipe{false};
};

struct HandConfig {
  bool enabled{false};
  std::string glove_type{"v2"};
  std::string adapter;
  std::uint16_t slave{0};
  Outputs outputs;
};

struct Config {
  std::array<HandConfig, 2> hands;
  std::string ip{"127.0.0.1"};
  std::uint16_t port{8080};
  bool tcp{true};
  int frequency{100};
};

struct Sample {
  bool connected{false};
  JointAngles angles{};
  EncoderValidity valid{};
  std::uint64_t sequence{0};
  Clock::time_point time{};
  std::string error;
};
using Samples = std::array<Sample, 2>;

struct Reference {
  bool ready{false};
  HandConfig target;
  JointAngles angles{};
};

bool SameTarget(const HandConfig& a, const HandConfig& b);
bool AllValid(const Sample& sample);
bool Fresh(const Sample& sample, int frequency, Clock::time_point now);
JointAngles DeltaAngles(const JointAngles& angles, const Reference& reference);
Result Validate(const Config& config, const std::array<Reference, 2>& references);
nlohmann::json HandJson(const HandConfig& config, const Sample& sample, const Reference& reference,
                        const HandPose* pose, Clock::time_point epoch);
std::vector<std::uint8_t> EncodeFrame(const nlohmann::json& document, std::uint32_t sequence);

}  // namespace ec_glove::stream
