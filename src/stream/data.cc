#include "stream/data.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "ec_glove/glove_model.h"
#include "socket_platform.h"
#include "soem_master.h"

namespace ec_glove::stream {
namespace {
constexpr double kPi = 3.14159265358979323846;

nlohmann::json Matrix(const JointAngles& angles, const EncoderValidity& valid) {
  auto rows = nlohmann::json::array();
  for (std::size_t finger = 0; finger < kFingerCount; ++finger) {
    auto row = nlohmann::json::array();
    for (std::size_t cs = 0; cs < kEncodersPerFinger; ++cs) {
      const auto i = finger * kEncodersPerFinger + cs;
      row.push_back(valid[i] && std::isfinite(angles[i]) ? nlohmann::json(angles[i]) : nlohmann::json(nullptr));
    }
    rows.push_back(std::move(row));
  }
  return rows;
}
}  // namespace

bool SameTarget(const HandConfig& a, const HandConfig& b) {
  return a.adapter == b.adapter && a.slave == b.slave && a.glove_type == b.glove_type;
}

bool AllValid(const Sample& sample) {
  return sample.connected && std::all_of(sample.valid.begin(), sample.valid.end(), [](bool value) { return value; }) &&
         std::all_of(sample.angles.begin(), sample.angles.end(), [](double value) { return std::isfinite(value); });
}

bool Fresh(const Sample& sample, int frequency, Clock::time_point now) {
  return sample.connected && sample.time != Clock::time_point{} && now >= sample.time &&
         now - sample.time <=
             std::max(std::chrono::duration<double>(0.1), std::chrono::duration<double>(3.0 / frequency));
}

JointAngles DeltaAngles(const JointAngles& angles, const Reference& reference) {
  JointAngles result{};
  for (std::size_t i = 0; i < kEncoderCount; ++i) {
    const auto cs = i % kEncodersPerFinger;
    const bool negative = IsV2Family(reference.target.glove_type) ? (cs == 3 || cs == 6 || cs == 9)
                                                                  : (cs == 0 || cs == 1 || cs == 3 || cs == 4);
    result[i] = std::remainder((negative ? -1.0 : 1.0) * (angles[i] - reference.angles[i]), 2.0 * kPi);
  }
  return result;
}

Result Validate(const Config& config, const std::array<Reference, 2>& references) {
  const auto fail = [](const std::string& reason) { return Result::Error(ResultCode::kInvalidArgument, reason); };
  in_addr address{};
  if (config.frequency < 1 || config.frequency > 1000)
    return fail("Frequency must be 1–1000 Hz");
  if (config.port == 0 || inet_pton(AF_INET, config.ip.c_str(), &address) != 1 || address.s_addr == INADDR_ANY)
    return fail("Enter a valid target IPv4 and port (the target cannot be 0.0.0.0)");
  bool enabled = false;
  for (std::size_t hand = 0; hand < config.hands.size(); ++hand) {
    const auto& item = config.hands[hand];
    if (!item.enabled)
      continue;
    enabled = true;
    const auto prefix = hand == 0 ? "Left hand: " : "Right hand: ";
    if (!SupportsHand(item.glove_type, hand == 0 ? HandSide::kLeft : HandSide::kRight) ||
        !ValidInterfaceName(item.adapter) || item.slave == 0)
      return fail(prefix + std::string("Select a version, adapter and slave"));
    if (item.outputs.delta && (!references[hand].ready || !SameTarget(item, references[hand].target)))
      return fail(prefix + std::string("Capture a zero pose for this device before enabling relative angles"));
  }
  if (!enabled)
    return fail("Enable at least one glove");
  if (config.hands[0].enabled && config.hands[1].enabled && config.hands[0].adapter == config.hands[1].adapter &&
      config.hands[0].slave == config.hands[1].slave)
    return fail("Left and right hands cannot use the same adapter/slave");
  return {};
}

nlohmann::json HandJson(const HandConfig& config, const Sample& sample, const Reference& reference,
                        const HandPose* pose, Clock::time_point epoch) {
  const bool online = config.enabled && sample.connected;
  auto valid = nlohmann::json::array();
  for (std::size_t finger = 0; finger < kFingerCount; ++finger) {
    auto row = nlohmann::json::array();
    for (std::size_t cs = 0; cs < kEncodersPerFinger; ++cs) {
      const auto i = finger * kEncodersPerFinger + cs;
      row.push_back(online && sample.valid[i] && std::isfinite(sample.angles[i]));
    }
    valid.push_back(std::move(row));
  }
  nlohmann::json result{{"enabled", config.enabled},
                        {"connected", online},
                        {"glove_type", config.glove_type},
                        {"sample_sequence", sample.sequence},
                        {"timestamp_us", nullptr},
                        {"valid", valid},
                        {"angles", nullptr},
                        {"delta_angles", nullptr},
                        {"mediapipe", nullptr}};
  if (sample.time != Clock::time_point{})
    result["timestamp_us"] = std::chrono::duration_cast<std::chrono::microseconds>(sample.time - epoch).count();
  if (!online)
    return result;
  if (config.outputs.angles)
    result["angles"] = Matrix(sample.angles, sample.valid);
  if (config.outputs.delta && reference.ready && SameTarget(config, reference.target))
    result["delta_angles"] = Matrix(DeltaAngles(sample.angles, reference), sample.valid);
  if (config.outputs.mediapipe && pose && AllValid(sample)) {
    auto points = nlohmann::json::array();
    for (std::size_t point = 0; point < kPoseLandmarkCount; ++point)
      points.push_back({(*pose)[3 * point], (*pose)[3 * point + 1], (*pose)[3 * point + 2]});
    result["mediapipe"] = std::move(points);
  }
  return result;
}

std::vector<std::uint8_t> EncodeFrame(const nlohmann::json& document, std::uint32_t sequence) {
  const std::string json = document.dump();
  const std::size_t length = json.size() + 1;
  if (length > 65535)
    throw std::length_error("glove payload exceeds 65535 bytes");
  std::vector<std::uint8_t> bytes{0xEC, 1};
  for (unsigned int shift = 0; shift < 32; shift += 8)
    bytes.push_back(static_cast<std::uint8_t>(sequence >> shift));
  bytes.push_back(static_cast<std::uint8_t>(length));
  bytes.push_back(static_cast<std::uint8_t>(length >> 8));
  bytes.push_back(0x11);
  bytes.insert(bytes.end(), json.begin(), json.end());
  std::uint8_t crc = 0;
  for (std::size_t i = 8; i < bytes.size(); ++i) {
    crc ^= bytes[i];
    for (int bit = 0; bit < 8; ++bit)
      crc = static_cast<std::uint8_t>((crc & 0x80U) ? (crc << 1U) ^ 0x07U : crc << 1U);
  }
  bytes.push_back(crc);
  bytes.push_back(0xCE);
  return bytes;
}

}  // namespace ec_glove::stream
