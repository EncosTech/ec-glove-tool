#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <cstring>
#include <future>
#include <thread>

#include "ec_glove/pose_detector.h"
#include "ec_glove/resources.h"
#include "stream/network.h"
#include "stream/session.h"

namespace ec_glove::stream {
namespace {
constexpr double kPi = 3.14159265358979323846;

Config Enabled() {
  Config config;
  config.hands[0] = {true, "v2", "mock0", 1, {true, false, false}};
  config.hands[1] = {true, "v2", "mock0", 2, {true, false, false}};
  return config;
}

struct FakeState {
  std::atomic_int starts{0};
  std::atomic_int stops{0};
  std::atomic_int frames{0};
  std::atomic_int rate{0};
  std::atomic_bool offline{false};
  std::atomic_bool partial{false};
  std::atomic_bool emit{true};
  std::atomic_bool fail_stop{false};
  std::atomic<double> offset{0.0};
};

class FakeSource final : public Source {
public:
  explicit FakeSource(std::shared_ptr<FakeState> state) : state_(std::move(state)) {}
  ~FakeSource() override { Stop(); }
  Result Start(const Config& config, Sink sink) override {
    ++state_->starts;
    state_->rate = config.frequency;
    stop_ = false;
    worker_ = std::thread([this, config, sink] {
      std::uint64_t sequence = 0;
      while (!stop_.load()) {
        Samples samples;
        const auto time = Clock::now();
        for (std::size_t hand = 0; hand < 2; ++hand) {
          samples[hand].connected = config.hands[hand].enabled && !(hand == 1 && state_->offline.load());
          samples[hand].sequence = sequence;
          samples[hand].time = time;
          samples[hand].valid.fill(samples[hand].connected);
          samples[hand].angles.fill(state_->offset + sequence * 0.0001);
          if (state_->partial)
            samples[hand].valid[4] = false;
        }
        if (state_->emit)
          sink(samples);
        ++sequence;
        ++state_->frames;
        std::this_thread::sleep_for(std::chrono::microseconds(1000000 / config.frequency));
      }
    });
    return {};
  }
  Result Stop() override {
    stop_ = true;
    if (worker_.joinable()) {
      worker_.join();
      ++state_->stops;
      if (state_->fail_stop)
        return Result::Error(ResultCode::kTransportError, "PRE_OP failed");
    }
    return {};
  }

private:
  std::shared_ptr<FakeState> state_;
  std::atomic_bool stop_{false};
  std::thread worker_;
};

SourceFactory Factory(const std::shared_ptr<FakeState>& state) {
  return [state] { return std::make_unique<FakeSource>(state); };
}

class Listener {
public:
  explicit Listener(bool tcp = true) {
    EXPECT_EQ(net::Initialize(), 0);
    fd = socket(AF_INET, tcp ? SOCK_STREAM : SOCK_DGRAM, 0);
    EXPECT_NE(fd, net::kInvalid);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    EXPECT_EQ(bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)), 0);
    socklen_t size = sizeof(address);
    EXPECT_EQ(getsockname(fd, reinterpret_cast<sockaddr*>(&address), &size), 0);
    port = ntohs(address.sin_port);
    if (tcp) {
      EXPECT_EQ(listen(fd, 4), 0);
    }
  }
  ~Listener() { net::Close(fd); }
  net::Handle Accept() {
    pollfd item{fd, POLLIN, 0};
    if (net::Poll(&item, 3500) <= 0)
      return net::kInvalid;
    return accept(fd, nullptr, nullptr);
  }
  net::Handle fd{net::kInvalid};
  std::uint16_t port{0};
};

bool ReadBytes(net::Handle fd, std::vector<std::uint8_t>& bytes, std::size_t size) {
  const auto deadline = Clock::now() + std::chrono::seconds(3);
  while (bytes.size() < size && Clock::now() < deadline) {
    pollfd item{fd, POLLIN, 0};
    if (net::Poll(&item, 100) <= 0)
      continue;
    std::uint8_t buffer[65536];
    const auto count = recv(fd, reinterpret_cast<char*>(buffer), std::min(sizeof(buffer), size - bytes.size()), 0);
    if (count <= 0)
      return false;
    bytes.insert(bytes.end(), buffer, buffer + count);
  }
  return bytes.size() == size;
}

nlohmann::json Decode(const std::vector<std::uint8_t>& bytes) {
  EXPECT_GE(bytes.size(), 11U);
  if (bytes.size() < 11)
    return {};
  EXPECT_EQ(bytes[0], 0xEC);
  EXPECT_EQ(bytes[1], 1);
  EXPECT_EQ(bytes[8], 0x11);
  EXPECT_EQ(bytes.back(), 0xCE);
  EXPECT_EQ(bytes.size(), static_cast<std::size_t>(bytes[6] | (bytes[7] << 8)) + 10);
  std::uint8_t crc = 0;
  for (std::size_t i = 8; i < bytes.size() - 2; ++i) {
    crc ^= bytes[i];
    for (int bit = 0; bit < 8; ++bit) {
      const auto high = crc & 0x80;
      crc = static_cast<std::uint8_t>(crc * 2);
      if (high)
        crc ^= 7;
    }
  }
  EXPECT_EQ(crc, bytes[bytes.size() - 2]);
  const auto json = nlohmann::json::parse(bytes.begin() + 9, bytes.end() - 2);
  const std::uint32_t sequence = bytes[2] | (static_cast<std::uint32_t>(bytes[3]) << 8) |
                                 (static_cast<std::uint32_t>(bytes[4]) << 16) |
                                 (static_cast<std::uint32_t>(bytes[5]) << 24);
  EXPECT_EQ(json["sequence"], sequence);
  return json;
}

nlohmann::json ReadFrame(net::Handle fd) {
  std::vector<std::uint8_t> bytes;
  if (!ReadBytes(fd, bytes, 8))
    return {};
  const auto length = static_cast<std::size_t>(bytes[6] | (bytes[7] << 8));
  if (!ReadBytes(fd, bytes, length + 10))
    return {};
  return Decode(bytes);
}

TEST(StreamData, DirectionsAllFiftyChannelsAndWrap) {
  for (const auto* version : {"v1", "v2"}) {
    Reference reference{true, {true, version, "mock0", 1, {}}, {}};
    JointAngles current{};
    reference.angles.fill(kPi - 0.1);
    current.fill(-kPi + 0.1);
    const auto delta = DeltaAngles(current, reference);
    for (std::size_t i = 0; i < kEncoderCount; ++i) {
      const auto cs = i % 10;
      const bool negative =
          std::string(version) != "v1" ? cs == 3 || cs == 6 || cs == 9 : cs == 0 || cs == 1 || cs == 3 || cs == 4;
      EXPECT_NEAR(delta[i], negative ? -0.2 : 0.2, 1e-12);
    }
    for (const auto value : DeltaAngles(reference.angles, reference))
      EXPECT_EQ(value, 0.0);
  }
}

TEST(StreamData, ValidateRateTargetsAndReference) {
  auto config = Enabled();
  for (std::size_t hand = 0; hand < 2; ++hand) {
    auto removed = config;
    removed.hands[hand].glove_type = "v2_medium";
    EXPECT_FALSE(Validate(removed, {}));
  }
  for (const int rate : {1, 100, 1000}) {
    config.frequency = rate;
    EXPECT_TRUE(Validate(config, {}));
  }
  for (const int rate : {-1, 0, 1001}) {
    config.frequency = rate;
    EXPECT_FALSE(Validate(config, {}));
  }
  config.frequency = 100;
  config.hands[1].slave = 1;
  EXPECT_FALSE(Validate(config, {}));
  config.hands[1].adapter = "mock1";
  EXPECT_TRUE(Validate(config, {}));
  config.hands[0].outputs.delta = true;
  EXPECT_FALSE(Validate(config, {}));
  std::array<Reference, 2> references;
  references[0] = {true, config.hands[0], {}};
  EXPECT_TRUE(Validate(config, references));
  config.hands[0].glove_type = "v1";
  EXPECT_FALSE(Validate(config, references));
  config.hands[0].outputs.delta = false;
  config.ip = "0.0.0.0";
  EXPECT_FALSE(Validate(config, references));
  config.ip = "127.0.0.1garbage";
  EXPECT_FALSE(Validate(config, references));
}

TEST(StreamData, DeltaDirectionsMatchPublicCoreForBothVersionsAndHands) {
  for (const auto* version : {"v1", "v2"}) {
    for (const auto side : {HandSide::kLeft, HandSide::kRight}) {
      DetectorOptions options;
      options.side = side;
      ASSERT_TRUE(resources::LoadPoseInputs(version, side, options.urdf_xml, options.calibration_yaml));
      Result error;
      auto detector = PoseDetector::Create(options, &error);
      ASSERT_TRUE(detector) << error.message;
      EncoderValidity valid;
      valid.fill(true);
      Reference reference{true, {true, version, "mock0", 1, {}}, {}};
      reference.angles.fill(0.1);
      ASSERT_TRUE(detector->Update(reference.angles, valid));
      const auto zero = detector->GetCalibratedAngles();
      JointAngles angles;
      for (std::size_t i = 0; i < kEncoderCount; ++i)
        angles[i] = 0.2 + i * 0.01;
      ASSERT_TRUE(detector->Update(angles, valid));
      const auto calibrated = detector->GetCalibratedAngles();
      const auto delta = DeltaAngles(angles, reference);
      for (std::size_t i = 0; i < kEncoderCount; ++i)
        EXPECT_NEAR(delta[i], std::remainder(calibrated[i] - zero[i], 2 * kPi), 1e-12);
    }
  }
}

TEST(StreamData, NullsOrderingValidityAndFreshness) {
  Sample sample;
  sample.connected = true;
  sample.time = Clock::now();
  sample.valid.fill(true);
  for (std::size_t i = 0; i < kEncoderCount; ++i)
    sample.angles[i] = i * 0.01;
  auto config = Enabled().hands[0];
  Reference reference{true, config, {}};
  HandPose pose{};
  for (int flags = 0; flags < 8; ++flags) {
    config.outputs = {bool(flags & 1), bool(flags & 2), bool(flags & 4)};
    const auto json = HandJson(config, sample, reference, &pose, sample.time);
    EXPECT_EQ(json["angles"].is_null(), !(flags & 1));
    EXPECT_EQ(json["delta_angles"].is_null(), !(flags & 2));
    EXPECT_EQ(json["mediapipe"].is_null(), !(flags & 4));
    if (flags & 1) {
      EXPECT_DOUBLE_EQ(json["angles"][4][9], 0.49);
    }
    if (flags & 4) {
      EXPECT_EQ(json["mediapipe"].size(), 21U);
    }
  }
  sample.valid[4] = false;
  const auto partial = HandJson(config, sample, reference, &pose, sample.time);
  EXPECT_TRUE(partial["angles"][0][4].is_null());
  EXPECT_FALSE(partial["valid"][0][4]);
  EXPECT_TRUE(partial["mediapipe"].is_null());
  EXPECT_TRUE(Fresh(sample, 1, sample.time + std::chrono::seconds(2)));
  EXPECT_FALSE(Fresh(sample, 1000, sample.time + std::chrono::milliseconds(101)));
  sample.connected = false;
  const auto offline = HandJson(config, sample, reference, &pose, sample.time);
  EXPECT_TRUE(offline["angles"].is_null());
  EXPECT_TRUE(offline["delta_angles"].is_null());
  EXPECT_TRUE(offline["mediapipe"].is_null());
}

TEST(StreamSession, PreOpFailureReachesCaptureAndDisconnect) {
  const auto state = std::make_shared<FakeState>();
  Session session(Factory(state));
  const auto config = Enabled();
  std::atomic_bool cancel{false};
  state->fail_stop = true;
  EXPECT_EQ(session.Capture(0, config.hands[0], cancel).message, "PRE_OP failed");
  EXPECT_FALSE(session.GetStatus().zero_ready[0]);
  ASSERT_TRUE(session.Start(config));
  EXPECT_EQ(session.Stop().message, "PRE_OP failed");
  EXPECT_FALSE(session.GetStatus().active);
  EXPECT_TRUE(session.Stop());
  EXPECT_EQ(state->stops, 2);
}

TEST(StreamSession, CaptureLifetimeCancellationAndConfigurationChange) {
  const auto state = std::make_shared<FakeState>();
  Session session(Factory(state));
  auto config = Enabled();
  config.hands[0].outputs.delta = true;
  std::atomic_bool cancel{false};
  EXPECT_FALSE(session.Start(config));
  ASSERT_TRUE(session.Capture(0, config.hands[0], cancel));
  EXPECT_TRUE(session.GetStatus().zero_ready[0]);
  EXPECT_EQ(state->starts, state->stops);
  Listener listener;
  config.port = listener.port;
  ASSERT_TRUE(session.Start(config));
  EXPECT_FALSE(session.Capture(0, config.hands[0], cancel));
  session.Stop();
  EXPECT_TRUE(session.GetStatus().zero_ready[0]);
  config.hands[0].slave = 3;
  EXPECT_FALSE(session.Start(config));
  cancel = true;
  EXPECT_FALSE(session.Capture(0, config.hands[0], cancel));
  EXPECT_TRUE(session.GetStatus().zero_ready[0]);
  session.InvalidateReference(0);
  EXPECT_FALSE(session.GetStatus().zero_ready[0]);
}

TEST(StreamSession, SlowPoseKeepsAllOutputsOnSameSampleAndDoesNotBlockAcquisition) {
  const auto state = std::make_shared<FakeState>();
  Session session(Factory(state), [](std::size_t, const Sample& sample, HandPose& pose) {
    // Both hands together take longer than the 100 ms freshness threshold;
    // a healthy source must still produce complete, coherent low-rate frames.
    std::this_thread::sleep_for(std::chrono::milliseconds(65));
    pose.fill(sample.angles[0]);
    return Result{};
  });
  auto config = Enabled();
  config.frequency = 1000;
  config.hands[0].outputs = {true, true, true};
  config.hands[1].outputs = {true, true, true};
  std::atomic_bool cancel{false};
  ASSERT_TRUE(session.Capture(0, config.hands[0], cancel));
  ASSERT_TRUE(session.Capture(1, config.hands[1], cancel));
  Listener listener;
  config.port = listener.port;
  ASSERT_TRUE(session.Start(config));
  const auto client = listener.Accept();
  ASSERT_NE(client, net::kInvalid);
  std::uint64_t previous = 0;
  for (int frame = 0; frame < 5; ++frame) {
    const auto json = ReadFrame(client);
    ASSERT_TRUE(json.contains("left"));
    if (!json["left"]["connected"].get<bool>())
      continue;
    const auto& left = json["left"];
    const auto& right = json["right"];
    ASSERT_FALSE(left["mediapipe"].is_null());
    EXPECT_EQ(left["angles"][0][0], left["mediapipe"][0][0]);
    EXPECT_EQ(right["angles"][0][0], right["mediapipe"][0][0]);
    EXPECT_EQ(left["sample_sequence"], right["sample_sequence"]);
    EXPECT_EQ(left["timestamp_us"], right["timestamp_us"]);
    const double angle = left["angles"][0][3];
    EXPECT_NEAR(left["delta_angles"][0][3].get<double>(), -angle, 1e-9);
    EXPECT_GE(left["sample_sequence"].get<std::uint64_t>(), previous);
    previous = left["sample_sequence"];
  }
  EXPECT_GT(state->frames, 30);
  net::Close(client);
  session.Stop();
  EXPECT_EQ(state->starts, state->stops);
}

TEST(StreamSession, UdpMissingHandAndStaleSourceBecomeNull) {
  const auto state = std::make_shared<FakeState>();
  state->offline = true;
  Session session(Factory(state));
  Listener listener(false);
  auto config = Enabled();
  config.tcp = false;
  config.port = listener.port;
  ASSERT_TRUE(session.Start(config));
  bool saw_live = false;
  bool saw_stale = false;
  const auto deadline = Clock::now() + std::chrono::seconds(3);
  while (Clock::now() < deadline && !saw_stale) {
    pollfd item{listener.fd, POLLIN, 0};
    ASSERT_GT(net::Poll(&item, 1500), 0);
    std::vector<std::uint8_t> bytes(65536);
    const auto count = recv(listener.fd, reinterpret_cast<char*>(bytes.data()), bytes.size(), 0);
    ASSERT_GT(count, 0);
    bytes.resize(static_cast<std::size_t>(count));
    const auto json = Decode(bytes);
    EXPECT_TRUE(json["right"]["angles"].is_null());
    if (json["left"]["connected"].get<bool>()) {
      saw_live = true;
      state->emit = false;
    } else if (saw_live) {
      saw_stale = true;
      EXPECT_TRUE(json["left"]["angles"].is_null());
    }
  }
  EXPECT_TRUE(saw_live);
  EXPECT_TRUE(saw_stale);
  EXPECT_EQ(session.GetStatus().network, "Sending OK");
  session.Stop();
}

TEST(StreamSession, TcpReconnectUsesLatestFrameAndStopCancelsRetry) {
  const auto state = std::make_shared<FakeState>();
  Session session(Factory(state));
  Listener listener;
  auto config = Enabled();
  config.port = listener.port;
  ASSERT_TRUE(session.Start(config));
  auto client = listener.Accept();
  ASSERT_NE(client, net::kInvalid);
  const auto first = ReadFrame(client);
  ASSERT_TRUE(first.contains("sequence"));
  linger reset{1, 0};
  ASSERT_EQ(setsockopt(client, SOL_SOCKET, SO_LINGER, reinterpret_cast<const char*>(&reset), sizeof(reset)), 0);
  net::Close(client);
  client = listener.Accept();
  ASSERT_NE(client, net::kInvalid);
  const auto second = ReadFrame(client);
  ASSERT_TRUE(second.contains("sequence"));
  EXPECT_GT(second["sequence"].get<std::uint32_t>(), first["sequence"].get<std::uint32_t>());
  EXPECT_GT(state->frames, 20);
  net::Close(client);
  const auto before = Clock::now();
  session.Stop();
  EXPECT_LT(Clock::now() - before, std::chrono::milliseconds(500));
}

TEST(StreamSession, RequestedFrequencyReachesSourceAndSenderIsRateLimited) {
  for (const int frequency : {1, 100, 1000}) {
    const auto state = std::make_shared<FakeState>();
    Session session(Factory(state));
    Listener listener;
    auto config = Enabled();
    config.port = listener.port;
    config.frequency = frequency;
    const auto started = Clock::now();
    ASSERT_TRUE(session.Start(config));
    const auto client = listener.Accept();
    ASSERT_NE(client, net::kInvalid);
    for (int i = 0; i < 3; ++i) {
      const auto frame = ReadFrame(client);
      ASSERT_TRUE(frame.contains("left"));
    }
    EXPECT_EQ(state->rate, frequency);
    EXPECT_GE(std::chrono::duration<double>(Clock::now() - started).count(), 1.8 / frequency);
    net::Close(client);
    session.Stop();
  }
}

TEST(StreamNetwork, CancellationAndLargePartialTcpSendHaveBoundedLatency) {
  Listener listener;
  auto config = Enabled();
  config.port = listener.port;
  std::atomic_bool stop{false};
  Network network;
  std::string error;
  ASSERT_TRUE(network.Open(config, stop, error));
  const auto client = listener.Accept();
  ASSERT_NE(client, net::kInvalid);
  const int small = 1024;
  ASSERT_EQ(setsockopt(client, SOL_SOCKET, SO_RCVBUF, reinterpret_cast<const char*>(&small), sizeof(small)), 0);
  const std::vector<std::uint8_t> frame(16 * 1024 * 1024, 0x11);
  auto result = std::async(std::launch::async, [&] { return network.Send(frame, stop, error); });
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  const auto before = Clock::now();
  stop = true;
  ASSERT_EQ(result.wait_for(std::chrono::milliseconds(200)), std::future_status::ready);
  EXPECT_FALSE(result.get());
  EXPECT_LT(Clock::now() - before, std::chrono::milliseconds(200));
  net::Close(client);
}

}  // namespace
}  // namespace ec_glove::stream
