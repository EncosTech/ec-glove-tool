#include "web/discovery_routes.h"

#include <gtest/gtest.h>

#include <atomic>
#include <cerrno>
#include <condition_variable>
#include <future>
#include <mutex>
#include <nlohmann/json.hpp>
#include <thread>

#include "web/http_common.h"

namespace ec_glove::web {
namespace {

TEST(HttpStartup, OccupiedPortHasConcreteErrorAndNoPortSharing) {
  auto owner = MakeServer();
  const int port = owner->bind_to_any_port("0.0.0.0");
  ASSERT_GT(port, 0);
  auto duplicate = MakeServer();
  const auto result = BindHttpServer(*duplicate, static_cast<std::uint16_t>(port));
  EXPECT_FALSE(result);
  EXPECT_NE(result.message.find("0.0.0.0:" + std::to_string(port)), std::string::npos);
#ifdef _WIN32
  EXPECT_TRUE(result.message.find(std::to_string(WSAEACCES)) != std::string::npos ||
              result.message.find(std::to_string(WSAEADDRINUSE)) != std::string::npos)
      << result.message;
#else
  EXPECT_NE(result.message.find("errno=" + std::to_string(EADDRINUSE)), std::string::npos);
#endif
  EXPECT_NE(result.message.find("errno="), std::string::npos);
  EXPECT_NE(result.message.find("--port"), std::string::npos);
  owner->stop();
  auto retry = MakeServer();
  EXPECT_TRUE(BindHttpServer(*retry, static_cast<std::uint16_t>(port)));
  retry->stop();
}

TEST(HttpStartup, ImmediateRestartAfterHttpConnection) {
  auto first = MakeServer();
  first->Get("/",
             [](const httplib::Request&, httplib::Response& response) { response.set_content("ok", "text/plain"); });
  const int port = first->bind_to_any_port("0.0.0.0");
  ASSERT_GT(port, 0);
  std::thread worker([&] { first->listen_after_bind(); });
  first->wait_until_ready();
  {
    httplib::Client client("127.0.0.1", port);
    const auto response = client.Get("/");
    EXPECT_TRUE(response);
    if (response) {
      EXPECT_EQ(response->status, 200);
    }
  }
  first->stop();
  worker.join();
  auto restarted = MakeServer();
  const auto result = BindHttpServer(*restarted, static_cast<std::uint16_t>(port));
  EXPECT_TRUE(result) << result.message;
  restarted->stop();
}

TEST(Discovery, ScanResponseAndValidation) {
  std::atomic_int scans{0};
  EncoderSession session(
      {"", 0, HandSide::kRight}, [&](const std::string& interface, std::vector<SoemSlaveInfo>& slaves) {
        ++scans;
        if (interface == "failed")
          return Result::Error(ResultCode::kTransportError, "simulated scan failure");
        EXPECT_EQ(interface, "mock0");
        slaves = {{1, 123, 456, "other device"}, {2, kGloveVendorId, kGloveProductCode, "right glove"}};
        return Result{};
      });
  EXPECT_FALSE(session.Connect());  // Missing target must not touch the bus.
  EXPECT_FALSE(session.Connect("mock0", 0));
  EXPECT_EQ(session.GetSnapshot().slave_id, 0);
  EXPECT_EQ(session.GetSnapshot().side, HandSide::kRight);
  EXPECT_FALSE(session.Connect("", 0, HandSide::kLeft));
  EXPECT_EQ(session.GetSnapshot().side, HandSide::kRight);
  httplib::Server server;
  RegisterDiscoveryRoutes(server, session);
  const int port = server.bind_to_any_port("127.0.0.1");
  ASSERT_GT(port, 0);
  std::thread worker([&] { server.listen_after_bind(); });
  server.wait_until_ready();
  httplib::Client client("127.0.0.1", port);
  auto scan = [&](const std::string& body, int status) {
    const auto response = client.Post("/api/slaves/scan", body, "application/json");
    EXPECT_TRUE(response);
    if (!response)
      return nlohmann::json{};
    EXPECT_EQ(response->status, status);
    return nlohmann::json::parse(response->body);
  };
  for (const std::string body :
       {"{", "{}", "{\"interface\":12}", "{\"interface\":\"\"}", "{\"interface\":\"a\\u0000b\"}"}) {
    EXPECT_FALSE(scan(body, 400)["ok"]);
  }
  EXPECT_FALSE(scan(nlohmann::json{{"interface", std::string(1024, 'a')}}.dump(), 400)["ok"]);
  EXPECT_EQ(scans, 0);
  const auto found = scan("{\"interface\":\"mock0\"}", 200);
  EXPECT_EQ(found["interface"], "mock0");
  EXPECT_EQ(found["slaves"].size(), 2);
  EXPECT_FALSE(found["slaves"][0]["is_glove"]);
  EXPECT_TRUE(found["slaves"][1]["is_glove"]);
  EXPECT_EQ(found["slaves"][1]["slave_id"], 2);
  const auto failed = scan("{\"interface\":\"failed\"}", 409);
  EXPECT_FALSE(failed["ok"]);
  EXPECT_EQ(failed["message"], "simulated scan failure");
  EXPECT_EQ(scans, 2);
  server.stop();
  worker.join();
}

TEST(Discovery, ScanAndConnectSerializeWithoutHardware) {
  std::mutex mutex;
  std::condition_variable condition;
  bool release = false;
  std::promise<void> entered;
  EncoderSession session({"", 0, HandSide::kLeft}, [&](const std::string&, std::vector<SoemSlaveInfo>&) {
    entered.set_value();
    std::unique_lock<std::mutex> lock(mutex);
    condition.wait(lock, [&] { return release; });
    return Result{};
  });
  auto scan = std::async(std::launch::async, [&] {
    std::vector<SoemSlaveInfo> slaves;
    return session.ScanSlaves("mock0", slaves);
  });
  entered.get_future().wait();
  auto connect = std::async(std::launch::async, [&] { return session.Connect(); });
  EXPECT_EQ(connect.wait_for(std::chrono::milliseconds(30)), std::future_status::timeout);
  {
    std::lock_guard<std::mutex> lock(mutex);
    release = true;
  }
  condition.notify_one();
  EXPECT_TRUE(scan.get());
  EXPECT_FALSE(connect.get());  // Still no selected target; no raw socket is opened.
}

}  // namespace
}  // namespace ec_glove::web
