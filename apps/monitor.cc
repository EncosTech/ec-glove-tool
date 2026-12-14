// `monitor` subcommand: stream joint angles from one glove to stdout.
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>

#include "cli_args.h"
#include "ec_glove/glove.h"
#include "soem_master.h"

namespace ec_glove::app {
namespace {

std::atomic_bool g_stop_requested{false};
extern "C" void RequestStop(int) {
  g_stop_requested = true;
}

void PrintUsage() {
  std::fprintf(stderr,
               "usage: ec-glove-tool monitor <ethernet-interface> --slave N [--side left|right] [--rate HZ]\n"
               "  --slave   slave position from `ec-glove-tool scan` (1-based)\n"
               "  --side    hand side for angle sign conventions (default: left)\n"
               "  --rate    print rate in Hz (default: 100)\n");
}

}  // namespace

int RunMonitor(Args args) {
  if (args.TakeFlag("--help")) {
    PrintUsage();
    return 0;
  }
  const auto interface = args.TakePositional();
  const auto slave_text = args.Take("--slave");
  const auto side_text = args.Take("--side").value_or("left");
  const auto rate_text = args.Take("--rate").value_or("100");
  if (!interface || !slave_text || !args.Empty()) {
    PrintUsage();
    return 1;
  }
  const auto slave_id = ParseSlaveId(*slave_text);
  const auto rate = ParsePositive(rate_text);
  if (!slave_id || !rate) {
    PrintUsage();
    return 1;
  }
  HandSide side;
  if (side_text == "left") {
    side = HandSide::kLeft;
  } else if (side_text == "right") {
    side = HandSide::kRight;
  } else {
    PrintUsage();
    return 1;
  }

  std::signal(SIGINT, RequestStop);
  std::signal(SIGTERM, RequestStop);
#ifdef _WIN32
  std::signal(SIGBREAK, RequestStop);
#endif

  std::unique_ptr<Glove> glove = Glove::Create(side);
  SoemMaster master(SoemMasterOptions{*interface, 100.0});
  if (const Result attached = master.Attach(*slave_id, glove->GetPdoDevice()); !attached) {
    std::fprintf(stderr, "attach failed: %s\n", attached.message.c_str());
    return 2;
  }
  if (const Result started = master.Start(); !started) {
    std::fprintf(stderr, "master start failed: %s\n", started.message.c_str());
    return 2;
  }

  std::printf("slave %u (%s hand) is OPERATIONAL; streaming joint angles. Ctrl-C to stop.\n", *slave_id,
              SideName(side));

  const auto period =
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(1.0 / *rate));
  const auto first_sample_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  bool linked_once = false;
  while (!g_stop_requested.load(std::memory_order_relaxed)) {
    JointAngles angles{};
    EncoderValidity valid{};
    const Result read = glove->ReadJointAngles(angles, &valid);
    if (!read) {
      // The glove needs a few bus cycles to deliver the first sample.
      if (!linked_once && read.code == ResultCode::kNotLinked &&
          std::chrono::steady_clock::now() < first_sample_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        continue;
      }
      std::fprintf(stderr, "read failed: %s\n", read.message.c_str());
      break;
    }
    linked_once = true;
    std::printf("angles_rad:");
    for (std::size_t i = 0; i < angles.size(); ++i) {
      std::printf("%c%.4f", valid[i] ? ' ' : '!', angles[i]);
    }
    std::printf("\n");
    std::fflush(stdout);
    std::this_thread::sleep_for(period);
  }

  if (const std::string error = master.ThreadError(); !error.empty()) {
    std::fprintf(stderr, "%s\n", error.c_str());
  }
  const SoemBusStats stats = master.GetStats();
  std::printf("bus: %llu cycles, %llu no-frame, %llu short-WKC (expected %d, last %d)\n",
              static_cast<unsigned long long>(stats.cycles), static_cast<unsigned long long>(stats.rx_no_frame),
              static_cast<unsigned long long>(stats.wkc_short), stats.expected_wkc, stats.last_wkc);
  if (const Result stopped = master.Stop(); !stopped) {
    std::fprintf(stderr, "master stop failed: %s\n", stopped.message.c_str());
    return 3;
  }
  return 0;
}

}  // namespace ec_glove::app
