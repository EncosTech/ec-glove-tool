// Read-only encoder range diagnostics. No calibration requests are submitted.
#include <chrono>
#include <csignal>
#include <cstdio>
#include <mutex>
#include <thread>

#include "cli_args.h"
#include "ec_glove/glove.h"
#include "encoder_check.h"
#include "soem_master.h"
#include "terminal.h"

namespace ec_glove::app {
namespace {
volatile std::sig_atomic_t stop_requested = 0;
extern "C" void StopCheck(int) {
  stop_requested = 1;
}
void Usage() {
  std::fprintf(stderr,
               "usage: ec-glove-tool check <static|dynamic> <interface> --slave N\n"
               "  --slave  EtherCAT slave position (1-based, required)\n"
               "  static:  range > 5 deg is red; dynamic: range <= 5 deg is red\n"
               "  SPI 0-4, Cs 0-9; raw angles, continuously unwrapped across zero\n"
               "  Target sampling: 1000 Hz; display: 10 Hz. Ctrl+C prints results.\n");
}
void Display(const check::Statistics& stats, check::Mode mode, const std::string& interface, std::uint16_t slave,
             double elapsed, bool terminal) {
  if (terminal)
    std::printf("\033[H\033[J");
  std::printf("Encoder check %s | %s slave %u | %.1f s | threshold 5 deg\n",
              mode == check::Mode::kStatic ? "static" : "dynamic", interface.c_str(), slave, elapsed);
  std::printf("Min / Max / Range (deg), SPI 0-4 / Cs 0-9 | Ctrl+C to stop\n");
  // Two encoders per row: fits a conventional 80-column terminal.
  for (std::size_t i = 0; i < stats.channels.size(); ++i) {
    const auto& c = stats.channels[i];
    const char* color = !c.seen || !c.online ? "\033[33m" : c.Failed(mode) ? "\033[31m" : "\033[32m";
    if (terminal)
      std::printf("%s", color);
    std::printf("SPI %zu Cs %zu ", i / kEncodersPerFinger, i % kEncodersPerFinger);
    if (!c.seen) {
      std::printf("%-25s", "NO DATA");
    } else {
      std::printf("%7.2f/%7.2f/%6.2f%s", c.minimum, c.maximum, c.Range(), c.online ? " " : "!");
    }
    if (terminal)
      std::printf("\033[0m");
    std::printf("%s", i % 2 == 0 ? "  " : "\n");
  }
  std::printf("! = offline; retained valid statistics. Sampling target 1000 Hz.\n");
  std::fflush(stdout);
}
}  // namespace

int RunCheck(Args args) {
  if (args.TakeFlag("--help") || args.TakeFlag("-h")) {
    Usage();
    return 0;
  }
  // Consume named options first so their values cannot become positionals.
  const auto slave_text = args.Take("--slave");
  const auto mode_text = args.TakePositional();
  const auto interface = args.TakePositional();
  const auto slave = ParseSlaveId(slave_text.value_or(""));
  if (!mode_text || (*mode_text != "static" && *mode_text != "dynamic") || !interface || !slave || !args.Empty()) {
    Usage();
    return 1;
  }
  const auto mode = *mode_text == "static" ? check::Mode::kStatic : check::Mode::kDynamic;
  stop_requested = 0;
  const auto old_int = std::signal(SIGINT, StopCheck);
  const auto old_term = std::signal(SIGTERM, StopCheck);
  struct RestoreSignals {
    decltype(old_int) interrupt;
    decltype(old_term) terminate;
    ~RestoreSignals() {
      std::signal(SIGINT, interrupt);
      std::signal(SIGTERM, terminate);
    }
  } restore{old_int, old_term};

  auto glove = Glove::Create(HandSide::kLeft);  // Raw encoder reads have no side convention.
  check::Statistics statistics;
  std::mutex mutex;
  std::chrono::steady_clock::time_point first_cycle, last_cycle;
  SoemMaster master(SoemMasterOptions{*interface, 1000.0});
  auto result = master.Attach(*slave, glove->GetPdoDevice());
  if (result) {
    result = master.SetCycleCallback([&](std::uint64_t, bool valid_cycle) {
      last_cycle = std::chrono::steady_clock::now();
      if (first_cycle == std::chrono::steady_clock::time_point{})
        first_cycle = last_cycle;
      EncoderValues values{};
      EncoderValidity valid{};
      const auto read = glove->ReadEncoderValues(values, &valid);
      std::lock_guard<std::mutex> lock(mutex);
      statistics.Update(values, valid, valid_cycle && static_cast<bool>(read));
    });
  }
  if (result)
    result = master.Start();
  if (!result) {
    std::fprintf(stderr, "check start failed: %s\n", result.message.c_str());
    return 2;
  }
  const bool terminal = IsTerminal(stdout);
  const auto start = std::chrono::steady_clock::now();
  auto next_display = start;
  int exit_code = 0;
  while (!stop_requested) {
    if (!master.IsRunning() || !master.ThreadError().empty()) {
      std::fprintf(stderr, "bus stopped: %s\n", master.ThreadError().c_str());
      exit_code = 2;
      break;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now >= next_display) {
      check::Statistics snapshot;
      {
        std::lock_guard<std::mutex> lock(mutex);
        snapshot = statistics;
      }
      Display(snapshot, mode, *interface, *slave, std::chrono::duration<double>(now - start).count(), terminal);
      next_display = now + std::chrono::milliseconds(terminal ? 100 : 1000);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  if (const auto stopped = master.Stop(); !stopped) {
    std::fprintf(stderr, "master stop failed: %s\n", stopped.message.c_str());
    exit_code = 2;
  }
  Display(statistics, mode, *interface, *slave,
          std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(), terminal);
  std::printf("%s", statistics.Summary(mode).c_str());
  const auto bus = master.GetStats();
  if (bus.cycles > 1) {
    const auto elapsed_us = std::chrono::duration<double, std::micro>(last_cycle - first_cycle).count();
    std::printf("Measured mean period %.1f us over %llu cycles, %llu no-frame, %llu short-WKC\n",
                elapsed_us / (bus.cycles - 1), static_cast<unsigned long long>(bus.cycles),
                static_cast<unsigned long long>(bus.rx_no_frame), static_cast<unsigned long long>(bus.wkc_short));
  }
  return exit_code;
}
}  // namespace ec_glove::app
