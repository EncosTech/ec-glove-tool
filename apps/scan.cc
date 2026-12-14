// `scan` subcommand: list EtherCAT slaves on an interface and flag the gloves.
#include <csignal>
#include <cstdio>
#include <string>
#include <vector>

#include "cli_args.h"
#include "soem_master.h"

namespace ec_glove::app {
namespace {
volatile std::sig_atomic_t scan_signal = 0;
extern "C" void InterruptScan(int signal) {
  scan_signal = signal;
}
}  // namespace

int RunScan(Args args) {
  if (args.TakeFlag("--help")) {
    std::printf("usage: ec-glove-tool scan <ethernet-interface> | --interfaces\n");
    return 0;
  }
  if (args.TakeFlag("--interfaces")) {
    if (!args.Empty()) {
      std::fprintf(stderr, "scan --interfaces does not take an adapter name\n");
      return 1;
    }
    for (const auto& adapter : SoemMaster::ListInterfaces())
      std::printf("%s\t%s\n", adapter.name.c_str(), adapter.description.c_str());
    return 0;
  }
  const auto interface = args.TakePositional();
  if (!interface || !args.Empty()) {
    std::fprintf(stderr, "usage: ec-glove-tool scan <ethernet-interface> | --interfaces\n");
    return 1;
  }

  std::vector<SoemSlaveInfo> slaves;
  // SOEM discovery is synchronous. Let it return the slaves to PRE_OP before exiting.
  scan_signal = 0;
  std::signal(SIGINT, InterruptScan);
  std::signal(SIGTERM, InterruptScan);
#ifdef _WIN32
  std::signal(SIGBREAK, InterruptScan);
#endif
  const Result result = SoemMaster::Scan(*interface, slaves);
  if (!result) {
    std::fprintf(stderr, "scan failed: %s\n", result.message.c_str());
    return 2;
  }
  if (scan_signal)
    return 128 + scan_signal;
  std::printf("Detected %zu EtherCAT slave(s) on %s\n", slaves.size(), interface->c_str());
  for (const SoemSlaveInfo& slave : slaves) {
    std::printf("slave %u: vendor=0x%06x product=0x%06x name=%s", slave.slave_id, slave.vendor_id, slave.product_code,
                slave.name.c_str());
    if (IsGloveSlave(slave)) {
      std::printf("  [EcDex glove -> monitor/calibrate with --slave %u]", slave.slave_id);
    }
    std::printf("\n");
  }
  return 0;
}

}  // namespace ec_glove::app
