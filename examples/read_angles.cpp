// Native SDK example: own the SOEM master and read raw angles in radians.
#include <chrono>
#include <csignal>
#include <cstdio>
#include <thread>

#include "demo_options.h"
#include "ec_glove/glove.h"
#include "soem_master.h"

namespace {
volatile std::sig_atomic_t stopped = 0;
void Stop(int) {
  stopped = 1;
}
}  // namespace

int main(int argc, char** argv) {
  DemoOptions options;
  if (!ParseDemoOptions(argc, argv, options)) {
    DemoUsage(argv[0]);
    return 1;
  }
  if (options.help) {
    DemoUsage(argv[0]);
    return 0;
  }
  std::signal(SIGINT, Stop);
  std::signal(SIGTERM, Stop);
  auto glove = ec_glove::Glove::Create(options.side);
  ec_glove::SoemMaster master({options.interface, options.rate});
  auto result = master.Attach(options.slave, glove->GetPdoDevice());
  if (result)
    result = master.Start();
  if (!result) {
    std::fprintf(stderr, "%s\n", result.message.c_str());
    return 2;
  }
  unsigned long frame = 0;
  while (!stopped && (!options.frames || frame < options.frames)) {
    ec_glove::JointAngles angles{};
    ec_glove::EncoderValidity valid{};
    if (glove->ReadJointAngles(angles, &valid)) {
      std::printf("%s %s angles_rad:", options.glove_type.c_str(), ec_glove::SideName(options.side));
      for (std::size_t i = 0; i < angles.size(); ++i)
        std::printf("%c%.4f", valid[i] ? ' ' : '!', angles[i]);
      std::printf("\n");
      std::fflush(stdout);
      ++frame;
    }
    std::this_thread::sleep_for(std::chrono::duration<double>(1.0 / options.rate));
  }
  result = master.Stop();
  if (!result)
    std::fprintf(stderr, "%s\n", result.message.c_str());
  return result ? 0 : 3;
}
