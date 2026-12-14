// ec-glove-tool: single binary with subcommands.
//
//   ec-glove-tool scan <interface>
//   ec-glove-tool monitor <interface> --slave N [--side left|right] [--rate HZ]
//   ec-glove-tool stream
//   ec-glove-tool calibrate-encoder [interface] [--slave N] [--port PORT]
//   ec-glove-tool calibrate-pose [interface] [--slave N] [--side SIDE] [--port PORT]
#include <cstdio>
#include <cstring>
#ifdef _WIN32
#include <filesystem>
#endif

#include "cli_args.h"
#include "terminal.h"

namespace ec_glove::app {

int RunCheck(Args args);
int RunScan(Args args);
int RunMonitor(Args args);
int RunStream(Args args);
int RunCalibrateEncoder(Args args);
int RunCalibratePose(Args args);

namespace {

void PrintUsage() {
  std::fprintf(stderr,
               "usage: ec-glove-tool <command> [options]\n"
               "\n"
               "commands:\n"
               "  check              static/dynamic encoder range diagnostics\n"
               "  scan               list EtherCAT slaves on an interface\n"
               "  monitor            stream joint angles from one glove\n"
               "  stream             interactive dual-glove TCP/UDP data client\n"
               "  calibrate-encoder  web UI for encoder zero calibration (embedded 3D view)\n"
               "  calibrate-pose     web UI for MediaPipe pose calibration (embedded 3D view)\n"
               "\n"
               "run `ec-glove-tool <command> --help` for per-command options\n");
}

}  // namespace

}  // namespace ec_glove::app

#ifdef _WIN32
int wmain(int argc, wchar_t** wide_argv) {
  std::vector<std::string> arguments;
  std::vector<char*> pointers;
  for (int i = 0; i < argc; ++i)
    arguments.push_back(std::filesystem::path(wide_argv[i]).u8string());
  for (auto& argument : arguments)
    pointers.push_back(argument.data());
  char** argv = pointers.data();
#else
int main(int argc, char** argv) {
#endif
  using namespace ec_glove::app;
#ifdef _WIN32
  ConsoleMode console;
#endif
  if (argc < 2) {
    PrintUsage();
    return 1;
  }
  Args args(argc - 2, argv + 2);
  const char* command = argv[1];
  if (std::strcmp(command, "--help") == 0 || std::strcmp(command, "-h") == 0) {
    PrintUsage();
    return 0;
  }
  if (std::strcmp(command, "check") == 0) {
    return RunCheck(std::move(args));
  }
  if (std::strcmp(command, "scan") == 0) {
    return RunScan(std::move(args));
  }
  if (std::strcmp(command, "monitor") == 0) {
    return RunMonitor(std::move(args));
  }
  if (std::strcmp(command, "stream") == 0) {
    return RunStream(std::move(args));
  }
  if (std::strcmp(command, "calibrate-encoder") == 0) {
    return RunCalibrateEncoder(std::move(args));
  }
  if (std::strcmp(command, "calibrate-pose") == 0) {
    return RunCalibratePose(std::move(args));
  }
  std::fprintf(stderr, "unknown command: %s\n", command);
  PrintUsage();
  return 1;
}
