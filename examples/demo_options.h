#pragma once

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <stdexcept>
#include <string>

#include "ec_glove/types.h"

struct DemoOptions {
  std::string interface;
  std::uint16_t slave{1};
  ec_glove::HandSide side{ec_glove::HandSide::kLeft};
  std::string glove_type{"v1"};
  std::string urdf;
  std::string calibration;
  double rate{100};
  unsigned long frames{0};
  bool help{false};
};

inline void DemoUsage(const char* program) {
  std::printf(
      "usage: %s <interface> [slave=1] [left|right]\n"
      "  or: --interface NIC --slave N --side left|right --glove-type v1|v2\n"
      "      [--urdf FILE] [--calibration FILE] [--rate HZ] [--frames N]\n"
      "Reading live hardware needs sudo or cap_net_raw,cap_net_admin=ep.\n",
      program);
}

inline bool ParseDemoOptions(int argc, char** argv, DemoOptions& options) {
  try {
    int positional = 0;
    for (int i = 1; i < argc; ++i) {
      const std::string argument = argv[i];
      if (argument == "--help" || argument == "-h") {
        options.help = true;
        continue;
      }
      std::string key = argument;
      std::string value;
      if (argument.rfind("--", 0) == 0) {
        if (++i == argc)
          throw std::invalid_argument("missing option value");
        value = argv[i];
      } else {
        value = argument;
        key = positional == 0 ? "--interface" : positional == 1 ? "--slave" : "--side";
        if (++positional > 3)
          throw std::invalid_argument("too many arguments");
      }
      if (key == "--interface")
        options.interface = value;
      else if (key == "--side") {
        if (value != "left" && value != "right")
          throw std::invalid_argument("side must be left or right");
        options.side = value == "left" ? ec_glove::HandSide::kLeft : ec_glove::HandSide::kRight;
      } else if (key == "--glove-type") {
        if (value != "v1" && value != "v2")
          throw std::invalid_argument("glove-type must be v1 or v2");
        options.glove_type = value;
      } else if (key == "--urdf")
        options.urdf = value;
      else if (key == "--calibration")
        options.calibration = value;
      else if (key == "--slave" || key == "--frames") {
        std::size_t consumed = 0;
        if (value.empty() || value[0] == '-')
          throw std::invalid_argument("expected a nonnegative integer");
        const auto number = std::stoul(value, &consumed);
        if (consumed != value.size() || (key == "--slave" && (number < 1 || number > 65535)))
          throw std::invalid_argument("invalid integer option");
        if (key == "--slave")
          options.slave = static_cast<std::uint16_t>(number);
        else
          options.frames = number;
      } else if (key == "--rate") {
        std::size_t consumed = 0;
        options.rate = std::stod(value, &consumed);
        if (consumed != value.size() || !std::isfinite(options.rate) || options.rate < 1 || options.rate > 2000)
          throw std::invalid_argument("rate must be 1..2000 Hz");
      } else
        throw std::invalid_argument("unknown option: " + key);
    }
    if (!options.help && options.interface.empty())
      throw std::invalid_argument("interface is required");
    return true;
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", error.what());
    return false;
  }
}
