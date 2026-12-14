#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <sstream>
#include <string>

#include "ec_glove/types.h"

namespace ec_glove::check {
enum class Mode { kStatic, kDynamic };
inline constexpr double kThresholdDegrees = 5.0;

struct Channel {
  bool seen{false};
  bool online{false};
  bool interrupted{false};
  double previous{0};
  double position{0};
  double minimum{0};
  double maximum{0};

  void Update(double degrees, bool valid) {
    online = valid;
    if (!valid) {
      interrupted = interrupted || seen;
      return;
    }
    if (!seen) {
      minimum = maximum = position = degrees;
      seen = true;
    } else {
      position += std::remainder(degrees - previous, 360.0);
      minimum = std::min(minimum, position);
      maximum = std::max(maximum, position);
    }
    previous = degrees;
  }
  double Range() const { return maximum - minimum; }
  bool Failed(Mode mode) const {
    return seen && (mode == Mode::kStatic ? Range() > kThresholdDegrees : Range() <= kThresholdDegrees);
  }
};

struct Statistics {
  std::array<Channel, kEncoderCount> channels{};
  void Update(const EncoderValues& values, const EncoderValidity& valid, bool cycle_valid) {
    for (std::size_t i = 0; i < channels.size(); ++i) {
      channels[i].Update(static_cast<double>(values[i]) * 360.0 / kEncoderTicks - 180.0, cycle_valid && valid[i]);
    }
  }
  std::string Summary(Mode mode) const {
    std::ostringstream out;
    out << "\n" << (mode == Mode::kStatic ? "Range > 5 deg:" : "Range <= 5 deg:") << '\n';
    bool any = false;
    for (std::size_t i = 0; i < channels.size(); ++i) {
      if (channels[i].Failed(mode)) {
        out << "SPI " << i / kEncodersPerFinger << " Cs " << i % kEncodersPerFinger << ": " << channels[i].Range()
            << " deg\n";
        any = true;
      }
    }
    if (!any)
      out << "None\n";
    out << "Data availability:\n";
    any = false;
    for (std::size_t i = 0; i < channels.size(); ++i) {
      const auto& c = channels[i];
      if (!c.seen || !c.online || c.interrupted) {
        out << "SPI " << i / kEncodersPerFinger << " Cs " << i % kEncodersPerFinger << ": "
            << (!c.seen     ? "NO DATA"
                : !c.online ? "OFFLINE"
                            : "RECOVERED (data interrupted)")
            << '\n';
        any = true;
      }
    }
    if (!any)
      out << "All channels continuously available\n";
    return out.str();
  }
};
}  // namespace ec_glove::check
