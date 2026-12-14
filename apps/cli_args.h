// Minimal option parsing shared by the subcommands. Deliberately small: each
// subcommand owns its usage text, this only handles --key value / --flag.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace ec_glove::app {

class Args {
public:
  Args(int argc, char** argv) {
    for (int i = 0; i < argc; ++i) {
      tokens_.emplace_back(argv[i]);
    }
  }

  /// Consumes --name <value>; returns nullopt when absent.
  std::optional<std::string> Take(const std::string& name) {
    for (std::size_t i = 0; i + 1 < tokens_.size(); ++i) {
      if (tokens_[i] == name) {
        std::string value = tokens_[i + 1];
        tokens_.erase(tokens_.begin() + static_cast<long>(i), tokens_.begin() + static_cast<long>(i) + 2);
        return value;
      }
    }
    return {};
  }

  /// Consumes --name if present (no value).
  bool TakeFlag(const std::string& name) {
    for (std::size_t i = 0; i < tokens_.size(); ++i) {
      if (tokens_[i] == name) {
        tokens_.erase(tokens_.begin() + static_cast<long>(i));
        return true;
      }
    }
    return false;
  }

  /// First remaining positional token, consumed.
  std::optional<std::string> TakePositional() {
    for (std::size_t i = 0; i < tokens_.size(); ++i) {
      if (tokens_[i].rfind("--", 0) != 0) {
        std::string value = tokens_[i];
        tokens_.erase(tokens_.begin() + static_cast<long>(i));
        return value;
      }
    }
    return {};
  }

  bool Empty() const { return tokens_.empty(); }
  const std::vector<std::string>& Rest() const { return tokens_; }

private:
  std::vector<std::string> tokens_;
};

/// Parses a strictly positive integer that fits in std::uint16_t.
inline std::optional<std::uint16_t> ParseSlaveId(const std::string& text) {
  if (text.empty() || text.find_first_not_of("0123456789") != std::string::npos) {
    return std::nullopt;
  }
  try {
    const unsigned long value = std::stoul(text);
    if (value == 0 || value > 0xFFFFUL) {
      return std::nullopt;
    }
    return static_cast<std::uint16_t>(value);
  } catch (...) {
    return std::nullopt;
  }
}

/// Parses a strictly positive port number.
inline std::optional<std::uint16_t> ParsePort(const std::string& text) {
  return ParseSlaveId(text);
}

/// Parses a positive double.
inline std::optional<double> ParsePositive(const std::string& text) {
  try {
    const double value = std::stod(text);
    return value > 0.0 ? std::optional<double>(value) : std::nullopt;
  } catch (...) {
    return std::nullopt;
  }
}

}  // namespace ec_glove::app
