#pragma once

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "socket_platform.h"
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

namespace stream_server {
namespace net = ec_glove::net;

inline volatile std::sig_atomic_t stopped = 0;

inline void Stop(int) {
  stopped = 1;
}

inline void InstallSignals() {
  std::signal(SIGINT, Stop);
  std::signal(SIGTERM, Stop);
#ifdef _WIN32
  std::signal(SIGBREAK, Stop);
  _setmode(_fileno(stdout), _O_BINARY);
#endif
}

inline std::runtime_error SocketError(const char* operation) {
  return std::runtime_error(std::string(operation) + ": " + net::Message());
}

class Socket {
public:
  explicit Socket(net::Handle fd) : fd_(fd) {
    if (fd == net::kInvalid)
      throw SocketError("socket/accept");
  }
  ~Socket() { net::Close(fd_); }
  Socket(const Socket&) = delete;
  Socket& operator=(const Socket&) = delete;
  net::Handle Get() const { return fd_; }

private:
  net::Handle fd_;
};

struct Options {
  std::string host = "0.0.0.0";
  std::uint16_t port = 8080;
  bool help = false;
};

inline Options ParseOptions(int argc, char** argv) {
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string_view arg(argv[i]);
    if (arg == "--help") {
      options.help = true;
      return options;
    }
    if (arg != "--host" && arg != "--port")
      throw std::runtime_error("unknown option: " + std::string(arg));
    if (++i == argc)
      throw std::runtime_error("missing value for " + std::string(arg));
    if (arg == "--host") {
      options.host = argv[i];
    } else {
      const std::string_view value(argv[i]);
      unsigned port = 0;
      const auto result = std::from_chars(value.data(), value.data() + value.size(), port);
      if (result.ec != std::errc{} || result.ptr != value.data() + value.size() || port == 0 || port > 65535)
        throw std::runtime_error("--port must be an integer in 1–65535");
      options.port = static_cast<std::uint16_t>(port);
    }
  }
  return options;
}

inline void PrintHelp(const char* program, const char* protocol) {
  std::cout << "Usage: " << program << " [--host IPv4] [--port PORT] [--help]\n"
            << "Receive " << protocol << " glove frames and print the complete JSON bytes.\n"
            << "Defaults: --host 0.0.0.0 --port 8080. Ctrl-C exits.\n";
}

inline void Bind(net::Handle fd, const Options& options) {
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(options.port);
  if (inet_pton(AF_INET, options.host.c_str(), &address.sin_addr) != 1)
    throw std::runtime_error("--host must be a numeric IPv4 address");
  const int enabled = 1;
  if (setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&enabled), sizeof(enabled)) < 0)
    throw SocketError("setsockopt");
  if (bind(fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) < 0)
    throw SocketError("bind");
}

// Nonblocking sockets and a bounded poll allow Ctrl-C even between poll and recv/accept.
inline bool WaitReadable(net::Handle fd) {
  while (!stopped) {
    pollfd item{fd, POLLIN, 0};
    const int ready = net::Poll(&item, 100);
    if (ready > 0)
      return !stopped;
    if (ready < 0 && !net::Interrupted(net::Error()))
      throw SocketError("poll");
  }
  return false;
}

inline bool RetryReceive() {
  return net::Interrupted(net::Error()) || net::WouldBlock(net::Error());
}

inline std::size_t PayloadLength(const std::uint8_t* frame) {
  return static_cast<std::size_t>(frame[6]) | (static_cast<std::size_t>(frame[7]) << 8U);
}

inline std::uint8_t Crc8(const std::uint8_t* payload, std::size_t length) {
  std::uint8_t crc = 0;
  for (std::size_t i = 0; i < length; ++i) {
    crc ^= payload[i];
    for (int bit = 0; bit < 8; ++bit)
      crc = static_cast<std::uint8_t>((crc & 0x80U) ? (crc << 1U) ^ 0x07U : crc << 1U);
  }
  return crc;
}

// Only the binary envelope is validated. The JSON is deliberately not parsed.
inline const char* ValidateFrame(const std::uint8_t* frame, std::size_t size) {
  if (size < 8)
    return "truncated header";
  if (frame[0] != 0xEC)
    return "invalid frame header";
  if (frame[1] != 0x01)
    return "unsupported frame version";
  const auto length = PayloadLength(frame);
  if (length < 2 || size != length + 10)
    return "invalid payload length or truncated frame";
  if (frame[8] != 0x11)
    return "invalid glove message type (expected 0x11)";
  if (frame[size - 1] != 0xCE)
    return "invalid frame footer";
  if (Crc8(frame + 8, length) != frame[size - 2])
    return "invalid CRC8";
  return nullptr;
}

inline void PrintJson(const std::uint8_t* frame) {
  const auto length = PayloadLength(frame) - 1;
  std::cout.write(reinterpret_cast<const char*>(frame + 9), static_cast<std::streamsize>(length));
  std::cout.put('\n');
  std::cout.flush();
  if (!std::cout)
    throw std::runtime_error("failed to write JSON to stdout");
}

class StreamDecoder {
public:
  void Feed(const std::uint8_t* data, std::size_t size) {
    buffer_.insert(buffer_.end(), data, data + size);
    std::size_t offset = 0;
    while (offset < buffer_.size()) {
      const auto start = std::find(buffer_.begin() + offset, buffer_.end(), 0xEC);
      if (start != buffer_.begin() + offset)
        std::cerr << "Discarded TCP bytes before frame header\n";
      offset = static_cast<std::size_t>(start - buffer_.begin());
      const auto remaining = buffer_.size() - offset;
      if (remaining < 2)
        break;
      const auto* frame = buffer_.data() + offset;
      if (frame[1] != 0x01) {
        std::cerr << "Discarded TCP frame: unsupported frame version\n";
        ++offset;
        continue;
      }
      if (remaining < 8)
        break;
      const auto length = PayloadLength(frame);
      if (length < 2) {
        std::cerr << "Discarded TCP frame: invalid payload length\n";
        ++offset;
        continue;
      }
      const auto frame_size = length + 10;
      if (remaining < frame_size)
        break;
      if (const auto* error = ValidateFrame(frame, frame_size)) {
        std::cerr << "Discarded TCP frame: " << error << '\n';
        ++offset;
        continue;
      }
      PrintJson(frame);
      offset += frame_size;
    }
    buffer_.erase(buffer_.begin(), buffer_.begin() + offset);
  }

  bool Incomplete() const { return !buffer_.empty(); }

private:
  // The uint16 payload length bounds an incomplete frame to at most 65544 bytes.
  std::vector<std::uint8_t> buffer_;
};

}  // namespace stream_server
