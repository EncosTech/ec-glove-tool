#pragma once

#include <atomic>

#include "socket_platform.h"
#include "stream/data.h"

namespace ec_glove::stream {

// Owned exclusively by the sender thread. Polls in short slices so cancellation
// never races close()/fd reuse, including during connect or a partial send.
class Network final {
public:
  ~Network();
  bool Open(const Config& config, const std::atomic_bool& stop, std::string& error);
  bool Send(const std::vector<std::uint8_t>& frame, const std::atomic_bool& stop, std::string& error);
  void Close();

private:
  net::Handle socket_{net::kInvalid};
  bool tcp_{true};
  std::string ip_;
  std::uint16_t port_{0};
};

}  // namespace ec_glove::stream
