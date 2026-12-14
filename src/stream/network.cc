#include "stream/network.h"

namespace ec_glove::stream {
namespace {

bool Wait(net::Handle fd, Clock::time_point deadline, const std::atomic_bool& stop, std::string& error) {
  while (!stop.load()) {
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count();
    if (remaining <= 0) {
      error = "Network operation timed out";
      return false;
    }
    pollfd item{fd, POLLOUT, 0};
    const int ready = net::Poll(&item, static_cast<int>(std::min<std::int64_t>(remaining, 50)));
    if (ready > 0) {
      if (item.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        error = "Connection failed or peer disconnected";
        return false;
      }
      if (item.revents & POLLOUT)
        return true;
    } else if (ready < 0 && !net::Interrupted(net::Error())) {
      error = net::Message();
      return false;
    }
  }
  error = "Canceled";
  return false;
}

sockaddr_in Address(const std::string& ip, std::uint16_t port) {
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(port);
  (void)inet_pton(AF_INET, ip.c_str(), &address.sin_addr);
  return address;
}
}  // namespace

Network::~Network() {
  Close();
}

void Network::Close() {
  if (socket_ != net::kInvalid)
    net::Close(socket_);
  socket_ = net::kInvalid;
}

bool Network::Open(const Config& config, const std::atomic_bool& stop, std::string& error) {
  Close();
  tcp_ = config.tcp;
  ip_ = config.ip;
  port_ = config.port;
  socket_ = net::Open(tcp_ ? SOCK_STREAM : SOCK_DGRAM);
  if (socket_ == net::kInvalid) {
    error = net::Message();
    return false;
  }
  if (!tcp_)
    return true;
  const int enabled = 1;
  (void)setsockopt(socket_, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char*>(&enabled), sizeof(enabled));
  const auto address = Address(ip_, port_);
  if (connect(socket_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0)
    return true;
  if (!net::Connecting(net::Error())) {
    error = net::Message();
    Close();
    return false;
  }
  if (!Wait(socket_, Clock::now() + std::chrono::seconds(2), stop, error)) {
    Close();
    return false;
  }
  int code = 0;
  socklen_t size = sizeof(code);
  if (getsockopt(socket_, SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&code), &size) < 0 || code != 0) {
    error = net::Message(code != 0 ? code : net::Error());
    Close();
    return false;
  }
  return true;
}

bool Network::Send(const std::vector<std::uint8_t>& frame, const std::atomic_bool& stop, std::string& error) {
  const auto deadline = Clock::now() + std::chrono::milliseconds(500);
  std::size_t offset = 0;
  const auto address = Address(ip_, port_);
  while (offset < frame.size() && !stop.load()) {
    if (Clock::now() >= deadline) {
      error = "Send timed out";
      return false;
    }
    const auto count = tcp_ ? send(socket_, reinterpret_cast<const char*>(frame.data() + offset), frame.size() - offset,
                                   net::kSendFlags)
                            : sendto(socket_, reinterpret_cast<const char*>(frame.data()), frame.size(),
                                     net::kSendFlags, reinterpret_cast<const sockaddr*>(&address), sizeof(address));
    if (count > 0) {
      offset += static_cast<std::size_t>(count);
      if (!tcp_ && offset != frame.size()) {
        error = "Incomplete UDP datagram send";
        return false;
      }
    } else if (count < 0 && net::Interrupted(net::Error())) {
      continue;
    } else if (count < 0 && net::WouldBlock(net::Error())) {
      if (!Wait(socket_, deadline, stop, error))
        return false;
    } else {
      error = count == 0 ? "Peer disconnected" : net::Message();
      return false;
    }
  }
  return !stop.load() && offset == frame.size();
}

}  // namespace ec_glove::stream
