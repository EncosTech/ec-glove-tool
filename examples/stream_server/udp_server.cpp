#include <array>

#include "stream_protocol.h"

int main(int argc, char** argv) {
  using namespace stream_server;
  try {
    const auto options = ParseOptions(argc, argv);
    if (options.help) {
      PrintHelp(argv[0], "UDP");
      return 0;
    }
    InstallSignals();
    Socket server(net::Open(SOCK_DGRAM));
    Bind(server.Get(), options);
    std::cerr << "UDP listening on " << options.host << ':' << options.port << '\n';
    // Larger than the maximum IPv4 UDP payload (65507 bytes), so recvfrom cannot truncate it.
    std::array<std::uint8_t, 65536> datagram{};
    while (WaitReadable(server.Get())) {
      const auto count =
          recvfrom(server.Get(), reinterpret_cast<char*>(datagram.data()), datagram.size(), 0, nullptr, nullptr);
      if (count < 0) {
        if (RetryReceive())
          continue;
        throw SocketError("recvfrom");
      }
      if (const auto* error = ValidateFrame(datagram.data(), static_cast<std::size_t>(count))) {
        std::cerr << "Discarded UDP datagram: " << error << '\n';
        continue;
      }
      PrintJson(datagram.data());
    }
    std::cerr << "UDP server stopped\n";
  } catch (const std::exception& error) {
    std::cerr << "udp_server: " << error.what() << '\n';
    return 1;
  }
}
