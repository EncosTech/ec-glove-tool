#include <array>

#include "stream_protocol.h"

int main(int argc, char** argv) {
  using namespace stream_server;
  try {
    const auto options = ParseOptions(argc, argv);
    if (options.help) {
      PrintHelp(argv[0], "TCP");
      return 0;
    }
    InstallSignals();
    Socket server(net::Open(SOCK_STREAM));
    Bind(server.Get(), options);
    if (listen(server.Get(), 4) < 0)
      throw SocketError("listen");
    std::cerr << "TCP listening on " << options.host << ':' << options.port << '\n';
    while (WaitReadable(server.Get())) {
      const auto fd = net::Accept(server.Get());
      if (fd == net::kInvalid && RetryReceive())
        continue;
      Socket client(fd);
      std::cerr << "TCP client connected\n";
      StreamDecoder decoder;  // Each new connection starts with an empty buffer.
      std::array<std::uint8_t, 16384> chunk{};
      while (WaitReadable(client.Get())) {
        const auto count = recv(client.Get(), reinterpret_cast<char*>(chunk.data()), chunk.size(), 0);
        if (count > 0) {
          decoder.Feed(chunk.data(), static_cast<std::size_t>(count));
        } else if (count == 0) {
          break;
        } else if (!RetryReceive()) {
          std::cerr << "TCP receive error: " << net::Message() << '\n';
          break;
        }
      }
      if (decoder.Incomplete())
        std::cerr << "Discarded truncated TCP frame at disconnect\n";
      std::cerr << "TCP client disconnected\n";
    }
    std::cerr << "TCP server stopped\n";
  } catch (const std::exception& error) {
    std::cerr << "tcp_server: " << error.what() << '\n';
    return 1;
  }
}
