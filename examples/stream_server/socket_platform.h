#pragma once

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <cerrno>
#include <system_error>

namespace ec_glove::net {
#ifdef _WIN32
using Handle = SOCKET;
constexpr Handle kInvalid = INVALID_SOCKET;
constexpr int kSendFlags = 0;
inline int Error() {
  return WSAGetLastError();
}
inline bool Interrupted(int code) {
  return code == WSAEINTR;
}
inline bool WouldBlock(int code) {
  return code == WSAEWOULDBLOCK;
}
inline void Close(Handle fd) {
  closesocket(fd);
}
inline int Poll(pollfd* item, int timeout) {
  return WSAPoll(item, 1, timeout);
}
inline int Initialize() {
  static const int status = [] {
    WSADATA data{};
    return WSAStartup(MAKEWORD(2, 2), &data);
  }();
  return status;
}
inline Handle Nonblocking(Handle fd) {
  u_long enabled = 1;
  if (fd != kInvalid && ioctlsocket(fd, FIONBIO, &enabled) != 0) {
    const int error = Error();
    Close(fd);
    WSASetLastError(error);
    return kInvalid;
  }
  return fd;
}
inline Handle Open(int type) {
  const int error = Initialize();
  if (error) {
    WSASetLastError(error);
    return kInvalid;
  }
  return Nonblocking(WSASocketW(AF_INET, type, 0, nullptr, 0, WSA_FLAG_NO_HANDLE_INHERIT));
}
inline Handle Accept(Handle fd) {
  return Nonblocking(accept(fd, nullptr, nullptr));
}
#else
using Handle = int;
constexpr Handle kInvalid = -1;
constexpr int kSendFlags = MSG_NOSIGNAL;
inline int Error() {
  return errno;
}
inline bool Interrupted(int code) {
  return code == EINTR;
}
inline bool WouldBlock(int code) {
  return code == EAGAIN || code == EWOULDBLOCK;
}
inline void Close(Handle fd) {
  close(fd);
}
inline int Poll(pollfd* item, int timeout) {
  return poll(item, 1, timeout);
}
inline int Initialize() {
  return 0;
}
inline Handle Open(int type) {
  return socket(AF_INET, type | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
}
inline Handle Accept(Handle fd) {
  return accept4(fd, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
}
#endif

inline bool Connecting(int code) {
#ifdef _WIN32
  return WouldBlock(code);
#else
  return code == EINPROGRESS;
#endif
}

inline std::string Message(int code = Error()) {
  return std::system_category().message(code);
}
}  // namespace ec_glove::net
