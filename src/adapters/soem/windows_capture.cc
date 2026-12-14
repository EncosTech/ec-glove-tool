// SOEM's Windows backend calls these six libpcap entry points. Resolve them
// from the host's Npcap installation on the first capture operation.
#include <windows.h>
#include <winsock2.h>

#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>

#define HAVE_REMOTE
#include <pcap.h>
#undef snprintf

#include "windows_capture.h"

namespace {
struct CaptureLibrary {
  decltype(&pcap_open) open{};
  decltype(&pcap_close) close{};
  decltype(&pcap_sendpacket) send{};
  decltype(&pcap_next_ex) next{};
  decltype(&pcap_findalldevs) find{};
  decltype(&pcap_freealldevs) free_devices{};
  bool ready{};

  CaptureLibrary() {
    wchar_t system[MAX_PATH];
    const auto length = GetSystemDirectoryW(system, MAX_PATH);
    if (!length || length >= MAX_PATH)
      return;
    const std::filesystem::path root(system);
    for (const auto& path : {root / L"Npcap/wpcap.dll", root / L"wpcap.dll"}) {
      const auto module =
          LoadLibraryExW(path.c_str(), nullptr, LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR | LOAD_LIBRARY_SEARCH_SYSTEM32);
      if (!module)
        continue;
      ready = Load(module, "pcap_open", open) && Load(module, "pcap_close", close) &&
              Load(module, "pcap_sendpacket", send) && Load(module, "pcap_next_ex", next) &&
              Load(module, "pcap_findalldevs", find) && Load(module, "pcap_freealldevs", free_devices);
      if (ready)
        return;
      FreeLibrary(module);
    }
  }
  template <typename Function>
  static bool Load(HMODULE module, const char* name, Function& target) {
    auto address = GetProcAddress(module, name);
    static_assert(sizeof(target) == sizeof(address));
    std::memcpy(&target, &address, sizeof(target));
    return address != nullptr;
  }
};
const CaptureLibrary& Library() {
  static const CaptureLibrary library;
  return library;
}
thread_local std::string last_error;
constexpr char kUnavailable[] = "Install x64 Npcap with WinPcap API-compatible mode enabled";
}  // namespace

std::string ec_glove::CaptureOpenError() {
  return last_error;
}

extern "C" {
pcap_t* pcap_open(const char* name, int size, int flags, int timeout, pcap_rmtauth* auth, char* error) {
  if (!Library().ready) {
    last_error = kUnavailable;
    std::snprintf(error, PCAP_ERRBUF_SIZE, "%s", kUnavailable);
    return nullptr;
  }
  auto* handle = Library().open(name, size, flags, timeout, auth, error);
  if (!handle)
    last_error = std::string(error) + " (check Npcap capture permissions or run as Administrator)";
  return handle;
}
void pcap_close(pcap_t* handle) {
  Library().close(handle);
}
int pcap_sendpacket(pcap_t* handle, const u_char* data, int length) {
  return Library().send(handle, data, length);
}
int pcap_next_ex(pcap_t* handle, pcap_pkthdr** header, const u_char** data) {
  return Library().next(handle, header, data);
}
int pcap_findalldevs(pcap_if_t** devices, char* error) {
  if (Library().ready)
    return Library().find(devices, error);
  std::snprintf(error, PCAP_ERRBUF_SIZE, "%s", kUnavailable);
  return -1;
}
void pcap_freealldevs(pcap_if_t* devices) {
  Library().free_devices(devices);
}
}
