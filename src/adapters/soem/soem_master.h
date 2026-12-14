// SOEM EtherCAT master driving one bus: slave discovery, PDO mapping, and a
// cyclic thread that pumps WritePdoHandler/ReadPdoHandler of every attached
// device. SOEM types never appear in this header.
//
// This adapter is GPL-licensed example code: it links the GPLv3 SOEM library,
// so any binary containing it must comply with GPLv3 (or hold the RT-Labs
// commercial SOEM license). The closed EcGlove library itself contains no
// SOEM code — applications may substitute their own EtherCAT master by
// implementing ec_glove::PdoDevice instead of using this adapter.
//
// Requires CAP_NET_RAW and CAP_NET_ADMIN, or root (SOEM sets interface flags).
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "ec_glove/pdo_device.h"
#include "ec_glove/types.h"

namespace ec_glove {

/// EtherCAT identity of the dexterous glove (matches the firmware EEPROM).
inline constexpr std::uint32_t kGloveVendorId = 0x0000FFEAU;
inline constexpr std::uint32_t kGloveProductCode = 0x00000201U;

inline bool ValidInterfaceName(const std::string& name) {
#ifdef _WIN32
  constexpr std::size_t limit = 1024;  // UTF-8 friendly name or Npcap device path
#else
  constexpr std::size_t limit = 16;  // IFNAMSIZ includes the null terminator
#endif
  return !name.empty() && name.size() < limit && name.find('\0') == std::string::npos;
}

struct SoemInterfaceInfo {
  std::string name;
  std::string description;
};

struct SoemSlaveInfo {
  std::uint16_t slave_id{0};
  std::uint32_t vendor_id{0};
  std::uint32_t product_code{0};
  std::string name;
};

bool IsGloveSlave(const SoemSlaveInfo& slave);

struct SoemMasterOptions {
  std::string interface;
  double cycle_frequency_hz{100.0};
};

/// Cumulative bus diagnostics collected by the cyclic thread.
struct SoemBusStats {
  std::uint64_t cycles{0};
  /// Cycles where no frame came back at all (EC_NOFRAME).
  std::uint64_t rx_no_frame{0};
  /// Cycles whose working counter fell short of the expected value.
  std::uint64_t wkc_short{0};
  int expected_wkc{0};
  int last_wkc{0};
};

class SoemMaster final {
public:
  /// Enumerates local network adapters without sending EtherCAT frames.
  static std::vector<SoemInterfaceInfo> ListInterfaces();

  /// Lists every slave visible on `interface` without touching PDO mapping.
  static Result Scan(const std::string& interface, std::vector<SoemSlaveInfo>& slaves);

  /// Stores options only; all bus I/O happens in Start().
  explicit SoemMaster(SoemMasterOptions options);
  ~SoemMaster();
  SoemMaster(const SoemMaster&) = delete;
  SoemMaster& operator=(const SoemMaster&) = delete;

  /// Binds a device to a slave position (1-based). Must be called before
  /// Start(); the device must outlive the master (non-owning).
  Result Attach(std::uint16_t slave_id, PdoDevice& device);

  /// Runs after all attached devices have consumed one PDO cycle. Register
  /// before Start(); keep the callback short (copy samples, never compute FK
  /// or perform network I/O). `valid` means the full expected WKC arrived.
  Result SetCycleCallback(std::function<void(std::uint64_t sequence, bool valid)> callback);

  /// Brings the bus to OPERATIONAL and starts the cyclic thread.
  Result Start();
  /// Stops cyclic I/O, requests PRE_OP for all slaves and closes the socket.
  /// Firmware can persist pending encoder offsets in PRE_OP. A successful
  /// transition confirms the bus state only. Repeated stops are harmless.
  Result Stop();
  bool IsRunning() const;

  SoemBusStats GetStats() const;
  /// Set when the cyclic thread died on an unexpected exception; empty while
  /// healthy. Checked by GetStats callers that care.
  std::string ThreadError() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace ec_glove
