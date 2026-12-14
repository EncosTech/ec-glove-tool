#include "soem_master.h"

#if defined(_WIN32)
#include <winsock2.h>
// GetAdaptersAddresses declarations require Winsock types first.
#include <iphlpapi.h>
#undef interface  // COM keyword from iphlpapi.h

#include <filesystem>

#include "windows_capture.h"
#elif defined(__linux__)
#include <net/if.h>
#endif

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <exception>
#include <mutex>
#include <thread>
#include <utility>

extern "C" {
#include <soem/soem.h>
}

namespace ec_glove {
namespace {

// SOEM's PDO io_map scratch buffer. The glove uses 700 B per direction; 64 KiB
// covers buses with several gloves plus headroom for SOEM's internal layout.
constexpr std::size_t kIoMapBytes = 64U * 1024U;

// State-transition polling: SOEM recommends poking processdata while the
// slaves walk INIT -> PRE_OP -> SAFE_OP -> OP.
constexpr int kSafeOpPollAttempts = 256;
constexpr int kOpPollAttempts = 40;

bool AllSlavesInState(const ecx_contextt& context, std::uint16_t state) {
  for (int id = 1; id <= context.slavecount; ++id) {
    if (context.slavelist[id].state != state) {
      return false;
    }
  }
  return true;
}

bool ReachOperational(ecx_contextt* context) {
  (void)ecx_statecheck(context, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 4);
  ecx_readstate(context);
  if (!AllSlavesInState(*context, EC_STATE_SAFE_OP)) {
    return false;
  }
  for (int attempt = 0; attempt < kSafeOpPollAttempts; ++attempt) {
    ecx_send_processdata(context);
    if (ecx_receive_processdata(context, EC_TIMEOUTRET) != EC_NOFRAME) {
      break;
    }
  }
  context->slavelist[0].state = EC_STATE_OPERATIONAL;
  ecx_writestate(context, 0);
  for (int attempt = 0; attempt < kOpPollAttempts; ++attempt) {
    ecx_send_processdata(context);
    (void)ecx_receive_processdata(context, EC_TIMEOUTRET);
    ecx_readstate(context);
    if (AllSlavesInState(*context, EC_STATE_OPERATIONAL)) {
      return true;
    }
  }
  return false;
}

Result CloseBus(ecx_contextt& context, Result result = {}) {
  if (context.slavecount > 0) {
    context.slavelist[0].state = EC_STATE_PRE_OP;
    ecx_writestate(&context, 0);
    (void)ecx_statecheck(&context, 0, EC_STATE_PRE_OP, EC_TIMEOUTSTATE * 4);
    // The broadcast state check masks the error bit. Verify each slave before closing.
    ecx_readstate(&context);
    if (!AllSlavesInState(context, EC_STATE_PRE_OP)) {
      if (result)
        result.code = ResultCode::kTransportError;
      else
        result.message += "; ";
      result.message += "could not confirm PRE_OP for all slaves before closing";
    }
  }
  ecx_close(&context);
  return result;
}

#ifdef _WIN32
std::vector<SoemInterfaceInfo> WindowsAdapters() {
  ULONG size = 16384;
  std::vector<unsigned char> storage;
  ULONG status;
  do {
    storage.resize(size);
    status =
        GetAdaptersAddresses(AF_UNSPEC, 0, nullptr, reinterpret_cast<IP_ADAPTER_ADDRESSES*>(storage.data()), &size);
  } while (status == ERROR_BUFFER_OVERFLOW);
  std::vector<SoemInterfaceInfo> result;
  if (status == NO_ERROR) {
    for (const auto* entry = reinterpret_cast<const IP_ADAPTER_ADDRESSES*>(storage.data()); entry;
         entry = entry->Next) {
      if (entry->IfType == IF_TYPE_SOFTWARE_LOOPBACK)
        continue;
      result.push_back(
          {std::filesystem::path(entry->FriendlyName).u8string(), std::string(R"(\Device\NPF_)") + entry->AdapterName});
    }
  }
  return result;
}
#endif

Result OpenBus(ecx_contextt& context, const std::string& name) {
#ifdef _WIN32
  std::string device = name;
  if (name.rfind(R"(\Device\NPF_{)", 0) != 0) {
    const auto adapters = WindowsAdapters();
    const auto match = std::find_if(adapters.begin(), adapters.end(), [&](const auto& adapter) {
      return name == adapter.name || _stricmp(name.c_str(), adapter.description.c_str()) == 0;
    });
    if (match == adapters.end())
      return Result::Error(ResultCode::kInvalidArgument, "unknown network adapter: " + name);
    device = match->description;
  }
  if (ecx_init(&context, device.c_str()) > 0)
    return {};
  return Result::Error(ResultCode::kTransportError, "could not open " + name + ": " + CaptureOpenError());
#else
  if (ecx_init(&context, name.c_str()) > 0)
    return {};
  return Result::Error(ResultCode::kTransportError,
                       "could not open " + name + " (SOEM needs root or CAP_NET_RAW and CAP_NET_ADMIN)");
#endif
}

}  // namespace

bool IsGloveSlave(const SoemSlaveInfo& slave) {
  return slave.vendor_id == kGloveVendorId && slave.product_code == kGloveProductCode;
}

struct SoemMaster::Impl {
  struct Binding {
    std::uint16_t slave_id{0};
    PdoDevice* device{nullptr};
  };

  explicit Impl(SoemMasterOptions opts)
      : options(std::move(opts)),
        period(std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(1.0 / std::max(1.0, options.cycle_frequency_hz)))) {}

  // One EtherCAT cycle: push every device's outputs, exchange, pull inputs.
  // The WKC is recorded instead of discarded so applications can see bus
  // degradation; any escape from a device handler is caught and reported
  // instead of killing the process via std::terminate.
  void RunCycle() {
    try {
      auto wake = std::chrono::steady_clock::now();
      while (!stop_requested.load(std::memory_order_relaxed)) {
        wake += period;
        for (const Binding& binding : bindings) {
          (void)binding.device->WritePdoHandler();
        }
        ecx_send_processdata(&context);
        const int wkc = ecx_receive_processdata(&context, EC_TIMEOUTRET);
        for (const Binding& binding : bindings) {
          (void)binding.device->ReadPdoHandler();
        }
        ++sequence;
        if (on_cycle) {
          on_cycle(sequence, wkc != EC_NOFRAME && wkc >= stats.expected_wkc);
        }
        // Skip missed slots rather than generating a burst of catch-up cycles.
        const auto now = std::chrono::steady_clock::now();
        if (wake < now) {
          wake += ((now - wake) / period + 1) * period;
        }
        std::unique_lock<std::mutex> lock(stats_mutex);
        stats.cycles += 1;
        stats.last_wkc = wkc;
        if (wkc == EC_NOFRAME) {
          stats.rx_no_frame += 1;
        } else if (wkc < stats.expected_wkc) {
          stats.wkc_short += 1;
        }
        // Even at 1 Hz, let Stop request PRE_OP immediately after the last PDO.
        cycle_wakeup.wait_until(lock, wake, [this] { return stop_requested.load(); });
      }
    } catch (const std::exception& error) {
      std::lock_guard<std::mutex> lock(stats_mutex);
      thread_error = std::string("cyclic thread aborted: ") + error.what();
    } catch (...) {
      std::lock_guard<std::mutex> lock(stats_mutex);
      thread_error = "cyclic thread aborted on an unknown exception";
    }
  }

  SoemMasterOptions options;
  std::chrono::steady_clock::duration period;
  std::vector<Binding> bindings;
  std::function<void(std::uint64_t, bool)> on_cycle;
  std::uint64_t sequence{0};
  ecx_contextt context{};
  std::vector<std::uint8_t> io_map;
  std::thread cycle_thread;
  std::atomic_bool running{false};
  std::atomic_bool stop_requested{false};
  std::condition_variable cycle_wakeup;
  mutable std::mutex stats_mutex;
  SoemBusStats stats;
  std::string thread_error;
};

std::vector<SoemInterfaceInfo> SoemMaster::ListInterfaces() {
  std::vector<SoemInterfaceInfo> interfaces;
#if defined(__linux__)
  // SOEM's Linux enumerator dereferences if_nameindex() without checking for
  // failure. Restricted containers may deny its netlink socket: return an
  // empty list instead of crashing the TUI and the existing discovery route.
  struct if_nameindex* head = if_nameindex();
  if (!head)
    return interfaces;
  for (auto* adapter = head; adapter->if_index != 0; ++adapter)
    interfaces.push_back({adapter->if_name, adapter->if_name});
  if_freenameindex(head);
#elif defined(_WIN32)
  return WindowsAdapters();
#else
  ec_adaptert* head = ec_find_adapters();
  for (const ec_adaptert* adapter = head; adapter; adapter = adapter->next) {
    interfaces.push_back({adapter->name, adapter->desc});
  }
  ec_free_adapters(head);
#endif
  return interfaces;
}

Result SoemMaster::Scan(const std::string& interface, std::vector<SoemSlaveInfo>& slaves) {
  const auto storage = std::make_unique<ecx_contextt>();
  auto& context = *storage;
  if (auto result = OpenBus(context, interface); !result)
    return result;
  const int count = ecx_config_init(&context);
  slaves.clear();
  for (int id = 1; id <= count; ++id) {
    const ec_slavet& slave = context.slavelist[id];
    slaves.push_back(SoemSlaveInfo{static_cast<std::uint16_t>(id), slave.eep_man, slave.eep_id, slave.name});
  }
  if (count <= 0) {
    return CloseBus(context, Result::Error(ResultCode::kNotLinked, "no EtherCAT slaves detected on " + interface));
  }
  return CloseBus(context);
}

SoemMaster::SoemMaster(SoemMasterOptions options) : impl_(std::make_unique<Impl>(std::move(options))) {
}
SoemMaster::~SoemMaster() {
  (void)Stop();
}

Result SoemMaster::Attach(std::uint16_t slave_id, PdoDevice& device) {
  if (impl_->running) {
    return Result::Error(ResultCode::kInvalidArgument, "cannot attach while the master is running");
  }
  if (slave_id == 0) {
    return Result::Error(ResultCode::kInvalidArgument, "attach needs a 1-based slave id");
  }
  impl_->bindings.push_back({slave_id, &device});
  return {};
}

Result SoemMaster::SetCycleCallback(std::function<void(std::uint64_t, bool)> callback) {
  if (impl_->running) {
    return Result::Error(ResultCode::kInvalidArgument, "cannot change cycle callback while running");
  }
  impl_->on_cycle = std::move(callback);
  return {};
}

Result SoemMaster::Start() {
  if (impl_->running) {
    return {};
  }
  if (impl_->bindings.empty()) {
    return Result::Error(ResultCode::kInvalidArgument, "no devices attached");
  }
  if (auto result = OpenBus(impl_->context, impl_->options.interface); !result)
    return result;
  if (ecx_config_init(&impl_->context) <= 0) {
    return CloseBus(impl_->context, Result::Error(ResultCode::kNotLinked,
                                                  "no EtherCAT slaves detected on " + impl_->options.interface));
  }
  for (int id = 1; id <= impl_->context.slavecount; ++id) {
    // The glove firmware cannot answer complete-access SDO requests.
    impl_->context.slavelist[id].CoEdetails = static_cast<std::uint8_t>(
        static_cast<unsigned>(impl_->context.slavelist[id].CoEdetails) & ~static_cast<unsigned>(ECT_COEDET_SDOCA));
  }
  impl_->io_map.assign(kIoMapBytes, 0U);
  if (ecx_config_map_group(&impl_->context, impl_->io_map.data(), 0) <= 0) {
    return CloseBus(impl_->context, Result::Error(ResultCode::kTransportError, "SOEM PDO mapping failed"));
  }
  for (const Impl::Binding& binding : impl_->bindings) {
    if (binding.slave_id > impl_->context.slavecount) {
      return CloseBus(impl_->context,
                      Result::Error(ResultCode::kInvalidArgument,
                                    "slave " + std::to_string(binding.slave_id) + " is not on the bus"));
    }
    const ec_slavet& slave = impl_->context.slavelist[binding.slave_id];
    const Result bound = binding.device->BindPdoBuffer(
        {slave.outputs, static_cast<std::size_t>(slave.Obytes), slave.inputs, static_cast<std::size_t>(slave.Ibytes)});
    if (!bound) {
      return CloseBus(impl_->context, bound);
    }
  }
  if (!ReachOperational(&impl_->context)) {
    return CloseBus(impl_->context,
                    Result::Error(ResultCode::kTransportError, "bus could not reach OPERATIONAL state"));
  }
  {
    std::lock_guard<std::mutex> lock(impl_->stats_mutex);
    impl_->stats = SoemBusStats{};
    // LRW counts output mappings twice and input mappings once (also used by
    // SOEM's simple_ng sample). Missing input responses must not look healthy.
    impl_->stats.expected_wkc = 2 * impl_->context.grouplist[0].outputsWKC + impl_->context.grouplist[0].inputsWKC;
    impl_->thread_error.clear();
  }
  impl_->stop_requested = false;
  impl_->running = true;
  impl_->cycle_thread = std::thread([this] { impl_->RunCycle(); });
  return {};
}

Result SoemMaster::Stop() {
  if (!impl_->running) {
    return {};
  }
  {
    std::lock_guard<std::mutex> lock(impl_->stats_mutex);
    impl_->stop_requested = true;
  }
  impl_->cycle_wakeup.notify_one();
  if (impl_->cycle_thread.joinable()) {
    impl_->cycle_thread.join();
  }
  const Result result = CloseBus(impl_->context);
  impl_->running = false;
  return result;
}

bool SoemMaster::IsRunning() const {
  return impl_->running;
}

SoemBusStats SoemMaster::GetStats() const {
  std::lock_guard<std::mutex> lock(impl_->stats_mutex);
  return impl_->stats;
}

std::string SoemMaster::ThreadError() const {
  std::lock_guard<std::mutex> lock(impl_->stats_mutex);
  return impl_->thread_error;
}

}  // namespace ec_glove
