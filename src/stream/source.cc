#include "stream/source.h"

#include <algorithm>
#include <map>
#include <mutex>
#include <utility>

#include "ec_glove/glove.h"
#include "soem_master.h"

namespace ec_glove::stream {
namespace {

class SoemSource final : public Source {
public:
  ~SoemSource() override { Stop(); }

  Result Start(const Config& config, Sink sink) override {
    if (const Result stopped = Stop(); !stopped)
      return stopped;
    samples_ = {};
    sink_ = std::move(sink);
    std::map<std::string, std::vector<std::size_t>> groups;
    for (std::size_t hand = 0; hand < config.hands.size(); ++hand) {
      if (config.hands[hand].enabled)
        groups[config.hands[hand].adapter].push_back(hand);
    }
    for (const auto& entry : groups) {
      auto bus = std::make_unique<Bus>();
      bus->adapter = entry.first;
      bus->hands = entry.second;
      bus->master = std::make_unique<SoemMaster>(SoemMasterOptions{entry.first, static_cast<double>(config.frequency)});
      Result result;
      for (const auto hand : bus->hands) {
        bus->gloves[hand] = Glove::Create(hand == 0 ? HandSide::kLeft : HandSide::kRight);
        result = bus->master->Attach(config.hands[hand].slave, bus->gloves[hand]->GetPdoDevice());
        if (!result)
          break;
      }
      Bus* current = bus.get();
      if (result)
        result = bus->master->SetCycleCallback([this, current](std::uint64_t sequence, bool good) {
          Samples copy;
          {
            std::lock_guard<std::mutex> lock(mutex_);
            // Both hands on this bus share the exact cycle and timestamp.
            const auto now = Clock::now();
            for (const auto hand : current->hands) {
              Sample sample;
              sample.sequence = sequence;
              sample.time = now;
              const auto read = current->gloves[hand]->ReadJointAngles(sample.angles, &sample.valid);
              for (std::size_t i = 0; i < kEncoderCount; ++i)
                sample.valid[i] = good && read.Ok() && sample.valid[i];
              sample.connected = std::any_of(sample.valid.begin(), sample.valid.end(), [](bool ok) { return ok; });
              if (!sample.connected)
                sample.error = good ? "Waiting for valid encoder data" : "EtherCAT receive failed or incomplete WKC";
              samples_[hand] = std::move(sample);
            }
            copy = samples_;
            // Serialize deliveries from different buses: an older combined
            // snapshot must never replace one already delivered by another.
            sink_(copy);
          }
        });
      if (result)
        result = bus->master->Start();
      if (!result) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto hand : bus->hands)
          samples_[hand].error = result.message;
        sink_(samples_);
      } else {
        buses_.push_back(std::move(bus));
      }
    }
    return {};  // A failed hand remains null; a working hand can still stream.
  }

  Result Stop() override {
    Result result;
    for (auto& bus : buses_) {
      if (const auto stopped = bus->master->Stop(); !stopped) {
        if (!result)
          result.message += "; ";
        result.code = stopped.code;
        result.message += bus->adapter + ": " + stopped.message;
      }
    }
    buses_.clear();
    return result;
  }

private:
  struct Bus {
    std::string adapter;
    // Master must stop before its non-owning glove bindings are destroyed.
    std::array<std::unique_ptr<Glove>, 2> gloves;
    std::unique_ptr<SoemMaster> master;
    std::vector<std::size_t> hands;
  };
  std::vector<std::unique_ptr<Bus>> buses_;
  std::mutex mutex_;
  Samples samples_;
  Sink sink_;
};
}  // namespace

std::unique_ptr<Source> MakeSoemSource() {
  return std::make_unique<SoemSource>();
}

}  // namespace ec_glove::stream
