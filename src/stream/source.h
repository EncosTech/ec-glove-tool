#pragma once

#include <functional>
#include <memory>

#include "stream/data.h"

namespace ec_glove::stream {

// Hardware boundary, replaceable by a deterministic source in tests. The sink
// receives one immutable copy, after every device on that bus has been read.
class Source {
public:
  using Sink = std::function<void(const Samples&)>;
  virtual ~Source() = default;
  virtual Result Start(const Config& config, Sink sink) = 0;
  virtual Result Stop() = 0;
};

using SourceFactory = std::function<std::unique_ptr<Source>()>;
std::unique_ptr<Source> MakeSoemSource();

}  // namespace ec_glove::stream
