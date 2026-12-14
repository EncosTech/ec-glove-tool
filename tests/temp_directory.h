#pragma once
#include <filesystem>
#include <random>

namespace ec_glove::test {
inline std::filesystem::path CreateTemporaryDirectory() {
  std::random_device random;
  for (;;) {
    auto path = std::filesystem::temp_directory_path() / ("ec-glove-test-" + std::to_string(random()));
    if (std::filesystem::create_directory(path))
      return path;
  }
}
}  // namespace ec_glove::test
