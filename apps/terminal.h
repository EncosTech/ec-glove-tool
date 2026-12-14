#pragma once

#include <cstdio>
#ifdef _WIN32
#include <windows.h>
#else
#include <unistd.h>
#endif

namespace ec_glove::app {
inline bool IsTerminal(FILE* file) {
#ifdef _WIN32
  DWORD mode;
  return GetConsoleMode(GetStdHandle(file == stdin ? STD_INPUT_HANDLE : STD_OUTPUT_HANDLE), &mode);
#else
  return isatty(fileno(file));
#endif
}

#ifdef _WIN32
class ConsoleMode {
public:
  ConsoleMode() {
    for (int i = 0; i < 2; ++i) {
      handles_[i] = GetStdHandle(i == 0 ? STD_OUTPUT_HANDLE : STD_ERROR_HANDLE);
      if (GetConsoleMode(handles_[i], &original_[i]))
        changed_[i] = SetConsoleMode(handles_[i], original_[i] | ENABLE_VIRTUAL_TERMINAL_PROCESSING);
    }
    if (changed_[0] || changed_[1]) {
      input_encoding_ = GetConsoleCP();
      output_encoding_ = GetConsoleOutputCP();
      SetConsoleOutputCP(CP_UTF8);
    }
  }
  ~ConsoleMode() {
    // stdout and stderr can refer to the same console buffer.
    for (int i = 1; i >= 0; --i)
      if (changed_[i])
        SetConsoleMode(handles_[i], original_[i]);
    if (output_encoding_)
      SetConsoleOutputCP(output_encoding_);
    if (input_encoding_)
      SetConsoleCP(input_encoding_);
  }

private:
  DWORD original_[2]{};
  HANDLE handles_[2]{};
  bool changed_[2]{};
  UINT input_encoding_{};
  UINT output_encoding_{};
};
#endif
}  // namespace ec_glove::app
