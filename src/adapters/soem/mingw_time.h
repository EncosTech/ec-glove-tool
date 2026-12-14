// SOEM uses C11 timespec_get. Supply it for MinGW toolchains targeting
// msvcrt, so the entire process uses the compiler's selected C runtime.
#pragma once
#include <time.h>
#include <windows.h>
// timeapi.h needs the basic Win32 types.
#include <timeapi.h>

#ifndef TIME_UTC
#define TIME_UTC 1
static inline int timespec_get(struct timespec* result, int base) {
  if (base != TIME_UTC)
    return 0;
  FILETIME time;
  GetSystemTimePreciseAsFileTime(&time);
  ULARGE_INTEGER ticks;
  ticks.LowPart = time.dwLowDateTime;
  ticks.HighPart = time.dwHighDateTime;
  // FILETIME counts 100 ns intervals since 1601-01-01.
  ticks.QuadPart -= 116444736000000000ULL;
  result->tv_sec = (time_t)(ticks.QuadPart / 10000000);
  result->tv_nsec = (long)(ticks.QuadPart % 10000000) * 100;
  return base;
}
#endif
