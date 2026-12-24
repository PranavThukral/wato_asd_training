// Included before every node source file. It puts the steady clock under the simulation's
// control, so watchdog timeouts run on simulated time and every run is repeatable.
#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <queue>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace shim
{
inline std::int64_t now_ns = 0;
}

namespace std::chrono
{
struct simulated_clock {
  using duration = nanoseconds;
  using rep = duration::rep;
  using period = duration::period;
  using time_point = std::chrono::time_point<simulated_clock>;
  static constexpr bool is_steady = true;
  static time_point now() noexcept { return time_point(duration(shim::now_ns)); }
};
}  // namespace std::chrono

#define steady_clock simulated_clock

#ifdef __wasm__
// The WebAssembly build has no exceptions. The nodes only throw on invalid parameters,
// which the native tests cover.
#define throw (void)
#endif
