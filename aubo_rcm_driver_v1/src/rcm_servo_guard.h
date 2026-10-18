#pragma once
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <string>

namespace rcm_guard {
constexpr double maxGapSeconds = 0.060;

inline bool fresh(double age, double timeout) {
    return std::isfinite(age) && age >= 0.0 && age <= timeout;
}

inline std::string servoFault(int result, double duration) {
    if (result != 0)
        return "servo_command_rejected|code=" + std::to_string(result);
    if (!fresh(duration, maxGapSeconds)) return "servo_rpc_overrun";
    return "";
}

inline double commandInterval(double elapsed, double period) {
    return fresh(elapsed, elapsed) ? std::min(elapsed, period) : 0.0;
}

inline double targetLead(const std::array<double, 6>& actual,
                         const std::array<double, 6>& target) {
    double worst = 0.0;
    for (std::size_t i = 0; i < actual.size(); ++i) {
        if (!std::isfinite(actual[i]) || !std::isfinite(target[i])) return INFINITY;
        worst = std::max(worst, std::abs(target[i] - actual[i]));
    }
    return worst;
}

// Advance directly to a future slot. Never replay deadlines missed in RPC.
// After a ServoJ call, previous MUST be its actual start, not the old planned
// wakeup: otherwise a late send can be followed by a sub-period interval.
template<class Clock, class Duration>
std::chrono::time_point<Clock, Duration> nextDeadline(
        std::chrono::time_point<Clock, Duration> previous,
        std::chrono::time_point<Clock, Duration> now, Duration period) {
    auto next = previous + period;
    if (next <= now) next += period * ((now - next) / period + 1);
    return next;
}
}  // namespace rcm_guard
