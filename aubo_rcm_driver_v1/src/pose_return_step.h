#pragma once
#include "rcm_servo_guard.h"

namespace pose_return {
// Limit distance per send, without banking time lost in RPC or plant lag.
// The final goal may be far away; only the emitted reference may lead feedback.
inline std::array<double, 6> step(const std::array<double, 6>& actual,
                                const std::array<double, 6>& previous,
                                const std::array<double, 6>& goal,
                                double speed, double elapsed, double period,
                                double lead) {
    const double bound = speed * rcm_guard::commandInterval(elapsed, period);
    std::array<double, 6> delta{}, result{};
    double alpha = 1.0;
    for (std::size_t i = 0; i < delta.size(); ++i) {
        delta[i] = std::max(-bound, std::min(bound, goal[i] - previous[i]));
        if (delta[i] > 0)
            alpha = std::min(alpha, (actual[i] + lead - previous[i]) / delta[i]);
        else if (delta[i] < 0)
            alpha = std::min(alpha, (actual[i] - lead - previous[i]) / delta[i]);
    }
    alpha = std::max(0.0, std::min(1.0, alpha));
    for (std::size_t i = 0; i < result.size(); ++i)
        result[i] = previous[i] + alpha * delta[i];
    return result;
}
}  // namespace pose_return
