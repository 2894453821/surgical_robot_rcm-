// Compile with -I aubo_rcm_driver_v1/src. No ROS/SDK connection or robot calls.
#include "rcm_servo_guard.h"
#include "pose_return_step.h"
#include <cassert>
#include <limits>

int main() {
    assert(rcm_guard::servoFault(0, .001).empty());
    assert(rcm_guard::servoFault(0, .21245) == "servo_rpc_overrun");
    for (int code : {1, 2, 3, -1, -5, -13})
        assert(!rcm_guard::servoFault(code, .001).empty());
    assert(!rcm_guard::servoFault(0, std::numeric_limits<double>::quiet_NaN()).empty());
    assert(rcm_guard::commandInterval(.214, .02) == .02);
    assert(rcm_guard::commandInterval(.01, .02) == .01);
    assert(rcm_guard::commandInterval(-.01, .02) == 0);
    assert(!rcm_guard::fresh(-.001, .06));
    assert(!rcm_guard::fresh(.061, .06));
    assert(!rcm_guard::fresh(std::numeric_limits<double>::quiet_NaN(), .06));
    std::array<double, 6> actual{}, target{};
    target[5] = .031;
    assert(rcm_guard::targetLead(actual, target) > .03);
    target[5] = std::numeric_limits<double>::quiet_NaN();
    assert(!std::isfinite(rcm_guard::targetLead(actual, target)));
    // Frozen feedback cannot make the return reference run away.
    std::array<double, 6> frozen{}, previous{}, far_goal{{1, 1, 1, 1, 1, 1}};
    for (int tick=0; tick<1000; ++tick) {
        const auto next = pose_return::step(frozen, previous, far_goal, .03490658503988659,
                                            .2, .02, .03);
        assert(rcm_guard::targetLead(previous, next) <= .03490658503988659 * .02 + 1e-12);
        assert(rcm_guard::targetLead(frozen, next) <= .03 + 1e-12);
        previous = next;
    }
    assert(std::abs(previous[0] - .03) < 1e-12);
    using Clock = std::chrono::steady_clock;
    const auto period = std::chrono::duration_cast<Clock::duration>(std::chrono::milliseconds(20));
    const Clock::time_point start{};
    // Rebase after a delayed send, including the observed short-interval case.
    const auto ten_ms = std::chrono::duration_cast<Clock::duration>(std::chrono::milliseconds(10));
    const auto late_send = start + std::chrono::nanoseconds(16346697);
    const auto rpc_end = late_send + std::chrono::nanoseconds(767650);
    assert(rcm_guard::nextDeadline(late_send, rpc_end, ten_ms) == late_send + ten_ms);
    for (int rpc_ms : {0, 1, 9, 10, 11, 35, 60, 212}) {
        const auto end = late_send + std::chrono::milliseconds(rpc_ms);
        const auto deadline = rcm_guard::nextDeadline(late_send, end, ten_ms);
        assert(deadline > end);
        assert(deadline - late_send >= ten_ms);
        assert(deadline - end <= ten_ms);
    }
    auto next = start;
    for (int delay_ms : {1, 20, 35, 100, 212}) {
        const auto now = next + std::chrono::milliseconds(delay_ms);
        next = rcm_guard::nextDeadline(next, now, period);
        assert(next > now);
        assert(next - now <= period);
    }
}
