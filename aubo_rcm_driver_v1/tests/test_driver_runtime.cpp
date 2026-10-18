// Compile the production node against inert ROS/SDK fakes. No network/device I/O.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <aubo_sdk/rpc.h>
#include <aubo_sdk/rtde.h>
#define AUBO_RCM_DRIVER_TESTING
#define private public
#include "../src/aubo_rcm_driver_node.cpp"
#undef private
#include <iostream>

void require(bool value, const char* message) {
    if (!value) throw std::runtime_error(message);
}
template<class Predicate> void await(Predicate predicate) {
    const auto until = Clock::now() + std::chrono::seconds(2);
    while (!predicate()) {
        require(Clock::now() < until, "test condition timed out");
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}
void target(AuboRcmDriver& driver, double q) {
    auto msg = std::make_shared<sensor_msgs::msg::JointState>();
    msg->header.stamp = rclcpp::Clock(RCL_ROS_TIME).now();
    msg->name.assign(kJointNames.begin(), kJointNames.end());
    msg->position.assign(6, q);
    driver.targetCallback(msg);
}
void control(AuboRcmDriver& driver, const char* value) {
    auto msg = std::make_shared<std_msgs::msg::String>(); msg->data=value;
    driver.controlCallback(msg);
}
size_t sends() {
    std::lock_guard<std::mutex> lock(fake_sdk::plant.mutex);
    return fake_sdk::plant.sent.size();
}
void begin(AuboRcmDriver& driver) {
    driver.motion_enabled_ = true;
    require(driver.start(), "start failed");
    await([&]{ return driver.feedbackSnapshot().valid; });
    target(driver, 0.0);
    control(driver, "enable_rcm_control");
}
void poseGoal(AuboRcmDriver& driver, double q) {
    auto msg = std::make_shared<sensor_msgs::msg::JointState>();
    msg->header.stamp = rclcpp::Clock(RCL_ROS_TIME).now();
    msg->name.assign(kJointNames.begin(), kJointNames.end());
    msg->position.assign(6, q);
    driver.poseTargetCallback(msg);
}
void beginPose(AuboRcmDriver& driver, double goal) {
    driver.motion_enabled_ = true;
    require(driver.start(), "pose start failed");
    await([&]{ return driver.feedbackSnapshot().valid; });
    poseGoal(driver, goal);
    control(driver, "enable_pose_return");
    await([&]{ return sends() > 0; });
}
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    {
        AuboRcmDriver driver;
        JointSample feedback, command;
        feedback.q.fill(0.);
        require(driver.max_target_lead_rad_ == .05, "unexpected default lead guard");
        for (double lead : {-.05, -.03, .03, .05}) {
            command.q.fill(lead);
            require(driver.targetLeadSafe(feedback, command, nullptr), "valid lead rejected");
        }
        for (double lead : {-.050001, .050001}) {
            command.q.fill(lead);
            require(!driver.targetLeadSafe(feedback, command, nullptr), "excess lead accepted");
        }
    }
    // Capability declarations must reflect implementation, even if the launch
    // file or a parameter client attempts to advertise unsupported protection.
    {
        rclcpp::NodeOptions options;
        options.parameter_overrides({
            rclcpp::Parameter("rcm_speed_limit_enabled", true),
            rclcpp::Parameter("pose_return_supported", false)});
        AuboRcmDriver driver(options);
        require(!driver.get_parameter("rcm_speed_limit_enabled").as_bool(), "false speed capability override");
        require(driver.get_parameter("pose_return_supported").as_bool(), "pose capability override");
        require(!driver.set_parameter(rclcpp::Parameter("rcm_speed_limit_enabled", true)).successful,
                "capability must be read-only");
    }
    // Feedback-only startup/shutdown must not issue any motion-mode RPC.
    fake_sdk::plant.reset();
    {
        AuboRcmDriver driver;
        require(driver.start(), "feedback-only start failed");
        await([&]{ return driver.feedbackSnapshot().valid; });
        driver.stop();
        require(fake_sdk::plant.exits == 0, "feedback-only shutdown changed Servo mode");
        require(sends() == 0, "feedback-only run sent motion");
    }
    // Delayed mode entry must not compress the following send interval in
    // either production worker. The SDK is inert; no robot is connected.
    for (bool pose : {false, true}) {
        fake_sdk::plant.reset();
        fake_sdk::plant.enter_delay_ms = 6;
        AuboRcmDriver driver;
        driver.servo_rate_hz_ = 100.0;
        driver.command_timeout_s_ = .5;
        if (pose) beginPose(driver, .1);
        else begin(driver);
        await([&]{ return sends() >= 4; });
        driver.stop();
        require(!driver.fault_latched_, "pacing scenario faulted");
        const auto& times = fake_sdk::plant.send_times;
        for (size_t i=1; i<times.size(); ++i)
            require(std::chrono::duration<double>(times[i]-times[i-1]).count() >= .0099,
                    "late entry compressed ServoJ interval");
    }
    // Commands arriving faster than ServoJ overwrite the mailbox.
    fake_sdk::plant.reset();
    {
        AuboRcmDriver driver;
        target(driver, .001); target(driver, .002); target(driver, .003);
        require(driver.targetSnapshot().q[0] == .003, "old target retained");
        require(driver.targetSnapshot().sequence == 3, "sequence missing");
        require(driver.overwritten_command_count_ == 2, "overwrite count incorrect");
        require(driver.takeLatestTarget().sequence == 3, "did not consume latest");
        target(driver, .004);
        require(driver.overwritten_command_count_ == 2, "counted consumed command as dropped");
    }
    // Fresh receive time must not rescue an old source timestamp.
    {
        AuboRcmDriver driver;
        auto msg = std::make_shared<sensor_msgs::msg::JointState>();
        msg->header.stamp = rclcpp::Clock(RCL_ROS_TIME).now(); msg->header.stamp = rclcpp::Time(msg->header.stamp) - rclcpp::Duration::from_seconds(.2);
        driver.targetCallback(msg); // Wrong size is also rejected.
        require(driver.fault_latched_, "invalid command accepted");
    }
    {
        AuboRcmDriver driver;
        auto msg = std::make_shared<sensor_msgs::msg::JointState>();
        msg->header.stamp = rclcpp::Clock(RCL_ROS_TIME).now(); msg->header.stamp = rclcpp::Time(msg->header.stamp) - rclcpp::Duration::from_seconds(.2);
        msg->name.assign(kJointNames.begin(), kJointNames.end()); msg->position.assign(6, 0.);
        driver.targetCallback(msg);
        require(driver.faultReason() == "stale_target_stamp", "stale target accepted");
    }
    // Servo stalls do not block feedback; delayed success faults and never replays.
    fake_sdk::plant.reset();
    fake_sdk::plant.servo_delay_ms = 180;
    {
        AuboRcmDriver driver; begin(driver);
        await([&]{ return sends() == 1; });
        const int reads_before = fake_sdk::plant.reads;
        for (int i=0; i<24; ++i) {
            target(driver, .001 + i*.0001);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        require(fake_sdk::plant.reads > reads_before + 1, "servo blocked feedback");
        require(secondsSince(driver.feedbackSnapshot().stamp) < .060, "RTDE aged during blocked Servo RPC");
        await([&]{ return driver.fault_latched_.load() && fake_sdk::plant.exits > 0; });
        require(driver.faultReason() == "servo_rpc_overrun", "stall was not detected");
        control(driver, "disable_rcm_control"); control(driver, "enable_rcm_control");
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
        driver.stop();
        require(sends() == 1, "commands replayed after stall/fault");
    }
    // A recovery target arriving during an RPC replaces ALL intermediate targets.
    fake_sdk::plant.reset();
    fake_sdk::plant.servo_delay_ms = 40;
    {
        AuboRcmDriver driver; begin(driver);
        await([&]{ return sends() == 1; });
        target(driver, .01);
        target(driver, .02);
        target(driver, -.001); // New recovery target, not a queued third step.
        const auto recovery_sequence = driver.targetSnapshot().sequence;
        await([&]{ return sends() >= 2; });
        control(driver, "disable_rcm_control");
        driver.stop();
        require(fake_sdk::plant.sent[1] == -.001, "replayed an overwritten target");
        require(driver.last_servo_command_sequence_ == recovery_sequence, "wrong dispatched sequence");
        require(driver.overwritten_command_count_ == 2, "lost overwrite accounting during RPC");
        require(driver.servo_interval_ms_ > 0, "Servo interval missing");
    }
    // Nonzero SDK results, stalled reads, lost commands and excessive lead stop.
    for (int scenario=0; scenario<4; ++scenario) {
        fake_sdk::plant.reset();
        {
            AuboRcmDriver driver; begin(driver);
            await([&]{ return sends() >= 1; });
            if (scenario==0) fake_sdk::plant.servo_result=2;
            if (scenario==1) fake_sdk::plant.feedback_delay_ms=120;
            if (scenario==3) target(driver, .06);
            const auto until = Clock::now() + std::chrono::seconds(1);
            while (!driver.fault_latched_ && Clock::now() < until) {
                if (scenario < 2) target(driver, .001);
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
            require(driver.fault_latched_, "watchdog did not fault");
            if (scenario==3) require(driver.faultReason().find("target_lead_exceeded") == 0,
                                     "excess lead stopped for wrong reason");
            await([&]{ return fake_sdk::plant.exits > 0; });
            require(!driver.active_, "Servo remains active");
            const auto count = sends();
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
            require(sends() == count, "sent after fault");
            driver.stop();
        }
    }
    fake_sdk::plant.reset();
    {
        AuboRcmDriver driver; begin(driver);
        await([&]{ return sends() >= 1; });
        fake_sdk::plant.exit_result = -1;
        control(driver, "disable_rcm_control");
        await([&]{ return driver.fault_latched_.load(); });
        require(driver.faultReason().find("servo_exit_unconfirmed") == 0, "false stop confirmation");
        fake_sdk::plant.exit_result = 0;
        driver.stop();
    }
    // Separate client AND thread; completion requires measured convergence.
    fake_sdk::plant.reset();
    fake_sdk::plant.follow = true;
    {
        AuboRcmDriver driver;
        driver.pose_stable_s_ = .06;
        beginPose(driver, .003);
        const auto until = Clock::now() + std::chrono::seconds(2);
        while (driver.owner_mode_ != 0 && Clock::now() < until) {
            poseGoal(driver, .003);
            control(driver, "enable_rcm_control"); // Cannot steal ownership.
            target(driver, .025); // Wrong mode's mailbox is ignored.
            require(driver.desired_state_ != 1, "RCM preempted pose return");
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        require(driver.owner_mode_ == 0 && !driver.active_, "pose did not complete/exit");
        require(!driver.fault_latched_, "pose completion faulted");
        require(!driver.targetSnapshot().valid && !driver.poseTargetSnapshot().valid, "old target survived exit");
        const auto count = sends();
        require(count >= 4, "pose skipped rate-limited ramp");
        control(driver, "enable_rcm_control"); // Must wait for a NEW RCM target.
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
        require(sends() == count, "RCM consumed pose target on switch");
        target(driver, .003);
        await([&]{ return sends() > count; });
        driver.stop();
        require(fake_sdk::plant.overlaps == 0, "concurrent motion RPC detected");
        for (size_t i=0; i<count; ++i) {
            require(fake_sdk::plant.send_clients[i] == 2, "pose used RCM client");
            if (i) require(std::abs(fake_sdk::plant.sent[i] - fake_sdk::plant.sent[i-1]) <=
                           .03490658503988659 * .02 + 1e-12, "pose speed exceeded");
        }
        require(fake_sdk::plant.send_clients[count] == 1, "RCM did not use own client");
        require(fake_sdk::plant.send_threads[count] != fake_sdk::plant.send_threads[0], "workers share thread");
    }
    // Wrong-topic heartbeats cannot keep a return alive.
    fake_sdk::plant.reset();
    {
        AuboRcmDriver driver;
        beginPose(driver, .1); // Far final goal is valid, emitted steps stay near actual.
        const auto until = Clock::now() + std::chrono::seconds(1);
        while (!driver.fault_latched_ && Clock::now() < until) {
            target(driver, 0.0);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        require(driver.fault_latched_, "RCM traffic refreshed return watchdog");
        await([&]{ return driver.owner_mode_ == 0; });
        driver.stop();
        require(driver.faultReason() == "pose_return_command_stale", "wrong return watchdog fault");
    }
    // Stop during a blocked return RPC: RCM cannot acquire until exit succeeds.
    fake_sdk::plant.reset();
    fake_sdk::plant.servo_delay_ms = 90;
    {
        AuboRcmDriver driver;
        beginPose(driver, .1);
        control(driver, "disable_pose_return");
        control(driver, "enable_rcm_control");
        require(driver.owner_mode_ == 3 && driver.desired_state_ == 0, "switch overtook pending exit");
        await([&]{ return driver.fault_latched_.load() && driver.owner_mode_ == 0; });
        driver.stop();
        require(sends() == 1 && fake_sdk::plant.overlaps == 0, "old return sent after stop");
    }
    // Failed exit keeps ownership and prevents RCM from entering.
    fake_sdk::plant.reset();
    {
        AuboRcmDriver driver;
        beginPose(driver, .1);
        fake_sdk::plant.exit_result = -1;
        control(driver, "disable_pose_return");
        await([&]{ return driver.fault_latched_.load(); });
        control(driver, "enable_rcm_control");
        require(driver.owner_mode_ == 3, "released ownership without stop confirmation");
        fake_sdk::plant.exit_result = 0;
        await([&]{ return driver.owner_mode_ == 0; });
        driver.stop();
        require(fake_sdk::plant.overlaps == 0, "failed exit allowed second motion worker");
    }
    // A changed final goal requires stopping and confirming a new session.
    fake_sdk::plant.reset();
    {
        AuboRcmDriver driver;
        beginPose(driver, .1);
        poseGoal(driver, -.1);
        await([&]{ return driver.fault_latched_.load() && driver.owner_mode_ == 0; });
        driver.stop();
        require(driver.faultReason().find("pose_return_target_changed") == 0, "changed goal silently accepted");
    }
    std::cout << "PASS: latest-only, source age, independent feedback, servo stall, SDK rejection, feedback/command timeout, lead bound, fault latch, exit failure, isolated pose return, slew, completion, mode handoff\n";
}
