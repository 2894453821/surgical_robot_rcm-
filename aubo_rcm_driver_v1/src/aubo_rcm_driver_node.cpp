#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <stdexcept>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>

#include "aubo_sdk/rpc.h"
#include "aubo_sdk/rtde.h"
#include "rcm_servo_guard.h"
#include "pose_return_step.h"

namespace {

using Clock = std::chrono::steady_clock;
using TimePoint = Clock::time_point;

constexpr std::size_t kDof = 6;
const std::array<std::string, kDof> kJointNames{{
    "shoulder_joint",
    "upperArm_joint",
    "foreArm_joint",
    "wrist1_joint",
    "wrist2_joint",
    "wrist3_joint"
}};

double secondsSince(const TimePoint& t)
{
    return std::chrono::duration<double>(Clock::now() - t).count();
}

double milliseconds(const TimePoint& begin, const TimePoint& end)
{
    return std::chrono::duration<double, std::milli>(end - begin).count();
}

struct JointSample
{
    std::array<double, kDof> q{{0, 0, 0, 0, 0, 0}};
    TimePoint stamp{};
    std::uint64_t sequence{0};
    bool valid{false};
};

class AuboRcmDriver : public rclcpp::Node
{
public:
    explicit AuboRcmDriver(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : rclcpp::Node("aubo_i5_joint_reader", options)
    {
        robot_ip_ = declare_parameter<std::string>("robot_ip", "192.168.0.3");
        robot_port_ = declare_parameter<int>("robot_port", 30004);
        username_ = declare_parameter<std::string>("username", "aubo");
        password_ = declare_parameter<std::string>("password", "123456");
        feedback_rate_hz_ = declare_parameter<double>("feedback_rate", 100.0);
        servo_rate_hz_ = declare_parameter<double>("servo_rate", 100.0);
        servo_command_time_ = declare_parameter<double>("servo_command_time", 0.01);
        servo_lookahead_time_ = declare_parameter<double>("servo_lookahead_time", 0.05);
        servo_gain_ = declare_parameter<double>("servo_gain", 100.0);
        command_timeout_s_ = declare_parameter<double>("command_timeout", 0.08);
        feedback_timeout_s_ = declare_parameter<double>("feedback_timeout", 0.100);
        max_target_lead_rad_ = declare_parameter<double>("max_target_lead_rad", 0.05);
        rpc_timeout_ms_ = declare_parameter<int>("rpc_timeout_ms", 100);
        motion_enabled_ = declare_parameter<bool>("motion_enabled", false);

        pose_speed_ = declare_parameter<double>("pose_return_max_speed", 0.03490658503988659);
        pose_tolerance_ = declare_parameter<double>("pose_return_tolerance", 0.008726646259971648);
        pose_stable_s_ = declare_parameter<double>("pose_return_stable_time", 0.5);
        pose_timeout_s_ = declare_parameter<double>("pose_return_timeout", 120.0);
        if (!std::isfinite(pose_speed_) || pose_speed_ <= 0 || pose_speed_ > 0.03490658503988659)
            throw std::invalid_argument("pose_return_max_speed must be in (0, 2 deg/s]");
        for (double value : {pose_tolerance_, pose_stable_s_, pose_timeout_s_})
            if (!std::isfinite(value) || value <= 0)
                throw std::invalid_argument("Pose-return limits must be finite and positive");

        for (double value : {feedback_rate_hz_, servo_rate_hz_, servo_command_time_,
                             servo_lookahead_time_, servo_gain_, command_timeout_s_,
                             feedback_timeout_s_, max_target_lead_rad_}) {
            if (!std::isfinite(value) || value <= 0.0)
                throw std::invalid_argument("Driver timing/lead parameters must be finite and positive");
        }
        // Pose return has its own limiter; RCM capabilities remain unchanged.
        rcl_interfaces::msg::ParameterDescriptor capability_descriptor;
        capability_descriptor.read_only = true;
        declare_parameter<bool>("rcm_speed_limit_enabled", false, capability_descriptor, true);
        declare_parameter<bool>("pose_return_supported", true, capability_descriptor, true);

        feedback_rate_hz_ = std::max(10.0, std::min(200.0, feedback_rate_hz_));
        servo_rate_hz_ = std::max(10.0, std::min(200.0, servo_rate_hz_));
        servo_command_time_ = std::max(0.005, servo_command_time_);
        servo_lookahead_time_ = std::max(0.03, std::min(0.2, servo_lookahead_time_));
        servo_gain_ = std::max(100.0, std::min(200.0, servo_gain_));
        command_timeout_s_ = std::max(0.04, command_timeout_s_);
        feedback_timeout_s_ = std::max(0.04, std::min(0.100, feedback_timeout_s_));
        max_target_lead_rad_ = std::max(0.002, max_target_lead_rad_);
        rpc_timeout_ms_ = std::max(20, std::min(1000, rpc_timeout_ms_));

        joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("/aubo_i5/joint_states", 1);
        servo_target_pub_ = create_publisher<sensor_msgs::msg::JointState>("/aubo_i5/servo_target", 1);
        pose_servo_target_pub_ = create_publisher<sensor_msgs::msg::JointState>("/aubo_i5/pose_return_servo_target", 1);
        status_pub_ = create_publisher<std_msgs::msg::String>("/aubo_i5/connection_status", rclcpp::QoS(1).transient_local());
        control_status_pub_ = create_publisher<std_msgs::msg::String>("/aubo_i5/control_status", rclcpp::QoS(1).transient_local());
        timing_pub_ = create_publisher<std_msgs::msg::String>("/aubo_i5/timing", 1);

        target_sub_ = create_subscription<sensor_msgs::msg::JointState>("/aubo_i5/joint_target_command", rclcpp::QoS(1),
            [this](sensor_msgs::msg::JointState::ConstSharedPtr message) { targetCallback(message); });
        pose_target_sub_ = create_subscription<sensor_msgs::msg::JointState>("/aubo_i5/pose_return_target", rclcpp::QoS(1),
            [this](sensor_msgs::msg::JointState::ConstSharedPtr message) { poseTargetCallback(message); });
        control_sub_ = create_subscription<std_msgs::msg::String>("/aubo_i5/control_command", rclcpp::QoS(10),
            [this](std_msgs::msg::String::ConstSharedPtr message) { controlCallback(message); });

        publishConnectionStatus("CONNECTING");
        publishControlStatus("INACTIVE|minimal_v1");
    }

    ~AuboRcmDriver()
    {
        stop();
    }

    bool start()
    {
        // RTDE owns its SDK receive thread; motion RPCs never run on that thread.
        // Only one motion worker owns Servo at a time.
        if (!connectClient(servo_client_, servo_robot_, "servo") ||
            !connectClient(pose_client_, pose_robot_, "pose_return")) {
            publishConnectionStatus("ERROR|motion_rpc_connect_failed");
            stop();
            return false;
        }
        running_.store(true);
        if (!connectRtde()) {
            publishConnectionStatus("ERROR|rtde_connect_failed");
            stop();
            return false;
        }
        monitor_thread_ = std::thread(&AuboRcmDriver::monitorLoop, this);
        servo_thread_ = std::thread(&AuboRcmDriver::servoLoop, this);
        pose_thread_ = std::thread(&AuboRcmDriver::poseReturnLoop, this);
        publishConnectionStatus("CONNECTED|minimal_v1");
        RCLCPP_INFO(get_logger(), "AUBO minimal RCM driver started: RTDE:30010 %.1f Hz, Servo RPC:30004 %.1f Hz, t=%.3f s",
                 feedback_rate_hz_, servo_rate_hz_, servo_command_time_);
        return true;
    }

    void stop()
    {
        const bool was_running = running_.exchange(false);
        desired_state_.store(0);
        if (monitor_thread_.joinable()) monitor_thread_.join();
        if (servo_thread_.joinable()) servo_thread_.join();
        if (pose_thread_.joinable()) pose_thread_.join();

        // A feedback-only run must never alter the robot's Servo mode, even
        // on shutdown. Retry only an exit left unconfirmed by our Servo thread.
        if (was_running && servo_robot_ && servo_may_be_enabled_) {
            exitServoMode("INACTIVE", "node_shutdown_retry");
        }
        if (was_running && pose_robot_ && pose_may_be_enabled_)
            exitPoseReturn("node_shutdown_retry");
        disconnectClient(pose_client_);
        disconnectClient(servo_client_);
        disconnectRtde();
    }

private:
    bool connectClient(arcs::aubo_sdk::RpcClientPtr& client,
                       arcs::common_interface::RobotInterfacePtr& robot,
                       const std::string& label)
    {
        try {
            client = std::make_shared<arcs::aubo_sdk::RpcClient>();
            client->setRequestTimeout(rpc_timeout_ms_);
            client->setLogHandler(
                [this, label](int level, const char*, int, const std::string& message) {
                    if (level <= 1) {
                        RCLCPP_ERROR_STREAM_THROTTLE(get_logger(), *get_clock(), 1000, "AUBO SDK[" << label << "]: " << message);
                    } else if (level == 2) {
                        RCLCPP_WARN_STREAM_THROTTLE(get_logger(), *get_clock(), 1000, "AUBO SDK[" << label << "]: " << message);
                    }
                });

            int result = client->connect(robot_ip_, robot_port_);
            if (result != 0) {
                RCLCPP_ERROR(get_logger(), "AUBO %s RPC connect failed: code=%d", label.c_str(), result);
                return false;
            }
            result = client->login(username_, password_);
            if (result != 0) {
                RCLCPP_ERROR(get_logger(), "AUBO %s RPC login failed: code=%d", label.c_str(), result);
                return false;
            }
            const auto names = client->getRobotNames();
            if (names.empty()) {
                RCLCPP_ERROR(get_logger(), "AUBO %s RPC returned no robot names", label.c_str());
                return false;
            }
            robot = client->getRobotInterface(names.front());
            if (!robot) {
                RCLCPP_ERROR(get_logger(), "AUBO %s robot interface is null", label.c_str());
                return false;
            }
            RCLCPP_INFO(get_logger(), "AUBO %s RPC connected: robot=%s", label.c_str(), names.front().c_str());
            return true;
        } catch (const arcs::common_interface::AuboException& e) {
            RCLCPP_ERROR(get_logger(), "AUBO %s RPC exception code=%d: %s", label.c_str(), e.code(), e.what());
        } catch (const std::exception& e) {
            RCLCPP_ERROR(get_logger(), "AUBO %s RPC exception: %s", label.c_str(), e.what());
        }
        return false;
    }

    void disconnectClient(arcs::aubo_sdk::RpcClientPtr& client)
    {
        if (!client) return;
        try {
            if (client->hasLogined()) client->logout();
            if (client->hasConnected()) client->disconnect();
        } catch (...) {
        }
        client.reset();
    }

    void publishConnectionStatus(const std::string& text)
    {
        std_msgs::msg::String msg;
        msg.data = text + "|ip=" + robot_ip_;
        status_pub_->publish(msg);
    }

    void publishControlStatus(const std::string& text)
    {
        std_msgs::msg::String msg;
        msg.data = text;
        control_status_pub_->publish(msg);
    }

    void requestFault(const std::string& reason)
    {
        {
            std::lock_guard<std::mutex> lock(fault_mutex_);
            fault_reason_ = reason;
        }
        fault_latched_.store(true);
        desired_state_.store(2);
    }

    std::string faultReason()
    {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        return fault_reason_;
    }

    void targetCallback(const sensor_msgs::msg::JointState::ConstSharedPtr& msg)
    {
        receiveTarget(msg, 1, target_mutex_, latest_target_, last_target_stamp_, target_accept_after_);
    }

    void poseTargetCallback(const sensor_msgs::msg::JointState::ConstSharedPtr& msg)
    {
        receiveTarget(msg, 3, pose_target_mutex_, pose_target_, last_pose_target_stamp_, pose_accept_after_);
    }

    void receiveTarget(const sensor_msgs::msg::JointState::ConstSharedPtr& msg, int mode,
                       std::mutex& mutex, JointSample& slot, rclcpp::Time& last_stamp,
                       const rclcpp::Time& accept_after)
    {
        std::lock_guard<std::mutex> lock(mutex);
        // Other mode's traffic never updates this session or its watchdog.
        if (owner_mode_.load() != 0 && owner_mode_.load() != mode) return;
        if (accept_after.nanoseconds() != 0 && rclcpp::Time(msg->header.stamp) <= accept_after) return;
        if (msg->name.size() != kDof || msg->position.size() != kDof) {
            requestFault("invalid_target_size");
            return;
        }

        const double age = (now() - msg->header.stamp).seconds();
        if (rclcpp::Time(msg->header.stamp).nanoseconds() == 0 || !rcm_guard::fresh(age, command_timeout_s_)) {
            requestFault("stale_target_stamp");
            return;
        }
        if (last_stamp.nanoseconds() != 0 && rclcpp::Time(msg->header.stamp) <= last_stamp) {
            requestFault("out_of_order_target");
            return;
        }
        last_stamp = msg->header.stamp;
        JointSample target;
        for (std::size_t i = 0; i < kDof; ++i) {
            const auto it = std::find(msg->name.begin(), msg->name.end(), kJointNames[i]);
            if (it == msg->name.end()) {
                requestFault("missing_joint|" + kJointNames[i]);
                return;
            }
            const std::size_t index = static_cast<std::size_t>(std::distance(msg->name.begin(), it));
            const double q = msg->position[index];
            if (!std::isfinite(q)) {
                requestFault("non_finite_target");
                return;
            }
            target.q[i] = q;
        }
        target.stamp = Clock::now() - std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(age));
        target.sequence = mode == 1 ? ++target_sequence_ : ++pose_target_sequence_;
        target.valid = true;

        if (mode == 1 && slot.valid && slot.sequence > taken_target_sequence_)
            ++overwritten_command_count_;
        slot = target;  // per-mode overwrite: no command queue
    }

    void controlCallback(const std_msgs::msg::String::ConstSharedPtr& msg)
    {
        std::lock_guard<std::mutex> lock(mode_mutex_);
        if (fault_latched_.load()) {
            publishControlStatus("FAULT|" + faultReason() + "|restart_required");
            return;
        }
        if (msg->data == "fault_rcm_control") {
            requestFault("upper_rcm_protection");
            return;
        }
        const int mode = (msg->data == "enable_pose_return" || msg->data == "disable_pose_return") ? 3 : 1;
        if (msg->data == "enable_rcm_control" || msg->data == "enable_pose_return") {
            if (!motion_enabled_) {
                publishControlStatus("ERROR|motion_disabled");
                return;
            }
            if ((owner_mode_.load() != 0 && desired_state_.load() == 0) ||
                (owner_mode_.load() != 0 && owner_mode_.load() != mode) ||
                (desired_state_.load() != 0 && desired_state_.load() != mode)) {
                publishControlStatus("REJECTED|mode_busy|disable_current_mode_first");
                return;
            }
            desired_state_.store(mode);
        } else if (msg->data == "disable_rcm_control" || msg->data == "disable_pose_return") {
            if (owner_mode_.load() == mode || desired_state_.load() == mode) {
                desired_state_.store(0);
                if (owner_mode_.load() == 0) {
                    clearTargets();
                    publishControlStatus("INACTIVE|enable_cancelled");
                }
            } else if (owner_mode_.load() == 0 && desired_state_.load() == 0) {
                clearTargets();
                publishControlStatus("INACTIVE|already_disabled");
            }
        }
    }

    // The lock protects only ownership transitions, never an RPC or wait.
    bool claimMode(int mode)
    {
        std::lock_guard<std::mutex> lock(mode_mutex_);
        if (owner_mode_.load() != 0 || desired_state_.load() != mode || fault_latched_.load())
            return false;
        owner_mode_.store(mode);
        return true;
    }

    void clearTargets()
    {
        // Called while mode_mutex_ is held. Callbacks never take mode_mutex_.
        std::lock_guard<std::mutex> rcm_lock(target_mutex_);
        std::lock_guard<std::mutex> pose_lock(pose_target_mutex_);
        latest_target_.valid = pose_target_.valid = false;
        target_accept_after_ = pose_accept_after_ = now();
    }

    void releaseMode(int mode, const std::string& reason)
    {
        std::lock_guard<std::mutex> lock(mode_mutex_);
        clearTargets();
        if (desired_state_.load() == mode) desired_state_.store(0);
        active_.store(false);
        // A new enable cannot overtake this exit acknowledgement.
        publishControlStatus((fault_latched_.load() ? "FAULT|" : "INACTIVE|") +
                             (fault_latched_.load() ? faultReason() : reason));
        owner_mode_.store(0);
    }

    JointSample poseTargetSnapshot()
    {
        std::lock_guard<std::mutex> lock(pose_target_mutex_);
        return pose_target_;
    }

    JointSample feedbackSnapshot()
    {
        std::lock_guard<std::mutex> lock(feedback_mutex_);
        return latest_feedback_;
    }

    JointSample targetSnapshot()
    {
        std::lock_guard<std::mutex> lock(target_mutex_);
        return latest_target_;
    }

    bool connectRtde()
    {
        try {
            rtde_client_ = std::make_shared<arcs::aubo_sdk::RtdeClient>();
            if (rtde_client_->connect(robot_ip_, 30010) != 0 ||
                rtde_client_->login(username_, password_) != 0)
                throw std::runtime_error("RTDE connect/login failed");
            rtde_channel_ = rtde_client_->setTopic(false, {"R1_actual_q"}, feedback_rate_hz_, 0);
            if (rtde_channel_ < 0)
                throw std::runtime_error("RTDE R1_actual_q recipe rejected");
            if (rtde_client_->subscribe(rtde_channel_,
                    [this](arcs::aubo_sdk::InputParser& parser) { rtdeFeedback(parser); }) != 0)
                throw std::runtime_error("RTDE subscribe failed");
            return true;
        } catch (const std::exception& e) {
            RCLCPP_ERROR(get_logger(), "AUBO RTDE setup failed: %s", e.what());
            return false;
        }
    }

    void disconnectRtde()
    {
        if (!rtde_client_) return;
        // running_ is already false. Destroy/join the SDK receiver while all
        // callback state is still alive; no callback may outlive this driver.
        try {
            if (rtde_channel_ >= 0) rtde_client_->removeTopic(false, rtde_channel_);
            if (rtde_client_->hasLogined()) rtde_client_->logout();
            if (rtde_client_->hasConnected()) rtde_client_->disconnect();
        } catch (...) {}
        rtde_client_.reset();
        rtde_channel_ = -1;
    }

    void rtdeFeedback(arcs::aubo_sdk::InputParser& parser)
    {
        const auto received = Clock::now();
        const auto source_stamp = now();
        if (!running_.load()) return;
        try {
            const auto q = parser.popVectorDouble();
            if (q.size() != kDof) {
                requestFault("invalid_rtde_feedback_size");
                return;
            }
            JointSample sample;
            for (std::size_t i = 0; i < kDof; ++i) {
                if (!std::isfinite(q[i])) {
                    requestFault("non_finite_rtde_feedback");
                    return;
                }
                sample.q[i] = q[i];
            }
            sample.stamp = received; // Monotonic receive time, never an RPC time.
            sample.valid = true;
            {
                std::lock_guard<std::mutex> lock(feedback_mutex_);
                sample.sequence = latest_feedback_.sequence + 1;
                latest_feedback_ = sample;
            }
            sensor_msgs::msg::JointState msg;
            // ROS 2 Header has no seq. Unique source stamps identify fresh frames;
            // the internal RTDE sequence is exposed in timing diagnostics.
            msg.header.stamp = source_stamp;
            msg.name.assign(kJointNames.begin(), kJointNames.end());
            msg.position.assign(sample.q.begin(), sample.q.end());
            joint_pub_->publish(msg); // One publication per received actual_q frame.
        } catch (const std::exception&) {
            requestFault("rtde_feedback_parse_failed");
        }
    }

    void monitorLoop()
    {
        bool fault_reported = false;
        while (running_.load() && rclcpp::ok()) {
            const auto feedback = feedbackSnapshot();
            if (active_.load() && (!feedback.valid || secondsSince(feedback.stamp) > feedback_timeout_s_))
                requestFault("rtde_feedback_stale");
            const bool fault_event = fault_latched_.load() && !fault_reported;
            // Preserve a driver-side fault snapshot even without rosbag; it
            // distinguishes fresh RTDE + lost commands from RTDE loss itself.
            publishTimingIfDue(fault_event);
            fault_reported = fault_reported || fault_event;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }

    JointSample takeLatestTarget()
    {
        std::lock_guard<std::mutex> lock(target_mutex_);
        taken_target_sequence_ = latest_target_.sequence;
        return latest_target_; // Release lock before validation and any RPC.
    }

    bool enterServoMode()
    {
        const JointSample feedback = feedbackSnapshot();
        if (!feedback.valid || secondsSince(feedback.stamp) > feedback_timeout_s_) {
            publishControlStatus("WAITING|fresh_feedback");
            return false;
        }

        // Require a fresh external target before enabling. The existing upper
        // RCM controller continuously publishes the measured pose during entry.
        const JointSample target = targetSnapshot();
        if (!target.valid || secondsSince(target.stamp) > command_timeout_s_) {
            publishControlStatus("WAITING|fresh_rcm_target");
            return false;
        }

        if (!targetLeadSafe(feedback, target, nullptr)) {
            requestFault("target_lead_exceeded_on_enable");
            return false;
        }
        try {
            servo_may_be_enabled_ = true;
            const int result = servo_robot_->getMotionControl()->setServoModeSelect(1);
            if (result != 0) {
                requestFault("servo_mode_enter_failed|code=" + std::to_string(result));
                return false;
            }
        } catch (const std::exception& e) {
            requestFault(std::string("servo_mode_enter_exception|") + e.what());
            return false;
        }

        last_servo_success_ = Clock::now();
        active_.store(true);
        publishControlStatus("ACTIVE|rcm_six_axis_unlimited|minimal_v1");
        RCLCPP_WARN(get_logger(), "AUBO minimal RCM ServoJ enabled");
        return true;
    }

    void exitServoMode(const std::string& state, const std::string& reason)
    {
        active_.store(false);
        try {
            const int result = servo_robot_->getMotionControl()->setServoModeSelect(0);
            if (result != 0) {
                requestFault("servo_exit_unconfirmed|code=" + std::to_string(result));
                publishControlStatus("FAULT|" + faultReason());
                return;
            }
            servo_may_be_enabled_ = false;
        } catch (const std::exception& e) {
            requestFault(std::string("servo_exit_unconfirmed|") + e.what());
            publishControlStatus("FAULT|" + faultReason());
            return;
        }
        (void)state;
        releaseMode(1, reason);
    }

    bool targetLeadSafe(const JointSample& feedback,
                        const JointSample& target,
                        double* worst_lead) const
    {
        const double worst = rcm_guard::targetLead(feedback.q, target.q);
        if (worst_lead) *worst_lead = worst;
        return worst <= max_target_lead_rad_;
    }

    void servoLoop()
    {
        const auto period = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(1.0 / servo_rate_hz_));
        auto next = Clock::now();
        TimePoint enable_started{};

        while (running_.load() && rclcpp::ok()) {
            if (claimMode(1)) enable_started = Clock::now();
            if (owner_mode_.load() != 1) {
                if (fault_latched_.load() && owner_mode_.load() == 0)
                    publishControlStatus("FAULT|" + faultReason());
                next = rcm_guard::nextDeadline(next, Clock::now(), period);
                std::this_thread::sleep_until(next);
                continue;
            }
            const int desired = fault_latched_.load() ? 2 : desired_state_.load();

            if (desired == 2) {
                if (servo_may_be_enabled_) {
                    exitServoMode("FAULT", faultReason());
                } else {
                    releaseMode(1, faultReason());
                }
            } else if (desired == 0) {
                if (servo_may_be_enabled_) exitServoMode("INACTIVE", "operator_request");
                else releaseMode(1, "operator_request");
            } else if (desired == 1 && !active_.load()) {
                if (secondsSince(enable_started) > 0.5) requestFault("rcm_enable_timeout");
                else enterServoMode();
            }

            if (owner_mode_.load() == 1 && active_.load() && !fault_latched_.load() && desired_state_.load() == 1) {
                const JointSample feedback = feedbackSnapshot();
                const JointSample target = takeLatestTarget();

                if (secondsSince(last_servo_success_) > rcm_guard::maxGapSeconds) {
                    requestFault("servo_send_gap_exceeded");
                } else if (!feedback.valid) {
                    requestFault("feedback_missing");
                } else if (secondsSince(feedback.stamp) > feedback_timeout_s_) {
                    std::ostringstream out;
                    out << "feedback_stale|age_ms=" << secondsSince(feedback.stamp) * 1000.0;
                    requestFault(out.str());
                } else if (!target.valid) {
                    requestFault("command_missing");
                } else if (secondsSince(target.stamp) > command_timeout_s_) {
                    std::ostringstream out;
                    out << "command_stale|age_ms=" << secondsSince(target.stamp) * 1000.0;
                    requestFault(out.str());
                } else {
                    double worst_lead = 0.0;
                    if (!targetLeadSafe(feedback, target, &worst_lead)) {
                        std::ostringstream out;
                        out << "target_lead_exceeded|lead_rad=" << worst_lead;
                        requestFault(out.str());
                    } else {
                        try {
                            const std::vector<double> q(target.q.begin(), target.q.end());
                            const auto begin = Clock::now();
                            // Rebase on the actual send, including late wakeups/entry.
                            // The next tick must not compress the ServoJ interval.
                            next = begin;
                            if (last_servo_begin_ != TimePoint{})
                                servo_interval_ms_.store(milliseconds(last_servo_begin_, begin));
                            last_servo_begin_ = begin;
                            last_servo_command_sequence_.store(target.sequence);
                            const int result = servo_robot_->getMotionControl()->servoJoint(
                                q, 0.1, 1.0,
                                servo_command_time_, servo_lookahead_time_, servo_gain_);
                            const auto end = Clock::now();
                            servo_rpc_ms_.store(milliseconds(begin, end));
                            const auto fault = rcm_guard::servoFault(result, milliseconds(begin, end) / 1000.0);
                            if (!fault.empty()) {
                                requestFault(fault);
                            } else {
                                last_servo_success_ = end;
                                sent_target_sequence_.store(target.sequence);
                                target_lead_rad_.store(worst_lead);
                                sensor_msgs::msg::JointState sent;
                                sent.header.stamp = now();
                                sent.name.assign(kJointNames.begin(), kJointNames.end());
                                sent.position.assign(target.q.begin(), target.q.end());
                                servo_target_pub_->publish(sent);
                            }
                        } catch (const arcs::common_interface::AuboException& e) {
                            requestFault("servo_sdk_exception|code=" + std::to_string(e.code()));
                        } catch (const std::exception& e) {
                            requestFault(std::string("servo_exception|") + e.what());
                        }
                    }
                }
            }

            // Fault/disable can arrive during an RPC. Exit in this iteration,
            // never send another target or wait for the next control tick.
            if (servo_may_be_enabled_ && (fault_latched_.load() || desired_state_.load() != 1))
                exitServoMode(fault_latched_.load() ? "FAULT" : "INACTIVE",
                              fault_latched_.load() ? faultReason() : "operator_request");
            next = rcm_guard::nextDeadline(next, Clock::now(), period);
            std::this_thread::sleep_until(next);
        }

        if (servo_may_be_enabled_) exitServoMode("INACTIVE", "node_shutdown");
        else if (owner_mode_.load() == 1) releaseMode(1, "node_shutdown");
    }

    void exitPoseReturn(const std::string& reason)
    {
        active_.store(false);
        if (pose_may_be_enabled_) {
            try {
                const int result = pose_robot_->getMotionControl()->setServoModeSelect(0);
                if (result != 0) {
                    requestFault("pose_return_exit_unconfirmed|code=" + std::to_string(result));
                    publishControlStatus("FAULT|" + faultReason());
                    return; // Keep ownership: RCM may not enter after an uncertain exit.
                }
                pose_may_be_enabled_ = false;
            } catch (const std::exception& e) {
                requestFault(std::string("pose_return_exit_unconfirmed|") + e.what());
                publishControlStatus("FAULT|" + faultReason());
                return;
            }
        }
        releaseMode(3, reason);
    }

    void poseReturnLoop()
    {
        const double period_s = 1.0 / servo_rate_hz_;
        const auto period = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(period_s));
        auto next = Clock::now();
        TimePoint started{}, last_send{}, settled{};
        std::uint64_t settled_feedback = 0;
        std::array<double, kDof> goal{}, command{};
        bool entered = false;

        while (running_.load() && rclcpp::ok()) {
            if (claimMode(3)) {
                started = Clock::now();
                settled = TimePoint{};
                settled_feedback = 0;
                entered = false;
            }
            if (owner_mode_.load() == 3) {
                if (fault_latched_.load() || desired_state_.load() != 3) {
                    exitPoseReturn(fault_latched_.load() ? faultReason() : "pose_return_cancelled");
                } else {
                    const JointSample feedback = feedbackSnapshot();
                    const JointSample target = poseTargetSnapshot();
                    const bool fresh_feedback = feedback.valid && secondsSince(feedback.stamp) <= feedback_timeout_s_;
                    const bool fresh_target = target.valid && secondsSince(target.stamp) <= command_timeout_s_;
                    if (!entered && (!fresh_feedback || !fresh_target)) {
                        publishControlStatus("WAITING|fresh_pose_return_data");
                        if (secondsSince(started) > 0.5) requestFault("pose_return_enable_timeout");
                    } else if (!fresh_feedback || !fresh_target) {
                        requestFault(!fresh_feedback ? "pose_return_feedback_stale" : "pose_return_command_stale");
                    } else if (secondsSince(started) > pose_timeout_s_) {
                        requestFault("pose_return_timeout");
                    } else {
                        try {
                            if (!entered) {
                                goal = target.q;
                                command = feedback.q; // Each new session starts at measured q.
                                pose_may_be_enabled_ = true;
                                const int result = pose_robot_->getMotionControl()->setServoModeSelect(1);
                                if (result != 0) {
                                    requestFault("pose_return_enter_failed|code=" + std::to_string(result));
                                } else {
                                    entered = true;
                                    last_send = Clock::now();
                                    active_.store(true);
                                    publishControlStatus("ACTIVE|pose_return_slow|independent_worker");
                                }
                            }
                            if (entered && !fault_latched_.load() && desired_state_.load() == 3) {
                                if (rcm_guard::targetLead(goal, target.q) > 1e-9) {
                                    requestFault("pose_return_target_changed|stop_and_confirm_again");
                                } else if (secondsSince(last_send) > rcm_guard::maxGapSeconds) {
                                    requestFault("pose_return_send_gap_exceeded");
                                } else if (rcm_guard::targetLead(feedback.q, command) > max_target_lead_rad_ + 1e-12) {
                                    requestFault("pose_return_tracking_lead_exceeded");
                                } else if (secondsSince(feedback.stamp) > feedback_timeout_s_ ||
                                           secondsSince(target.stamp) > command_timeout_s_) {
                                    requestFault("pose_return_data_stale_after_enter");
                                } else {
                                    const auto candidate = pose_return::step(feedback.q, command, goal,
                                        pose_speed_, secondsSince(last_send), period_s, max_target_lead_rad_);
                                    const auto begin = Clock::now();
                                    // Match RCM pacing: never catch up to an old grid.
                                    next = begin;
                                    const int result = pose_robot_->getMotionControl()->servoJoint(
                                        std::vector<double>(candidate.begin(), candidate.end()), 0.1, 1.0,
                                        servo_command_time_, servo_lookahead_time_, servo_gain_);
                                    const auto end = Clock::now();
                                    pose_rpc_ms_.store(milliseconds(begin, end));
                                    const auto fault = rcm_guard::servoFault(result, milliseconds(begin, end) / 1000.0);
                                    if (!fault.empty()) {
                                        requestFault("pose_return_" + fault);
                                    } else {
                                        command = candidate;
                                        last_send = begin; // Time between sends; never accumulate overrun credit.
                                        sensor_msgs::msg::JointState sent;
                                        sent.header.stamp = now();
                                        sent.name.assign(kJointNames.begin(), kJointNames.end());
                                        sent.position.assign(command.begin(), command.end());
                                        pose_servo_target_pub_->publish(sent);
                                        // Count only fresh measured frames. Reaching the ramp goal alone
                                        // never means that the physical robot has arrived.
                                        if (feedback.sequence != settled_feedback) {
                                            settled_feedback = feedback.sequence;
                                            if (rcm_guard::targetLead(command, goal) <= 1e-9 &&
                                                rcm_guard::targetLead(feedback.q, goal) <= pose_tolerance_) {
                                                if (settled == TimePoint{}) settled = Clock::now();
                                                if (secondsSince(settled) >= pose_stable_s_)
                                                    exitPoseReturn("pose_return_complete");
                                            } else {
                                                settled = TimePoint{};
                                            }
                                        }
                                    }
                                }
                            }
                        } catch (const std::exception& e) {
                            requestFault(std::string("pose_return_rpc_exception|") + e.what());
                        }
                    }
                    // Disable/fault during either RPC is acted on before sleeping.
                    if (owner_mode_.load() == 3 && (fault_latched_.load() || desired_state_.load() != 3))
                        exitPoseReturn(fault_latched_.load() ? faultReason() : "pose_return_cancelled");
                }
            }
            next = rcm_guard::nextDeadline(next, Clock::now(), period);
            std::this_thread::sleep_until(next);
        }
        if (owner_mode_.load() == 3) exitPoseReturn("node_shutdown");
    }

    void publishTimingIfDue(bool fault_event = false)
    {
        const auto now = Clock::now();
        std::lock_guard<std::mutex> lock(timing_mutex_);
        if (!fault_event && last_timing_publish_.time_since_epoch().count() != 0 &&
            std::chrono::duration<double>(now - last_timing_publish_).count() < 1.0) {
            return;
        }
        const double elapsed = last_timing_publish_ == TimePoint{} ? 0.0 :
            std::chrono::duration<double>(now - last_timing_publish_).count();
        last_timing_publish_ = now;

        const JointSample feedback = feedbackSnapshot();
        const double feedback_hz = elapsed > 0.0 ?
            (feedback.sequence - last_timing_feedback_sequence_) / elapsed : 0.0;
        last_timing_feedback_sequence_ = feedback.sequence;
        const JointSample target = targetSnapshot();
        std::ostringstream out;
        out.precision(15);
        out << "{"
            << "\"rtde_feedback_hz\":" << feedback_hz << ","
            << "\"feedback_steady_timestamp_s\":"
            << std::chrono::duration<double>(feedback.stamp.time_since_epoch()).count() << ","
            << "\"servo_interval_ms\":" << servo_interval_ms_.load() << ","
            << "\"command_sequence\":" << target.sequence << ","
            << "\"last_servo_command_sequence\":" << last_servo_command_sequence_.load() << ","
            << "\"dropped_or_overwritten_command_count\":" << overwritten_command_count_.load() << ","
            << "\"servo_rpc_ms\":" << servo_rpc_ms_.load() << ","
            << "\"feedback_age_ms\":"
            << (feedback.valid ? secondsSince(feedback.stamp) * 1000.0 : -1.0) << ","
            << "\"command_age_ms\":"
            << (target.valid ? secondsSince(target.stamp) * 1000.0 : -1.0) << ","
            << "\"feedback_sequence\":" << feedback.sequence << ","
            << "\"target_sequence\":" << target.sequence << ","
            << "\"sent_target_sequence\":" << sent_target_sequence_.load() << ","
            << "\"target_lead_rad\":" << target_lead_rad_.load() << ","
            << "\"fault_latched\":" << (fault_latched_.load() ? "true" : "false") << ","
            << "\"owner_mode\":" << owner_mode_.load() << ","
            << "\"pose_return_rpc_ms\":" << pose_rpc_ms_.load() << ","
            << "\"active\":" << (active_.load() ? "true" : "false")
            << "}";
        std_msgs::msg::String msg;
        msg.data = out.str();
        timing_pub_->publish(msg);
        if (fault_event)
            RCLCPP_ERROR_STREAM_THROTTLE(get_logger(), *get_clock(), 1000, "AUBO driver fault: " << faultReason()
                                     << " | timing=" << msg.data);
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr servo_target_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pose_servo_target_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr control_status_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr timing_pub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr target_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr control_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr pose_target_sub_;

    std::string robot_ip_;
    int robot_port_{30004};
    std::string username_;
    std::string password_;
    double feedback_rate_hz_{100.0};
    double servo_rate_hz_{100.0};
    double servo_command_time_{0.01};
    double servo_lookahead_time_{0.05};
    double servo_gain_{100.0};
    double command_timeout_s_{0.08};
    double feedback_timeout_s_{0.100};
    double max_target_lead_rad_{0.05};
    int rpc_timeout_ms_{100};
    bool motion_enabled_{false};
    double pose_speed_{0.03490658503988659};
    double pose_tolerance_{0.008726646259971648};
    double pose_stable_s_{0.5};
    double pose_timeout_s_{120.0};
    arcs::aubo_sdk::RpcClientPtr pose_client_;
    arcs::common_interface::RobotInterfacePtr pose_robot_;
    std::thread pose_thread_;
    bool pose_may_be_enabled_{false}; // Pose worker only, except shutdown after join.
    std::atomic<double> pose_rpc_ms_{0.0};
    std::mutex mode_mutex_;
    std::atomic<int> owner_mode_{0}; // 0 idle, 1 RCM worker, 3 pose-return worker.
    std::mutex pose_target_mutex_;
    JointSample pose_target_;
    rclcpp::Time last_pose_target_stamp_{0, 0, RCL_ROS_TIME};
    rclcpp::Time pose_accept_after_{0, 0, RCL_ROS_TIME};
    rclcpp::Time target_accept_after_{0, 0, RCL_ROS_TIME};

    arcs::aubo_sdk::RtdeClientPtr rtde_client_;
    int rtde_channel_{-1};
    arcs::aubo_sdk::RpcClientPtr servo_client_;
    arcs::common_interface::RobotInterfacePtr servo_robot_;

    std::thread monitor_thread_;
    std::thread servo_thread_;
    std::atomic<bool> running_{false};
    std::atomic<bool> active_{false};
    std::atomic<bool> fault_latched_{false};
    bool servo_may_be_enabled_{false}; // Servo thread only; includes uncertain RPC outcomes.
    TimePoint last_servo_success_{};
    rclcpp::Time last_target_stamp_{0, 0, RCL_ROS_TIME}; // Serialized by the default callback group.
    std::atomic<std::uint64_t> sent_target_sequence_{0};
    std::atomic<double> target_lead_rad_{0.0};
    std::atomic<int> desired_state_{0}; // 0 inactive, 1 RCM, 2 fault, 3 pose return

    std::mutex feedback_mutex_;
    JointSample latest_feedback_;
    std::mutex target_mutex_;
    JointSample latest_target_;
    std::atomic<std::uint64_t> target_sequence_{0};

    std::mutex fault_mutex_;
    std::string fault_reason_{"unspecified"};

    std::uint64_t taken_target_sequence_{0}; // Protected by target_mutex_.
    std::atomic<std::uint64_t> pose_target_sequence_{0};
    std::atomic<std::uint64_t> overwritten_command_count_{0};
    std::atomic<std::uint64_t> last_servo_command_sequence_{0};
    std::uint64_t last_timing_feedback_sequence_{0};
    TimePoint last_servo_begin_{}; // Servo worker only.
    std::atomic<double> servo_interval_ms_{0.0};
    std::atomic<double> servo_rpc_ms_{0.0};
    std::mutex timing_mutex_;
    TimePoint last_timing_publish_{};
};

}  // namespace

#ifndef AUBO_RCM_DRIVER_TESTING
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto driver = std::make_shared<AuboRcmDriver>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(driver);
    if (!driver->start()) {
        rclcpp::shutdown();
        return 2;
    }
    executor.spin();
    driver->stop();
    rclcpp::shutdown();
    return 0;
}

#endif
