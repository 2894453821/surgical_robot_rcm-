#pragma once
#include <ros/ros.h>
namespace fake_sdk {
struct Plant {
    std::atomic<int> enter_delay_ms{0};
    std::vector<std::chrono::steady_clock::time_point> send_times;
    std::atomic<int> servo_delay_ms{0}, feedback_delay_ms{0}, servo_result{0}, exit_result{0};
    std::atomic<int> reads{0}, exits{0}, client_ids{0}, enabled_client{0};
    std::atomic<int> motion_calls{0}, overlaps{0};
    std::atomic<bool> follow{false};
    std::mutex mutex;
    std::vector<double> sent;
    std::vector<int> send_clients;
    std::vector<std::thread::id> send_threads;
    std::vector<std::vector<double>> sent_vectors;
    std::vector<double> actual = std::vector<double>(6, 0.0);
    void reset() { servo_delay_ms=0; feedback_delay_ms=0; servo_result=0; exit_result=0; reads=0; exits=0; sent.clear();
        enter_delay_ms=0; send_times.clear();
        client_ids=0; enabled_client=0; motion_calls=0; overlaps=0; follow=false;
        send_clients.clear(); send_threads.clear(); sent_vectors.clear(); actual.assign(6, 0.0);
    }
};
static Plant plant;
}
namespace arcs { namespace common_interface {
struct AuboException : std::runtime_error { using std::runtime_error::runtime_error; int code() const { return -1; } };
struct MotionControl {
    int client;
    explicit MotionControl(int value) : client(value) {}
    struct Call {
        Call() { if (++fake_sdk::plant.motion_calls > 1) ++fake_sdk::plant.overlaps; }
        ~Call() { --fake_sdk::plant.motion_calls; }
    };
    int setServoModeSelect(int mode) {
        Call call;
        if (mode == 0) {
            ++fake_sdk::plant.exits;
            if (fake_sdk::plant.exit_result == 0) fake_sdk::plant.enabled_client = 0;
            return fake_sdk::plant.exit_result;
        }
        const int prior = fake_sdk::plant.enabled_client.exchange(client);
        std::this_thread::sleep_for(std::chrono::milliseconds(fake_sdk::plant.enter_delay_ms.load()));
        if (prior != 0 && prior != client) ++fake_sdk::plant.overlaps;
        return 0;
    }
    int servoJoint(const std::vector<double>& q, double, double, double, double, double) {
        Call call;
        {
            std::lock_guard<std::mutex> lock(fake_sdk::plant.mutex);
            fake_sdk::plant.sent.push_back(q[0]);
            fake_sdk::plant.send_times.push_back(std::chrono::steady_clock::now());
            fake_sdk::plant.send_clients.push_back(client);
            fake_sdk::plant.send_threads.push_back(std::this_thread::get_id());
            fake_sdk::plant.sent_vectors.push_back(q);
            if (fake_sdk::plant.follow) fake_sdk::plant.actual = q;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(fake_sdk::plant.servo_delay_ms.load()));
        return fake_sdk::plant.servo_result;
    }
};
struct RobotInterface {
    int client;
    explicit RobotInterface(int value) : client(value) {}
    std::shared_ptr<MotionControl> getMotionControl() { return std::make_shared<MotionControl>(client); }
};
using RobotInterfacePtr = std::shared_ptr<RobotInterface>;
} namespace aubo_sdk {
struct RpcClient {
    int client = ++fake_sdk::plant.client_ids;
    void setRequestTimeout(int) {}
    template<class T> void setLogHandler(T) {}
    int connect(const std::string&, int) { return 0; }
    int login(const std::string&, const std::string&) { return 0; }
    std::vector<std::string> getRobotNames() { return {"fake"}; }
    common_interface::RobotInterfacePtr getRobotInterface(const std::string&) { return std::make_shared<common_interface::RobotInterface>(client); }
    bool hasLogined() { return true; }
    bool hasConnected() { return true; }
    void logout() {}
    void disconnect() {}
};
using RpcClientPtr = std::shared_ptr<RpcClient>;
} }
