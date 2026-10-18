#pragma once
#include <chrono>
#include <string>
#include <memory>
#include <vector>
#include <thread>
#include <atomic>
#include <mutex>
#include <sstream>
#include <array>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <cstdint>
namespace ros {
struct Duration { double value; double toSec() const { return value; } };
struct Time {
    double value{0};
    static Time now() { Time t; t.value = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); return t; }
    bool isZero() const { return value == 0; }
    bool operator<=(Time other) const { return value <= other.value; }
    Duration operator-(Time other) const { return {value - other.value}; }
};
struct Publisher { template<class T> void publish(const T&) const {} };
struct Subscriber {};
struct TransportHints { TransportHints& tcpNoDelay() { return *this; } };
struct NodeHandle {
    NodeHandle(const char* = "") {}
    template<class T> void param(const std::string&, T& out, T value) { out = value; }
    template<class T> void setParam(const std::string&, T) {}
    template<class T> Publisher advertise(const std::string&, int, bool = false) { return {}; }
    template<class... T> Subscriber subscribe(T&&...) { return {}; }
};
inline bool ok() { return true; }
}
#define ROS_ERROR(...) ((void)0)
#define ROS_INFO(...) ((void)0)
#define ROS_WARN(...) ((void)0)
#define ROS_ERROR_THROTTLE(...) ((void)0)
#define ROS_ERROR_STREAM_THROTTLE(...) ((void)0)
#define ROS_WARN_STREAM_THROTTLE(...) ((void)0)
