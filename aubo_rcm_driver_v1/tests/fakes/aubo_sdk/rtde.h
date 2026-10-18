#pragma once
#include <aubo_sdk/rpc.h>
#include <functional>
namespace arcs { namespace aubo_sdk {
struct InputParser {
    std::vector<double> values;
    std::vector<double> popVectorDouble() { return values; }
};
class RtdeClient {
    std::atomic<bool> running{false};
    std::thread receiver;
    double rate{100.0};
public:
    ~RtdeClient() { disconnect(); }
    int connect(const std::string&, int port) { return port == 30010 ? 0 : -1; }
    int login(const std::string&, const std::string&) { return 0; }
    bool hasConnected() const { return true; }
    bool hasLogined() { return true; }
    int logout() { return 0; }
    int setTopic(bool to_server, const std::vector<std::string>& names, double hz, int channel) {
        if (to_server || names != std::vector<std::string>{"R1_actual_q"} || hz != 100.) return -1;
        rate = hz;
        return channel;
    }
    int subscribe(int, std::function<void(InputParser&)> callback) {
        running = true;
        receiver = std::thread([this, callback] {
            while (running) {
                std::this_thread::sleep_for(std::chrono::milliseconds(fake_sdk::plant.feedback_delay_ms.load()));
                InputParser parser;
                {
                    std::lock_guard<std::mutex> lock(fake_sdk::plant.mutex);
                    parser.values = fake_sdk::plant.actual;
                }
                if (!running) break;
                callback(parser);
                ++fake_sdk::plant.reads;
                std::this_thread::sleep_for(std::chrono::duration<double>(1.0 / rate));
            }
        });
        return 0;
    }
    int removeTopic(bool, int) { return disconnect(); }
    int disconnect() {
        running = false;
        if (receiver.joinable()) receiver.join();
        return 0;
    }
};
using RtdeClientPtr = std::shared_ptr<RtdeClient>;
} }
