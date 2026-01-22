#include <ixwebsocket/IXWebSocket.h>
#include <nlohmann/json.hpp>

#include <condition_variable>
#include <iostream>
#include <mutex>
#include <thread>
#include <vector>

// Build hint:
// g++ -std=c++17 examples/cpp_client.cpp -lixwebsocket -lpthread -lssl -lcrypto -o cpp_client
// (include paths for ixwebsocket and nlohmann/json.hpp may be needed)

int main() {
    ix::initNetSystem();
    ix::WebSocket ws;
    ws.setUrl("ws://localhost:8765");

    std::mutex m;
    std::condition_variable cv;
    bool have_info = false;
    std::vector<std::string> actuator_names;

    ws.setOnMessageCallback([&](const ix::WebSocketMessagePtr& msg) {
        if (msg->type == ix::WebSocketMessageType::Open) {
            std::cout << "Connected, waiting for info...\n";
        } else if (msg->type == ix::WebSocketMessageType::Message) {
            try {
                auto j = nlohmann::json::parse(msg->str);
                if (j.value("type", "") == "info") {
                    std::lock_guard<std::mutex> lk(m);
                    actuator_names = j["actuator_names"].get<std::vector<std::string>>();
                    have_info = true;
                    cv.notify_all();
                } else {
                    std::cout << "Server: " << msg->str << "\n";
                }
            } catch (const std::exception& e) {
                std::cerr << "Parse error: " << e.what() << "\n";
            }
        } else if (msg->type == ix::WebSocketMessageType::Error) {
            std::cerr << "Error: " << msg->errorInfo.reason << "\n";
        }
    });

    ws.start();

    // Wait for info
    {
        std::unique_lock<std::mutex> lk(m);
        if (!cv.wait_for(lk, std::chrono::seconds(3), [&] { return have_info; })) {
            std::cerr << "Did not receive info message.\n";
            ws.stop();
            return 1;
        }
    }

    auto idx = [&](const std::string& name) -> int {
        for (size_t i = 0; i < actuator_names.size(); ++i) {
            if (actuator_names[i] == name) return static_cast<int>(i);
        }
        throw std::runtime_error("Actuator not found: " + name);
    };

    auto send_set_index = [&](const std::string& name, double value) {
        nlohmann::json j = {{"type", "set_index"}, {"index", idx(name)}, {"value", value}};
        ws.send(j.dump());
    };

    auto send_step = [&](int n) {
        nlohmann::json j = {{"type", "step"}, {"n", n}};
        ws.send(j.dump());
    };

    try {
        // Car forward
        for (auto wheel : {"wheel_fl_motor", "wheel_fr_motor", "wheel_rl_motor", "wheel_rr_motor"}) {
            send_set_index(wheel, 0.8);
        }
        // Humanoid torso pitch
        send_set_index("torso_pitch_act", 0.2);
        // Quad lift
        for (auto rotor : {"quad_t1", "quad_t2", "quad_t3", "quad_t4"}) {
            send_set_index(rotor, 12.0);
        }
        // Step ~1s
        send_step(200);
    } catch (const std::exception& e) {
        std::cerr << "Control error: " << e.what() << "\n";
    }

    std::this_thread::sleep_for(std::chrono::seconds(1));
    ws.stop();
    return 0;
}
