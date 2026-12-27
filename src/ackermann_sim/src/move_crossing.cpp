#include <ignition/msgs/boolean.pb.h>
#include <ignition/msgs/pose.pb.h>
#include <ignition/transport/Node.hh>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <thread>

int main(int argc, char** argv)
{
    if (argc != 5 && argc != 7) {
        std::cerr << "Usage: move_crossing X START_Y END_Y SECONDS [NAME END_X]\n";
        return 2;
    }
    try {
        std::array<double, 4> values{};
        for (std::size_t i = 0; i < values.size(); ++i) {
            char* tail = nullptr;
            values[i] = std::strtod(argv[i + 1], &tail);
            if (*tail != '\0' || tail == argv[i + 1] || !std::isfinite(values[i])) {
                throw std::invalid_argument("Non-finite or invalid motion input");
            }
        }
        const auto [x, start_y, end_y, duration] = values;
        if (duration <= 0.0 || duration > 10.0) {
            throw std::invalid_argument("Motion duration must be in (0, 10] s");
        }
        ignition::transport::Node channel;
        const auto initial = std::chrono::steady_clock::now();
        const int samples = argc == 7 ? static_cast<int>(std::ceil(duration * 20)) : 8;
        const double end_x = argc == 7 ? std::stod(argv[6]) : x;
        if (!std::isfinite(end_x)) { throw std::invalid_argument("Invalid end X"); }
        for (int i = 1; i <= samples; ++i) {
            const double ratio = static_cast<double>(i) / samples;
            std::this_thread::sleep_until(initial + std::chrono::duration<double>(duration * ratio));
            ignition::msgs::Pose pose;
            pose.set_name(argc == 7 ? argv[5] : "crossing_obstacle");
            pose.mutable_position()->set_x(x + (end_x - x) * ratio);
            const double y = start_y + (end_y - start_y) * ratio;
            pose.mutable_position()->set_y(y);
            pose.mutable_position()->set_z(0.30);
            pose.mutable_orientation()->set_w(1.0);
            ignition::msgs::Boolean response;
            bool succeeded = false;
            if (!channel.Request("/world/flat_test/set_pose", pose, 1800U, response, succeeded)
                || !succeeded || !response.data()) {
                throw std::runtime_error("Fortress set_pose rejected the crossing obstacle update");
            }
            std::cout << y << '\n';
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

