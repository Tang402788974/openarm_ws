#include <chrono>
#include <iostream>
#include <openarm/can/socket/openarm.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>
#include <stdexcept>
#include <thread>
#include <vector>

using openarm::damiao_motor::CallbackMode;
using openarm::damiao_motor::MITParam;
using openarm::damiao_motor::MotorType;

int main() {
    try {
        std::cout << "=== OpenArm CAN Example ===\n"
                  << "CAN-FD: can0\n"
                  << "Motor 1 will move +0.05 rad; other motors hold their start positions.\n";

        openarm::can::socket::OpenArm arm("can0", true);
        const std::vector<MotorType> motor_types = {
            MotorType::DM8009, MotorType::DM8009,
            MotorType::DM4340, MotorType::DM4340,
            MotorType::DM4310, MotorType::DM4310, MotorType::DM4310};
        const std::vector<uint32_t> send_ids = {1, 2, 3, 4, 5, 6, 7};
        const std::vector<uint32_t> recv_ids = {0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17};
        arm.init_arm_motors(motor_types, send_ids, recv_ids);

        arm.set_callback_mode_all(CallbackMode::STATE);
        std::cout << "Enabling motors...\n";
        arm.enable_all();
        arm.recv_all(500000);

        arm.refresh_all();
        arm.recv_all(500000);
        const auto motors = arm.get_arm().get_motors();
        if (motors.size() != 7) {
            throw std::runtime_error("Expected 7 arm motors");
        }

        std::vector<double> start_q;
        start_q.reserve(motors.size());
        for (const auto& motor : motors) {
            start_q.push_back(motor.get_position());
            std::cout << "Motor " << motor.get_send_can_id()
                      << " start position: " << motor.get_position() << " rad\n";
        }

        std::vector<double> target_q = start_q;
        target_q[0] += 0.05;
        std::cout << "Motor 1 target position: " << target_q[0] << " rad\n"
                  << "Sending MIT commands at 100 Hz for 5 seconds...\n";

        constexpr int ramp_cycles = 200;
        constexpr int hold_cycles = 300;
        for (int cycle = 0; cycle < ramp_cycles + hold_cycles; ++cycle) {
            const double alpha = cycle < ramp_cycles
                                     ? static_cast<double>(cycle + 1) / ramp_cycles
                                     : 1.0;
            std::vector<MITParam> command;
            command.reserve(7);
            for (size_t i = 0; i < target_q.size(); ++i) {
                const double q = start_q[i] + alpha * (target_q[i] - start_q[i]);
                command.push_back(MITParam{20.0, 1.0, q, 0.0, 0.0});
            }

            arm.get_arm().mit_control_all(command);
            arm.recv_all(5000);

            if (cycle % 20 == 0) {
                arm.refresh_all();
                arm.recv_all(5000);
                const auto state = arm.get_arm().get_motors();
                std::cout << "t=" << (cycle + 1) * 0.01
                          << " s, motor 1 position: " << state[0].get_position()
                          << " rad, velocity: " << state[0].get_velocity() << " rad/s\n";
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }

        std::cout << "Disabling motors...\n";
        arm.disable_all();
        arm.recv_all(500000);
        std::cout << "Done.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << '\n';
        return 1;
    }
}
