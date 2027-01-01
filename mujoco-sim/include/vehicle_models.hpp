#pragma once

#include <array>
#include <cstdint>

struct mjModel_;
struct mjData_;
using mjModel = mjModel_;
using mjData = mjData_;

namespace evader::sim {

/// Maps ArduCopter 4-rotor PWM [1000, 2000] to MuJoCo motor controls.
class QuadModel {
public:
    struct Config {
        double max_thrust_per_rotor_n{12.0};
        double torque_to_thrust_m{0.016};
        std::array<int, 4> actuator_ids{-1, -1, -1, -1};
    };

    explicit QuadModel(Config cfg) : cfg_(cfg) {}
    void apply_pwm(const std::array<uint16_t, 16>& pwm, mjData* d) const;

private:
    Config cfg_;
};

/// Maps ArduRover steering (ch1) and throttle (ch3) PWM [1000, 2000] to MuJoCo controls.
class RoverModel {
public:
    struct Config {
        double max_steer_rad{0.45};
        double max_wheel_torque_nm{4.0};
        int steer_fl_id{-1};
        int steer_fr_id{-1};
        std::array<int, 4> drive_ids{-1, -1, -1, -1}; // FL, FR, RR, RL
    };

    explicit RoverModel(Config cfg) : cfg_(cfg) {}
    void apply_pwm(const std::array<uint16_t, 16>& pwm, mjData* d) const;

private:
    Config cfg_;
};

}  // namespace evader::sim
