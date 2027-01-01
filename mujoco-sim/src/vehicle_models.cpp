#include "vehicle_models.hpp"

#include <mujoco/mujoco.h>

#include <algorithm>

namespace evader::sim {

namespace {
double pwm_to_unit_01(uint16_t pwm) {
    return std::clamp((static_cast<double>(pwm) - 1000.0) / 1000.0, 0.0, 1.0);
}

double pwm_to_unit_sym(uint16_t pwm) {
    return std::clamp((static_cast<double>(pwm) - 1500.0) / 500.0, -1.0, 1.0);
}
}  // namespace

void QuadModel::apply_pwm(const std::array<uint16_t, 16>& pwm, mjData* d) const {
    if (!d) {
        return;
    }
    for (int i = 0; i < 4; ++i) {
        const int id = cfg_.actuator_ids[i];
        if (id >= 0) {
            d->ctrl[id] = pwm_to_unit_01(pwm[i]) * cfg_.max_thrust_per_rotor_n;
        }
    }
}

void RoverModel::apply_pwm(const std::array<uint16_t, 16>& pwm, mjData* d) const {
    if (!d) {
        return;
    }
    // ArduRover defaults: ch1 = steering, ch3 = throttle
    const double steer_rad = -pwm_to_unit_sym(pwm[0]) * cfg_.max_steer_rad;
    const double wheel_torque = pwm_to_unit_sym(pwm[2]) * cfg_.max_wheel_torque_nm;

    if (cfg_.steer_fl_id >= 0) d->ctrl[cfg_.steer_fl_id] = steer_rad;
    if (cfg_.steer_fr_id >= 0) d->ctrl[cfg_.steer_fr_id] = steer_rad;
    for (int id : cfg_.drive_ids) {
        if (id >= 0) d->ctrl[id] = wheel_torque;
    }
}

}  // namespace evader::sim
