#pragma once

#include <array>
#include <cstdint>
#include <string>

namespace evader::sim {

/// State sent to ArduPilot SIM_JSON in MuJoCo's native ENU world / FLU body frames.
/// ApJsonBridge converts to ArduPilot's NED world / FRD body frames on the wire.
struct VehicleStateEnu {
    double timestamp_s{0.0};
    std::array<double, 3> pos_enu{0.0, 0.0, 0.0};      // [E, N, U] m
    std::array<double, 3> vel_enu{0.0, 0.0, 0.0};      // [vE, vN, vU] m/s
    std::array<double, 4> quat_enu_flu{1.0, 0.0, 0.0, 0.0}; // scalar-first [w, x, y, z]
    std::array<double, 3> gyro_flu{0.0, 0.0, 0.0};     // body angular rate [rad/s]
    std::array<double, 3> accel_flu{0.0, 0.0, 0.0};    // specific force [m/s^2]
};

/// 16-channel PWM servo command packet received from ArduPilot SIM_JSON.
struct ApServoPacket {
    static constexpr uint16_t kMagic = 18458;
    uint16_t magic{0};
    uint16_t frame_rate{0};
    uint32_t frame_count{0};
    std::array<uint16_t, 16> pwm{};
};

/// Decoupled UDP bridge for one ArduPilot SITL instance (`-f JSON`).
class ApJsonBridge {
public:
    ApJsonBridge(uint16_t listen_port, bool lockstep = true);
    ~ApJsonBridge();

    ApJsonBridge(const ApJsonBridge&) = delete;
    ApJsonBridge& operator=(const ApJsonBridge&) = delete;

    /// Receive the latest PWM packet from ArduPilot. Returns true if a valid packet arrived.
    bool recv_pwm(ApServoPacket& out);

    /// Send vehicle state to ArduPilot in NED/FRD JSON format.
    bool send_state(const VehicleStateEnu& state);

    /// Coordinate conversions (exposed for unit testing).
    static std::array<double, 3> enu_to_ned(const std::array<double, 3>& v_enu);
    static std::array<double, 3> flu_to_frd(const std::array<double, 3>& v_flu);
    static std::array<double, 3> quat_enu_flu_to_ned_euler_rpy(const std::array<double, 4>& q);

private:
    int sock_fd_{-1};
    bool lockstep_{true};
    bool has_peer_{false};
    std::array<uint8_t, 128> peer_addr_{};
    uint32_t peer_addr_len_{0};
};

}  // namespace evader::sim
