#include "ap_json_bridge.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace evader::sim {

ApJsonBridge::ApJsonBridge(uint16_t listen_port, bool lockstep) : lockstep_(lockstep) {
    sock_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_fd_ < 0) {
        throw std::runtime_error("ApJsonBridge: failed to create UDP socket");
    }

    int reuse = 1;
    ::setsockopt(sock_fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    if (!lockstep_) {
        int flags = ::fcntl(sock_fd_, F_GETFL, 0);
        ::fcntl(sock_fd_, F_SETFL, flags | O_NONBLOCK);
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(listen_port);

    if (::bind(sock_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(sock_fd_);
        throw std::runtime_error("ApJsonBridge: failed to bind UDP port " +
                                 std::to_string(listen_port));
    }
}

ApJsonBridge::~ApJsonBridge() {
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
    }
}

bool ApJsonBridge::recv_pwm(ApServoPacket& out) {
    // Support both SIM_JSON servo_packet_16 (40 B, magic 18458) and servo_packet_32 (72 B, magic 29569).
    constexpr uint16_t kMagic32 = 29569;
    uint8_t buf[72]{};
    sockaddr_storage src{};
    socklen_t src_len = sizeof(src);

    const ssize_t n = ::recvfrom(
        sock_fd_, buf, sizeof(buf), 0, reinterpret_cast<sockaddr*>(&src), &src_len);
    if (n != static_cast<ssize_t>(sizeof(ApServoPacket)) && n != 72) {
        return false;
    }

    std::memcpy(&out, buf, sizeof(ApServoPacket));
    if (out.magic != ApServoPacket::kMagic && out.magic != kMagic32) {
        return false;
    }

    std::memcpy(peer_addr_.data(), &src, src_len);
    peer_addr_len_ = static_cast<uint32_t>(src_len);
    has_peer_ = true;
    return true;
}

bool ApJsonBridge::send_state(const VehicleStateEnu& s) {
    if (!has_peer_) {
        return false;
    }

    const auto pos_ned = enu_to_ned(s.pos_enu);
    const auto vel_ned = enu_to_ned(s.vel_enu);
    const auto gyro_frd = flu_to_frd(s.gyro_flu);
    const auto accel_frd = flu_to_frd(s.accel_flu);
    const auto rpy_ned = quat_enu_flu_to_ned_euler_rpy(s.quat_enu_flu);

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(6)
        << "\n{\"timestamp\":" << s.timestamp_s
        << ",\"imu\":{\"gyro\":[" << gyro_frd[0] << "," << gyro_frd[1] << "," << gyro_frd[2] << "]"
        << ",\"accel_body\":[" << accel_frd[0] << "," << accel_frd[1] << "," << accel_frd[2] << "]}"
        << ",\"position\":[" << pos_ned[0] << "," << pos_ned[1] << "," << pos_ned[2] << "]"
        << ",\"attitude\":[" << rpy_ned[0] << "," << rpy_ned[1] << "," << rpy_ned[2] << "]"
        << ",\"velocity\":[" << vel_ned[0] << "," << vel_ned[1] << "," << vel_ned[2] << "]}\n";

    const std::string payload = oss.str();
    const ssize_t sent = ::sendto(
        sock_fd_,
        payload.data(),
        payload.size(),
        0,
        reinterpret_cast<const sockaddr*>(peer_addr_.data()),
        static_cast<socklen_t>(peer_addr_len_));
    return sent == static_cast<ssize_t>(payload.size());
}

std::array<double, 3> ApJsonBridge::enu_to_ned(const std::array<double, 3>& v) {
    return {v[1], v[0], -v[2]};
}

std::array<double, 3> ApJsonBridge::flu_to_frd(const std::array<double, 3>& v) {
    return {v[0], -v[1], -v[2]};
}

std::array<double, 3> ApJsonBridge::quat_enu_flu_to_ned_euler_rpy(const std::array<double, 4>& q) {
    // q = [w, x, y, z] maps body FLU -> world ENU.
    // Convert to ZYX Euler (roll, pitch, yaw) in ENU/FLU, then map to NED/FRD:
    // roll_ned = roll_enu, pitch_ned = -pitch_enu, yaw_ned = pi/2 - yaw_enu.
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    const double sinr_cosp = 2.0 * (w * x + y * z);
    const double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    const double roll_enu = std::atan2(sinr_cosp, cosr_cosp);

    const double sinp = std::clamp(2.0 * (w * y - z * x), -1.0, 1.0);
    const double pitch_enu = std::asin(sinp);

    const double siny_cosp = 2.0 * (w * z + x * y);
    const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    const double yaw_enu = std::atan2(siny_cosp, cosy_cosp);

    constexpr double kHalfPi = 1.5707963267948966;
    return {roll_enu, -pitch_enu, kHalfPi - yaw_enu};
}

}  // namespace evader::sim
