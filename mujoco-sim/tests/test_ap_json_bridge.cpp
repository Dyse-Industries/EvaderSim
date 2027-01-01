#include "ap_json_bridge.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include <string>

using evader::sim::ApJsonBridge;
using evader::sim::ApServoPacket;
using evader::sim::VehicleStateEnu;

namespace {
bool near(double a, double b, double tol = 1e-6) {
    return std::fabs(a - b) < tol;
}
}  // namespace

int main() {
    // 1. ENU -> NED
    const auto ned = ApJsonBridge::enu_to_ned({1.0, 2.0, 3.0});
    assert(near(ned[0], 2.0) && near(ned[1], 1.0) && near(ned[2], -3.0));

    // 2. FLU -> FRD
    const auto frd = ApJsonBridge::flu_to_frd({1.0, 2.0, 3.0});
    assert(near(frd[0], 1.0) && near(frd[1], -2.0) && near(frd[2], -3.0));

    // 3. Identity quaternion (facing East in ENU) -> yaw = +pi/2 in NED
    const auto rpy = ApJsonBridge::quat_enu_flu_to_ned_euler_rpy({1.0, 0.0, 0.0, 0.0});
    assert(near(rpy[0], 0.0) && near(rpy[1], 0.0) && near(rpy[2], 1.5707963267948966));

    // 4. UDP loopback round-trip (PWM in -> JSON state out)
    constexpr uint16_t kTestPort = 19092;
    ApJsonBridge bridge(kTestPort, /*lockstep=*/true);

    int client = ::socket(AF_INET, SOCK_DGRAM, 0);
    assert(client >= 0);

    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    dst.sin_port = htons(kTestPort);

    ApServoPacket tx{};
    tx.magic = ApServoPacket::kMagic;
    tx.frame_rate = 500;
    tx.frame_count = 1;
    tx.pwm.fill(1500);

    const ssize_t sent = ::sendto(
        client, &tx, sizeof(tx), 0, reinterpret_cast<sockaddr*>(&dst), sizeof(dst));
    assert(sent == static_cast<ssize_t>(sizeof(tx)));

    ApServoPacket rx{};
    assert(bridge.recv_pwm(rx));
    assert(rx.magic == ApServoPacket::kMagic);
    assert(rx.pwm[0] == 1500);

    VehicleStateEnu st{};
    st.timestamp_s = 0.002;
    st.pos_enu = {1.0, 2.0, 3.0};
    assert(bridge.send_state(st));

    char json_buf[512]{};
    const ssize_t n = ::recv(client, json_buf, sizeof(json_buf) - 1, 0);
    assert(n > 0);
    const std::string reply(json_buf, static_cast<size_t>(n));
    assert(reply.find("\"timestamp\":0.002000") != std::string::npos);
    assert(reply.find("\"position\":[2.000000,1.000000,-3.000000]") != std::string::npos);

    ::close(client);
    std::cout << "test_ap_json_bridge PASSED\n";
    return 0;
}
