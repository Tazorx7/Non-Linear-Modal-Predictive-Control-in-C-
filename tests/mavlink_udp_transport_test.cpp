#include "nmpc/mavlink_udp_transport.hpp"

#include <common/mavlink.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>

#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

namespace {

struct UdpSocket {
    int fd{-1};
    std::uint16_t port{};
};

UdpSocket bound_loopback_socket() {
    UdpSocket socket{.fd = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP)};
    if (socket.fd < 0) {
        throw std::runtime_error("failed to create test UDP socket");
    }

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = 0;
    if (::bind(socket.fd, reinterpret_cast<sockaddr*>(&address),
               sizeof(address)) < 0) {
        ::close(socket.fd);
        throw std::runtime_error("failed to bind test UDP socket");
    }
    socklen_t address_length = sizeof(address);
    if (::getsockname(socket.fd, reinterpret_cast<sockaddr*>(&address),
                      &address_length) < 0) {
        ::close(socket.fd);
        throw std::runtime_error("failed to inspect test UDP socket");
    }
    socket.port = ntohs(address.sin_port);
    return socket;
}

void send_message(int socket_fd, std::uint16_t target_port,
                  const mavlink_message_t& message) {
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> bytes{};
    const auto size = mavlink_msg_to_send_buffer(bytes.data(), &message);
    sockaddr_in target{};
    target.sin_family = AF_INET;
    target.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    target.sin_port = htons(target_port);
    const auto sent = ::sendto(
        socket_fd, bytes.data(), size, 0,
        reinterpret_cast<const sockaddr*>(&target), sizeof(target));
    if (sent != size) {
        throw std::runtime_error("failed to send test MAVLink datagram");
    }
}

bool receive_setpoint(int socket_fd,
                      mavlink_set_position_target_local_ned_t& setpoint) {
    timeval timeout{.tv_sec = 1, .tv_usec = 0};
    ::setsockopt(socket_fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> bytes{};

    for (int attempt = 0; attempt < 4; ++attempt) {
        const auto size = ::recvfrom(socket_fd, bytes.data(), bytes.size(), 0,
                                     nullptr, nullptr);
        if (size < 0) {
            return false;
        }
        for (ssize_t index = 0; index < size; ++index) {
            mavlink_message_t message{};
            mavlink_status_t status{};
            if (mavlink_parse_char(MAVLINK_COMM_1, bytes[index], &message,
                                   &status) &&
                message.msgid ==
                    MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED) {
                mavlink_msg_set_position_target_local_ned_decode(
                    &message, &setpoint);
                return true;
            }
        }
    }
    return false;
}

}  // namespace

int main() {
    try {
        const auto peer = bound_loopback_socket();
        const auto transport_port = bound_loopback_socket();
        ::close(transport_port.fd);
        nmpc::MavlinkUdpTransport transport({
            .listen_port = transport_port.port,
            .target_system_id = 1,
            .target_component_id = 1,
            .telemetry_rate_hz = 20,
            .max_state_age = std::chrono::milliseconds{500},
        });

        mavlink_message_t unexpected_heartbeat{};
        mavlink_msg_heartbeat_pack(
            2, 1, &unexpected_heartbeat, MAV_TYPE_QUADROTOR,
            MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0, MAV_STATE_STANDBY);
        send_message(peer.fd, transport_port.port, unexpected_heartbeat);

        mavlink_message_t heartbeat{};
        mavlink_msg_heartbeat_pack(
            1, 1, &heartbeat, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA,
            MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4, MAV_STATE_STANDBY);
        send_message(peer.fd, transport_port.port, heartbeat);

        mavlink_message_t invalid_position{};
        mavlink_msg_local_position_ned_pack(
            1, 1, &invalid_position, 10,
            std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F,
            0.0F, 0.0F, 0.0F);
        send_message(peer.fd, transport_port.port, invalid_position);

        mavlink_message_t position{};
        mavlink_msg_local_position_ned_pack(
            1, 1, &position, 10, 1.0F, 2.0F, -3.0F, 0.1F, 0.2F, -0.3F);
        send_message(peer.fd, transport_port.port, position);

        mavlink_message_t attitude{};
        mavlink_msg_attitude_pack(
            1, 1, &attitude, 10, 0.0F, 0.0F, 0.25F, 0.0F, 0.0F, 0.0F);
        send_message(peer.fd, transport_port.port, attitude);

        bool rejected_non_finite_telemetry = false;
        try {
            (void)transport.receive(std::chrono::seconds{1});
        } catch (const std::runtime_error&) {
            rejected_non_finite_telemetry = true;
        }
        if (!rejected_non_finite_telemetry) {
            std::cerr << "Non-finite MAVLink position telemetry was not rejected\n";
            ::close(peer.fd);
            return 1;
        }

        const auto telemetry = transport.receive(std::chrono::seconds{1});
        if (!telemetry || telemetry->state.frame != nmpc::CoordinateFrame::local_ned ||
            telemetry->custom_mode != 4 || telemetry->armed ||
            std::abs(telemetry->state.position_ned_m.north - 1.0) > 1e-6 ||
            std::abs(telemetry->state.velocity_ned_mps.east - 0.2) > 1e-6 ||
            std::abs(telemetry->state.yaw_rad - 0.25) > 1e-6) {
            std::cerr << "MAVLink telemetry was not converted to local NED correctly\n";
            ::close(peer.fd);
            return 1;
        }

        const nmpc::ControlCommand command{
            .acceleration_ned_mps2 = {.north = 0.5, .east = -0.25, .down = 1.0},
            .yaw_rate_rad_s = 0.3,
        };
        auto out_of_bounds = command;
        out_of_bounds.acceleration_ned_mps2.north = 3.0;
        bool rejected_acceleration = false;
        try {
            transport.send_setpoint(out_of_bounds);
        } catch (const std::invalid_argument&) {
            rejected_acceleration = true;
        }
        out_of_bounds = command;
        out_of_bounds.yaw_rate_rad_s = 1.1;
        bool rejected_yaw_rate = false;
        try {
            transport.send_setpoint(out_of_bounds);
        } catch (const std::invalid_argument&) {
            rejected_yaw_rate = true;
        }
        if (!rejected_acceleration || !rejected_yaw_rate) {
            std::cerr << "An out-of-bounds MAVLink setpoint was accepted\n";
            ::close(peer.fd);
            return 1;
        }
        out_of_bounds = command;
        out_of_bounds.yaw_rate_rad_s =
            std::numeric_limits<double>::quiet_NaN();
        bool rejected_non_finite_command = false;
        try {
            transport.send_setpoint(out_of_bounds);
        } catch (const std::invalid_argument&) {
            rejected_non_finite_command = true;
        }
        if (!rejected_non_finite_command) {
            std::cerr << "A non-finite MAVLink setpoint was accepted\n";
            ::close(peer.fd);
            return 1;
        }
        transport.send_setpoint(command);

        mavlink_set_position_target_local_ned_t setpoint{};
        if (!receive_setpoint(peer.fd, setpoint) ||
            setpoint.target_system != 1 || setpoint.target_component != 1 ||
            setpoint.coordinate_frame != MAV_FRAME_LOCAL_NED ||
            setpoint.type_mask != 1087 ||
            std::abs(setpoint.afx - 0.5F) > 1e-6F ||
            std::abs(setpoint.afy + 0.25F) > 1e-6F ||
            std::abs(setpoint.afz - 1.0F) > 1e-6F ||
            std::abs(setpoint.yaw_rate - 0.3F) > 1e-6F) {
            std::cerr << "Acceleration/yaw-rate MAVLink setpoint was malformed\n";
            ::close(peer.fd);
            return 1;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds{550});
        bool rejected_stale_state = false;
        try {
            transport.send_setpoint(command);
        } catch (const std::logic_error&) {
            rejected_stale_state = true;
        }
        if (!rejected_stale_state) {
            std::cerr << "A setpoint was sent with stale state\n";
            ::close(peer.fd);
            return 1;
        }

        ::close(peer.fd);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
