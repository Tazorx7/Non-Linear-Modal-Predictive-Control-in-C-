#include "nmpc/mavlink_udp_transport.hpp"

#include <common/mavlink.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <system_error>
#include <utility>

#include <arpa/inet.h>
#include <cerrno>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace nmpc {
namespace {

constexpr std::uint8_t ground_station_system_id = 255;
constexpr std::uint8_t ground_station_component_id = MAV_COMP_ID_MISSIONPLANNER;
constexpr auto heartbeat_timeout = std::chrono::seconds{3};
constexpr std::uint16_t acceleration_setpoint_mask =
    (1U << 0U) | (1U << 1U) | (1U << 2U) |
    (1U << 3U) | (1U << 4U) | (1U << 5U) |
    (1U << 10U);

bool finite(const Vector3& value) {
    return std::isfinite(value.north) && std::isfinite(value.east) &&
           std::isfinite(value.down);
}

bool finite_as_float(double value) {
    return std::isfinite(value) &&
           std::isfinite(static_cast<float>(value));
}

void check_send(ssize_t sent, std::size_t expected) {
    if (sent < 0) {
        throw std::system_error(errno, std::generic_category(), "sendto");
    }
    if (static_cast<std::size_t>(sent) != expected) {
        throw std::runtime_error("incomplete MAVLink UDP datagram send");
    }
}

}  // namespace

struct MavlinkUdpTransport::Impl {
    explicit Impl(MavlinkUdpConfig config) : config(std::move(config)) {
        if (this->config.listen_port == 0 ||
            this->config.target_system_id == 0 ||
            this->config.target_component_id == 0 ||
            this->config.telemetry_rate_hz == 0 ||
            this->config.telemetry_rate_hz > 50 ||
            this->config.max_state_age <= std::chrono::milliseconds::zero()) {
            throw std::invalid_argument("invalid MAVLink UDP transport configuration");
        }

        socket_fd = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (socket_fd < 0) {
            throw std::system_error(errno, std::generic_category(), "socket");
        }

        sockaddr_in local_address{};
        local_address.sin_family = AF_INET;
        local_address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        local_address.sin_port = htons(this->config.listen_port);
        if (::bind(socket_fd, reinterpret_cast<sockaddr*>(&local_address),
                   sizeof(local_address)) < 0) {
            const auto error = errno;
            ::close(socket_fd);
            socket_fd = -1;
            throw std::system_error(error, std::generic_category(), "bind");
        }
    }

    ~Impl() {
        if (socket_fd >= 0) {
            ::close(socket_fd);
        }
    }

    bool receive_datagram(std::chrono::milliseconds timeout) {
        pollfd descriptor{.fd = socket_fd, .events = POLLIN, .revents = 0};
        const auto timeout_count =
            std::min<std::int64_t>(timeout.count(),
                                   std::numeric_limits<int>::max());
        const int ready = ::poll(&descriptor, 1, static_cast<int>(timeout_count));
        if (ready < 0) {
            if (errno == EINTR) {
                return false;
            }
            throw std::system_error(errno, std::generic_category(), "poll");
        }
        if (ready == 0) {
            return false;
        }
        if ((descriptor.revents & POLLIN) == 0) {
            throw std::runtime_error("MAVLink UDP socket reported an unexpected poll event");
        }

        std::array<std::uint8_t, 8192> bytes{};
        sockaddr_in source{};
        socklen_t source_length = sizeof(source);
        const auto received = ::recvfrom(
            socket_fd, bytes.data(), bytes.size(), 0,
            reinterpret_cast<sockaddr*>(&source), &source_length);
        if (received < 0) {
            if (errno == EINTR) {
                return false;
            }
            throw std::system_error(errno, std::generic_category(), "recvfrom");
        }
        if (source.sin_family != AF_INET ||
            source.sin_addr.s_addr != htonl(INADDR_LOOPBACK)) {
            return true;
        }

        for (ssize_t index = 0; index < received; ++index) {
            mavlink_message_t message{};
            if (mavlink_frame_char_buffer(&rx_message, &rx_status, bytes[index],
                                          &message, nullptr) ==
                MAVLINK_FRAMING_OK) {
                handle_message(message, source);
            }
        }
        return true;
    }

    void handle_message(const mavlink_message_t& message,
                        const sockaddr_in& source) {
        if (message.sysid != config.target_system_id ||
            message.compid != config.target_component_id) {
            return;
        }

        if (!peer_address) {
            if (message.msgid != MAVLINK_MSG_ID_HEARTBEAT) {
                return;
            }
            peer_address = source;
        } else if (peer_address->sin_addr.s_addr != source.sin_addr.s_addr ||
                   peer_address->sin_port != source.sin_port) {
            return;
        }

        const auto sampled_at = std::chrono::steady_clock::now();
        if (message.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
            mavlink_heartbeat_t heartbeat{};
            mavlink_msg_heartbeat_decode(&message, &heartbeat);
            last_heartbeat = sampled_at;
            custom_mode = heartbeat.custom_mode;
            armed =
                (heartbeat.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
            if (!streams_requested) {
                send_ground_station_heartbeat();
                request_stream(MAV_DATA_STREAM_POSITION);
                request_stream(MAV_DATA_STREAM_EXTRA1);
                streams_requested = true;
            }
        } else if (message.msgid == MAVLINK_MSG_ID_LOCAL_POSITION_NED) {
            mavlink_local_position_ned_t position{};
            mavlink_msg_local_position_ned_decode(&message, &position);
            if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
                !std::isfinite(position.z) || !std::isfinite(position.vx) ||
                !std::isfinite(position.vy) || !std::isfinite(position.vz)) {
                position_sample.reset();
                throw std::runtime_error("MAVLink local position contains non-finite values");
            }
            position_sample = PositionSample{
                .position = {position.x, position.y, position.z},
                .velocity = {position.vx, position.vy, position.vz},
                .sampled_at = sampled_at,
            };
        } else if (message.msgid == MAVLINK_MSG_ID_ATTITUDE) {
            mavlink_attitude_t attitude{};
            mavlink_msg_attitude_decode(&message, &attitude);
            if (!std::isfinite(attitude.yaw)) {
                attitude_sampled_at.reset();
                throw std::runtime_error("MAVLink attitude contains a non-finite yaw");
            }
            yaw_rad = attitude.yaw;
            attitude_sampled_at = sampled_at;
        }

        maybe_send_ground_station_heartbeat(sampled_at);
    }

    void send_message(const mavlink_message_t& message) {
        if (!peer_address) {
            throw std::logic_error("MAVLink peer has not sent a heartbeat");
        }
        std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> packet{};
        const auto packet_size =
            mavlink_msg_to_send_buffer(packet.data(), &message);
        const auto sent = ::sendto(
            socket_fd, packet.data(), packet_size, 0,
            reinterpret_cast<const sockaddr*>(&*peer_address),
            sizeof(*peer_address));
        check_send(sent, packet_size);
    }

    void send_ground_station_heartbeat() {
        mavlink_message_t message{};
        mavlink_msg_heartbeat_pack(
            ground_station_system_id, ground_station_component_id, &message,
            MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
        send_message(message);
        last_ground_station_heartbeat = std::chrono::steady_clock::now();
    }

    void request_stream(std::uint8_t stream_id) {
        mavlink_message_t message{};
        mavlink_msg_request_data_stream_pack(
            ground_station_system_id, ground_station_component_id, &message,
            config.target_system_id, config.target_component_id, stream_id,
            config.telemetry_rate_hz, 1);
        send_message(message);
    }

    void maybe_send_ground_station_heartbeat(
        std::chrono::steady_clock::time_point now) {
        if (last_ground_station_heartbeat &&
            now - *last_ground_station_heartbeat >= std::chrono::seconds{1}) {
            send_ground_station_heartbeat();
        }
    }

    [[nodiscard]] std::optional<MavlinkTelemetry> telemetry(
        std::chrono::steady_clock::time_point now) const {
        if (!last_heartbeat || !position_sample || !attitude_sampled_at ||
            now < *last_heartbeat || now - *last_heartbeat > heartbeat_timeout ||
            now < position_sample->sampled_at ||
            now - position_sample->sampled_at > config.max_state_age ||
            now < *attitude_sampled_at ||
            now - *attitude_sampled_at > config.max_state_age) {
            return std::nullopt;
        }

        return MavlinkTelemetry{
            .state = {
                .position_ned_m = position_sample->position,
                .velocity_ned_mps = position_sample->velocity,
                .yaw_rad = yaw_rad,
                .frame = CoordinateFrame::local_ned,
                .sampled_at = std::min(position_sample->sampled_at,
                                       *attitude_sampled_at),
            },
            .custom_mode = custom_mode,
            .armed = armed,
        };
    }

    struct PositionSample {
        Vector3 position;
        Vector3 velocity;
        std::chrono::steady_clock::time_point sampled_at;
    };

    MavlinkUdpConfig config;
    int socket_fd{-1};
    mavlink_message_t rx_message{};
    mavlink_status_t rx_status{};
    std::optional<sockaddr_in> peer_address;
    std::optional<std::chrono::steady_clock::time_point> last_heartbeat;
    std::optional<std::chrono::steady_clock::time_point>
        last_ground_station_heartbeat;
    std::optional<PositionSample> position_sample;
    std::optional<std::chrono::steady_clock::time_point> attitude_sampled_at;
    double yaw_rad{};
    std::uint32_t custom_mode{};
    bool armed{};
    bool streams_requested{};
};

MavlinkUdpTransport::MavlinkUdpTransport(MavlinkUdpConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}

MavlinkUdpTransport::~MavlinkUdpTransport() = default;

std::optional<MavlinkTelemetry> MavlinkUdpTransport::receive(
    std::chrono::milliseconds timeout) {
    if (timeout < std::chrono::milliseconds::zero()) {
        throw std::invalid_argument("MAVLink receive timeout must not be negative");
    }

    const auto deadline = std::chrono::steady_clock::now() + timeout;
    do {
        const auto now = std::chrono::steady_clock::now();
        const auto remaining =
            now >= deadline
                ? std::chrono::milliseconds::zero()
                : std::chrono::duration_cast<std::chrono::milliseconds>(
                      deadline - now);
        if (!impl_->receive_datagram(remaining)) {
            break;
        }
        if (auto state = impl_->telemetry(std::chrono::steady_clock::now())) {
            return state;
        }
    } while (std::chrono::steady_clock::now() < deadline);

    return impl_->telemetry(std::chrono::steady_clock::now());
}

void MavlinkUdpTransport::send_setpoint(const ControlCommand& command) {
    const auto& acceleration = command.acceleration_ned_mps2;
    if (!finite(command.acceleration_ned_mps2) ||
        !finite_as_float(acceleration.north) ||
        !finite_as_float(acceleration.east) ||
        !finite_as_float(acceleration.down) ||
        !finite_as_float(command.yaw_rate_rad_s)) {
        throw std::invalid_argument("MAVLink setpoint must contain finite values");
    }
    if (std::hypot(acceleration.north, acceleration.east, acceleration.down) >
            max_acceleration_mps2 ||
        std::abs(command.yaw_rate_rad_s) > max_yaw_rate_rad_s) {
        throw std::invalid_argument("MAVLink setpoint exceeds controller input limits");
    }
    const auto now = std::chrono::steady_clock::now();
    if (!impl_->telemetry(now)) {
        throw std::logic_error(
            "cannot send a setpoint without fresh MAVLink state and heartbeat");
    }

    mavlink_message_t message{};
    mavlink_msg_set_position_target_local_ned_pack(
        ground_station_system_id, ground_station_component_id, &message, 0,
        impl_->config.target_system_id, impl_->config.target_component_id,
        MAV_FRAME_LOCAL_NED, acceleration_setpoint_mask,
        0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F,
        static_cast<float>(command.acceleration_ned_mps2.north),
        static_cast<float>(command.acceleration_ned_mps2.east),
        static_cast<float>(command.acceleration_ned_mps2.down),
        0.0F, static_cast<float>(command.yaw_rate_rad_s));
    impl_->send_message(message);
}

}  // namespace nmpc
