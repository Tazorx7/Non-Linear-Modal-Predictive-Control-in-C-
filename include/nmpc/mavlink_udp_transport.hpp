#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>

#include "nmpc/types.hpp"

namespace nmpc {

struct MavlinkUdpConfig {
    std::uint16_t listen_port{5760};
    std::uint8_t target_system_id{1};
    std::uint8_t target_component_id{1};
    std::uint16_t telemetry_rate_hz{20};
    std::chrono::milliseconds max_state_age{100};
};

struct MavlinkTelemetry {
    VehicleState state;
    std::uint32_t custom_mode{};
    bool armed{};
};

class MavlinkUdpTransport {
public:
    explicit MavlinkUdpTransport(MavlinkUdpConfig config = {});
    ~MavlinkUdpTransport();

    MavlinkUdpTransport(const MavlinkUdpTransport&) = delete;
    MavlinkUdpTransport& operator=(const MavlinkUdpTransport&) = delete;

    [[nodiscard]] std::optional<MavlinkTelemetry> receive(
        std::chrono::milliseconds timeout);
    void send_setpoint(const ControlCommand& command);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace nmpc
