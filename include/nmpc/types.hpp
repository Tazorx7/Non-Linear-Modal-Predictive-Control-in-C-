#pragma once

#include <chrono>
#include <vector>

namespace nmpc {

using MonotonicTime = std::chrono::steady_clock::time_point;

enum class CoordinateFrame {
    unspecified,
    local_ned,
};

struct Vector3 {
    double north{};
    double east{};
    double down{};
};

struct VehicleState {
    Vector3 position_ned_m;
    Vector3 velocity_ned_mps;
    double yaw_rad{};
    CoordinateFrame frame{CoordinateFrame::unspecified};
    MonotonicTime sampled_at{};
};

struct TrajectoryReference {
    Vector3 position_ned_m;
    Vector3 velocity_ned_mps;
    double yaw_rad{};
    CoordinateFrame frame{CoordinateFrame::unspecified};
    MonotonicTime sampled_at{};
};

struct ObstacleSample {
    double time_from_now_s{};
    Vector3 center_ned_m;
    double radius_m{};
};

struct ObstaclePrediction {
    std::vector<ObstacleSample> samples;
};

struct ObstacleData {
    MonotonicTime sampled_at{};
    CoordinateFrame frame{CoordinateFrame::unspecified};
    bool coverage_valid{};
    std::vector<ObstaclePrediction> predictions;
};

struct ControlProblem {
    VehicleState state;
    TrajectoryReference reference;
    ObstacleData obstacle_data;
};

struct ControlCommand {
    Vector3 acceleration_ned_mps2;
    double yaw_rate_rad_s{};
};

inline constexpr double max_acceleration_mps2 = 2.5;
inline constexpr double max_yaw_rate_rad_s = 1.0;
inline constexpr double obstacle_safety_margin_m = 0.2;

}  // namespace nmpc
