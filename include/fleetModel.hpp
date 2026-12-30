
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
struct Position {
    double x{};
    double y{};
};
enum class StationKind : std::uint8_t { Pickup, Shipping, Charger, Packing, Sorting, Dropoff };
struct SpawnPoint {
    std::string id;
    Position pos;
    double yaw{};
};
struct Station {
    std::string id;
    Position pos;
    double yaw{};
    StationKind kind{};
};
struct Task {
    enum class TaskStatus : std::uint8_t {
        Pending,
        Assigned,
        GoingToPickup,
        GoingToDropoff,
        Completed,
        Failed,
        Cancelled
    };
    Position pickupPos;
    Position dropPos;
    TaskStatus status{TaskStatus::Pending};
};

struct ChargingDock {
    Position pos;
    std::optional<std::size_t> robotIndex;
};

struct Robot {
    enum class RobotStatus : std::uint8_t { Idle, Busy, Charging, GoingToCharge };

    std::string robotId;
    double battery{};
    Position position{};
    RobotStatus status{};
    bool hasPosition{};
    std::optional<std::size_t> taskIndex = std::nullopt;
    std::optional<std::size_t> dockIndex = std::nullopt;
};
