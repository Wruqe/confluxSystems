#pragma once

#include "fleetModel.hpp"
#include <vector>

namespace scheduler {
inline constexpr double minimumTaskBattery = 20.0;

[[nodiscard]] bool eligible(const Robot& robot) noexcept;

// Readiness is sampled by the caller in fleet order.
[[nodiscard]] std::optional<std::size_t> reserveTask(std::vector<Robot>& robots,
                                                     std::vector<Task>& tasks,
                                                     std::size_t taskIndex,
                                                     const std::vector<std::uint8_t>& ready);

// Robot and dock indices remain stable for the lifetime of a reservation.
[[nodiscard]] std::optional<std::size_t>
reserveDock(std::vector<Robot>& robots, std::size_t robotIndex, std::vector<ChargingDock>& docks);
void releaseDock(std::vector<Robot>& robots, std::size_t robotIndex,
                 std::vector<ChargingDock>& docks) noexcept;
} // namespace scheduler
