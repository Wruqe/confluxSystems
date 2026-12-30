#include "scheduler.hpp"
#include "geometry.hpp"
#include <limits>

namespace scheduler {
namespace {
bool available(const Robot& robot) noexcept {
    return robot.hasPosition && robot.status == Robot::RobotStatus::Idle && !robot.taskIndex &&
           !robot.dockIndex;
}
} // namespace

bool eligible(const Robot& robot) noexcept {
    return available(robot) && robot.battery >= minimumTaskBattery;
}

std::optional<std::size_t> reserveTask(std::vector<Robot>& robots, std::vector<Task>& tasks,
                                       std::size_t taskIndex,
                                       const std::vector<std::uint8_t>& ready) {
    if (taskIndex >= tasks.size() || ready.size() != robots.size())
        return std::nullopt;
    auto& task = tasks[taskIndex];
    if (task.status != Task::TaskStatus::Pending)
        return std::nullopt;

    std::optional<std::size_t> closest;
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < robots.size(); ++i) {
        if (!ready[i] || !eligible(robots[i]))
            continue;
        const double distance = geometry::distanceSquared(task.pickupPos, robots[i].position);
        if (distance < best) {
            best = distance;
            closest = i;
        }
    }
    if (closest) {
        auto& robot = robots[*closest];
        robot.taskIndex = taskIndex;
        robot.status = Robot::RobotStatus::Busy;
        task.status = Task::TaskStatus::GoingToPickup;
    }
    return closest;
}

std::optional<std::size_t> reserveDock(std::vector<Robot>& robots, std::size_t robotIndex,
                                       std::vector<ChargingDock>& docks) {
    if (robotIndex >= robots.size() || !available(robots[robotIndex]))
        return std::nullopt;
    auto& robot = robots[robotIndex];
    std::optional<std::size_t> closest;
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < docks.size(); ++i) {
        if (docks[i].robotIndex)
            continue;
        const double distance = geometry::distanceSquared(docks[i].pos, robot.position);
        if (distance < best) {
            best = distance;
            closest = i;
        }
    }
    if (closest) {
        docks[*closest].robotIndex = robotIndex;
        robot.dockIndex = closest;
        robot.status = Robot::RobotStatus::GoingToCharge;
    }
    return closest;
}

void releaseDock(std::vector<Robot>& robots, std::size_t robotIndex,
                 std::vector<ChargingDock>& docks) noexcept {
    if (robotIndex >= robots.size())
        return;
    auto& robot = robots[robotIndex];
    if (!robot.dockIndex)
        return;
    const auto index = *robot.dockIndex;
    if (index < docks.size() && docks[index].robotIndex == robotIndex) {
        docks[index].robotIndex.reset();
    }
    robot.dockIndex.reset();
    robot.status = Robot::RobotStatus::Idle;
}
} // namespace scheduler
