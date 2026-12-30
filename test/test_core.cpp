#include "geometry.hpp"
#include "scheduler.hpp"
#include "warehouse.hpp"
#include <gtest/gtest.h>

static_assert(geometry::distanceSquared({-1, 2}, {2, -2}) == 25);

TEST(Warehouse, PreservesIndicesAndInitializesFreeDocks) {
    const auto w = loadWarehouse(TEST_LAYOUT);
    EXPECT_EQ(w.pickupStations, (std::vector<std::size_t>{1}));
    EXPECT_EQ(w.dropoffStations, (std::vector<std::size_t>{0, 3}));
    ASSERT_EQ(w.docks.size(), 1u);
    EXPECT_FALSE(w.docks[0].robotIndex);
    EXPECT_EQ(w.docks[0].pos.x, -2);
    ASSERT_EQ(w.spawnPoints.size(), 1u);
    EXPECT_EQ(w.spawnPoints[0].id, "test_bot");
    EXPECT_EQ(w.spawnPoints[0].yaw, 1.5);
    EXPECT_THROW((void)loadWarehouse(TEST_LAYOUT ".missing"), std::runtime_error);
}

TEST(Scheduler, Eligibility) {
    Robot robot{};
    robot.battery = 20;
    EXPECT_FALSE(scheduler::eligible(robot));
    robot.hasPosition = true;
    EXPECT_TRUE(scheduler::eligible(robot));
    robot.battery = 19.99;
    EXPECT_FALSE(scheduler::eligible(robot));
    robot.battery = 100;
    robot.status = Robot::RobotStatus::Charging;
    EXPECT_FALSE(scheduler::eligible(robot));
}

TEST(Scheduler, NearestReadyRobotWinsWithStableTies) {
    std::vector<Robot> robots(4);
    for (auto& robot : robots) {
        robot.hasPosition = true;
        robot.battery = 100;
    }
    robots[0].position.x = 5;
    robots[2].position.x = -1;
    robots[3].position.x = 1;
    std::vector<Task> tasks(2);
    const std::vector<std::uint8_t> ready{1, 0, 1, 1};
    EXPECT_FALSE(scheduler::reserveTask(robots, tasks, 2, ready));
    EXPECT_FALSE(scheduler::reserveTask(robots, tasks, 0, {}));
    EXPECT_EQ(scheduler::reserveTask(robots, tasks, 0, ready), 2u);
    EXPECT_EQ(robots[2].taskIndex, 0u);
    EXPECT_EQ(robots[2].status, Robot::RobotStatus::Busy);
    EXPECT_EQ(tasks[0].status, Task::TaskStatus::GoingToPickup);
    EXPECT_FALSE(scheduler::reserveTask(robots, tasks, 0, ready));
    EXPECT_EQ(scheduler::reserveTask(robots, tasks, 1, ready), 3u);
}

TEST(Scheduler, ExclusiveDocksAndRepeatedRelease) {
    std::vector<Robot> robots(3);
    for (auto& robot : robots)
        robot.hasPosition = true;
    std::vector<ChargingDock> docks(2);
    docks[0].pos.x = 5;
    EXPECT_EQ(scheduler::reserveDock(robots, 0, docks), 1u);
    EXPECT_FALSE(scheduler::reserveDock(robots, 0, docks));
    EXPECT_EQ(scheduler::reserveDock(robots, 1, docks), 0u);
    EXPECT_FALSE(scheduler::reserveDock(robots, 2, docks));
    scheduler::releaseDock(robots, 0, docks);
    EXPECT_EQ(scheduler::reserveDock(robots, 2, docks), 1u);
    scheduler::releaseDock(robots, 0, docks);
    EXPECT_EQ(docks[1].robotIndex, 2u);
}
