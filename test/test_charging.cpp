#include "swarm_manager.hpp"
#include <gtest/gtest.h>

class ChargingTest : public testing::Test {
  protected:
    static void SetUpTestSuite() {
        rclcpp::init(0, nullptr);
    }
    static void TearDownTestSuite() {
        rclcpp::shutdown();
    }

    SwarmManager node;
    Robot& robot = node.robots_.at(0);
    std::vector<ChargingDock>& docks = node.warehouse_.docks;

    void SetUp() override {
        robot.hasPosition = true;
        robot.battery = 10;
        ASSERT_FALSE(docks.empty());
    }
    void reserve() {
        ASSERT_TRUE(scheduler::reserveDock(node.robots_, 0, docks));
    }
    void dispatchWithoutServer() {
        node.processBatteries();
    }
    void reject() {
        node.makeGoalResponseCallback(0, std::nullopt)(nullptr);
    }
    void finish(rclcpp_action::ResultCode code) {
        SwarmManager::GoalHandle::WrappedResult result{};
        result.code = code;
        node.makeResultCallback(0, std::nullopt)(result);
    }
    void recharge() {
        node.rechargeRobots();
    }
    void expectReleased() {
        EXPECT_EQ(robot.status, Robot::RobotStatus::Idle);
        EXPECT_FALSE(robot.dockIndex);
        for (const auto& dock : docks)
            EXPECT_FALSE(dock.robotIndex);
    }
};

TEST_F(ChargingTest, DispatchFailure) {
    dispatchWithoutServer();
    expectReleased();
}
TEST_F(ChargingTest, RejectedGoal) {
    reserve();
    reject();
    expectReleased();
}
TEST_F(ChargingTest, AbortedOrCanceledNavigation) {
    for (auto code : {rclcpp_action::ResultCode::ABORTED, rclcpp_action::ResultCode::CANCELED}) {
        reserve();
        finish(code);
        expectReleased();
    }
}
TEST_F(ChargingTest, ArrivalHoldsDockUntilFull) {
    reserve();
    finish(rclcpp_action::ResultCode::SUCCEEDED);
    recharge();
    EXPECT_EQ(robot.status, Robot::RobotStatus::Charging);
    ASSERT_TRUE(robot.dockIndex);
    EXPECT_EQ(docks[*robot.dockIndex].robotIndex, 0u);
    robot.battery = 98;
    recharge();
    EXPECT_EQ(robot.battery, 100);
    expectReleased();
}
