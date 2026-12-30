#pragma once

#include "conflux_interfaces/msg/fleet_state.hpp"
#include "fleetModel.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "scheduler.hpp"
#include "warehouse.hpp"
#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

class SwarmManager : public rclcpp::Node {
    friend class ChargingTest;
    static constexpr std::size_t initialTaskCount = 100;
    static constexpr double fullBattery = 100.0;
    static constexpr double chargePerTick = 5.0;
    static constexpr unsigned taskSeed = 42;

  public:
    SwarmManager() : Node("swarm_manager") {

        fleetPublisher_ = this->create_publisher<FleetState>("/fleet/state", 10);
        const auto defaultPath = ament_index_cpp::get_package_share_directory("conflux_swarm") +
                                 "/config/warehouse_layout.json";
        warehouse_ =
            loadWarehouse(declare_parameter<std::string>("warehouse_layout_path", defaultPath));
        RCLCPP_INFO(get_logger(), "Loaded %zu stations and %zu charging docks",
                    warehouse_.stations.size(), warehouse_.docks.size());
        const auto roverCount = declare_parameter<int>("rover_count", 1);
        if (roverCount < 0)
            throw std::invalid_argument("rover_count must be nonnegative");
        registerRobots(static_cast<std::size_t>(roverCount));
        tasks_.reserve(initialTaskCount);
        for (std::size_t i = 0; i < initialTaskCount; ++i) {
            generateTask();
        }
        schedulerTimer_ = this->create_wall_timer(std::chrono::milliseconds(500), [this]() {
            processBatteries();
            processTasks();
            publishFleetState();
        });
        chargingTimer_ = create_wall_timer(std::chrono::seconds(2), [this]() { rechargeRobots(); });
    }

  private:
    rclcpp::TimerBase::SharedPtr schedulerTimer_;
    // Fleet and task data
    std::vector<Robot> robots_;
    std::vector<Task> tasks_;
    Warehouse warehouse_;
    std::vector<std::uint8_t> ready_;
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using NavClient = rclcpp_action::Client<NavigateToPose>;
    using OdomSubscriber = rclcpp::Subscription<nav_msgs::msg::Odometry>;
    using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;
    std::vector<OdomSubscriber::SharedPtr> odomSubs_;
    std::vector<NavClient::SharedPtr> navClients_;

    std::mt19937 rng_{taskSeed};
    using FleetState = conflux_interfaces::msg::FleetState;
    rclcpp::Publisher<FleetState>::SharedPtr fleetPublisher_;

    rclcpp::TimerBase::SharedPtr chargingTimer_;
    void publishFleetState() {

        FleetState state{};

        state.robots.reserve(robots_.size());
        state.tasks.reserve(tasks_.size());
        for (const Robot& robot : robots_) {
            conflux_interfaces::msg::RobotState msg{};

            msg.id = robot.robotId;
            msg.x = robot.position.x;
            msg.y = robot.position.y;
            msg.battery = robot.battery;

            msg.status = static_cast<uint8_t>(robot.status);

            msg.task_index =
                robot.taskIndex.has_value() ? static_cast<int64_t>(robot.taskIndex.value()) : -1;

            state.robots.push_back(msg);
        }

        for (std::size_t i = 0; i < tasks_.size(); ++i) {
            const Task& task = tasks_[i];

            conflux_interfaces::msg::TaskState msg{};

            msg.index = i;
            msg.status = static_cast<uint8_t>(task.status);

            msg.pickup_x = task.pickupPos.x;
            msg.pickup_y = task.pickupPos.y;

            msg.dropoff_x = task.dropPos.x;
            msg.dropoff_y = task.dropPos.y;

            state.tasks.push_back(msg);
        }

        fleetPublisher_->publish(state);
    }
    void registerRobots(std::size_t count) {

        if (count > warehouse_.spawnPoints.size()) {
            throw std::runtime_error("Not enough spawn points");
        }

        robots_.reserve(count);
        ready_.resize(count);
        navClients_.reserve(count);
        odomSubs_.reserve(count);

        for (std::size_t i = 0; i < count; ++i) {
            const SpawnPoint& spawn = warehouse_.spawnPoints[i];

            auto& robot = robots_.emplace_back();

            robot.robotId = spawn.id;
            robot.battery = fullBattery;
            robot.status = Robot::RobotStatus::Idle;

            registerRobot(i, spawn.pos);
        }
    }
    void generateTask() {
        if (warehouse_.pickupStations.empty() || warehouse_.dropoffStations.empty())
            return;

        std::uniform_int_distribution<std::size_t> pickupDist(0,
                                                              warehouse_.pickupStations.size() - 1);

        std::uniform_int_distribution<std::size_t> dropoffDist(
            0, warehouse_.dropoffStations.size() - 1);

        const Station& pickup = warehouse_.stations[warehouse_.pickupStations[pickupDist(rng_)]];

        const Station& dropoff = warehouse_.stations[warehouse_.dropoffStations[dropoffDist(rng_)]];

        Task task{};

        task.pickupPos = pickup.pos;
        task.dropPos = dropoff.pos;

        tasks_.push_back(task);
    }
    void registerRobot(std::size_t index, Position spawn) {
        const auto& robot = robots_[index];

        navClients_.push_back(rclcpp_action::create_client<NavigateToPose>(
            this, "/" + robot.robotId + "/navigate_to_pose"));

        odomSubs_.push_back(this->create_subscription<nav_msgs::msg::Odometry>(
            "/" + robot.robotId + "/odom", rclcpp::SensorDataQoS(),
            [this, index, spawn](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
                robots_[index].position.x = spawn.x + msg->pose.pose.position.x;

                robots_[index].position.y = spawn.y + msg->pose.pose.position.y;

                robots_[index].hasPosition = true;
            }));
    }
    void rechargeRobots() {
        for (std::size_t i = 0; i < robots_.size(); ++i) {
            auto& robot = robots_[i];
            if (robot.status != Robot::RobotStatus::Charging)
                continue;
            robot.battery = std::min(robot.battery + chargePerTick, fullBattery);
            if (robot.battery >= fullBattery) {
                scheduler::releaseDock(robots_, i, warehouse_.docks);
            }
        }
    }
    bool sendGoal(std::size_t index, std::optional<std::size_t> taskIndex, Position target) {
        auto& client = navClients_[index];

        try {
            if (!client->action_server_is_ready()) {
                RCLCPP_ERROR(this->get_logger(), "NAV2 NOT READY");
                return false;
            }

            NavigateToPose::Goal goal{};

            goal.pose.header.frame_id = "map";
            goal.pose.header.stamp = this->now();
            goal.pose.pose.position.x = target.x;
            goal.pose.pose.position.y = target.y;
            goal.pose.pose.orientation.w = 1.0;

            NavClient::SendGoalOptions options;

            options.goal_response_callback = makeGoalResponseCallback(index, taskIndex);

            options.result_callback = makeResultCallback(index, taskIndex);

            client->async_send_goal(goal, options);
        } catch (const std::exception& error) {
            RCLCPP_ERROR(get_logger(), "Goal dispatch failed: %s", error.what());
            return false;
        }

        return true;
    }

    NavClient::GoalResponseCallback makeGoalResponseCallback(std::size_t index,
                                                             std::optional<std::size_t> taskIndex) {
        return [this, index, taskIndex](GoalHandle::SharedPtr handle) {
            if (!handle) {
                RCLCPP_ERROR(this->get_logger(), "Robot %zu goal rejected", index);

                if (taskIndex.has_value()) {
                    // Transportation mission rejected
                    failTask(index, taskIndex.value());
                } else {
                    // Charging mission rejected
                    scheduler::releaseDock(robots_, index, warehouse_.docks);
                }

                return;
            }

            RCLCPP_INFO(this->get_logger(), "Robot %zu goal accepted", index);
        };
    }
    void processBatteries() {
        for (std::size_t i = 0; i < robots_.size(); ++i) {
            Robot& robot = robots_[i];

            if (robot.status != Robot::RobotStatus::Idle)
                continue;

            if (!robot.hasPosition)
                continue;

            if (robot.battery < scheduler::minimumTaskBattery) {
                const auto dock = scheduler::reserveDock(robots_, i, warehouse_.docks);
                if (dock && !sendGoal(i, std::nullopt, warehouse_.docks[*dock].pos)) {
                    scheduler::releaseDock(robots_, i, warehouse_.docks);
                }
            }
        }
    }
    NavClient::ResultCallback makeResultCallback(std::size_t index,
                                                 std::optional<std::size_t> taskIndex) {
        return [this, index, taskIndex](const GoalHandle::WrappedResult& result) {
            Robot& robot = robots_[index];

            // Charging mission
            if (!taskIndex.has_value()) {
                handleChargingResult(index, result);
                return;
            }

            // Transportation mission
            std::size_t id = taskIndex.value();
            Task& task = tasks_[id];

            if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
                RCLCPP_ERROR(this->get_logger(), "Navigation failed for task %zu", id);

                failTask(index, id);
                return;
            }

            switch (task.status) {
            case Task::TaskStatus::GoingToPickup: {
                task.status = Task::TaskStatus::GoingToDropoff;

                if (!sendGoal(index, id, task.dropPos)) {
                    failTask(index, id);
                }

                break;
            }

            case Task::TaskStatus::GoingToDropoff: {
                task.status = Task::TaskStatus::Completed;

                robot.status = Robot::RobotStatus::Idle;
                robot.taskIndex.reset();

                break;
            }

            default:
                break;
            }
        };
    }

    void handleChargingResult(std::size_t index, const GoalHandle::WrappedResult& result) {
        Robot& robot = robots_[index];

        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
            robot.status = Robot::RobotStatus::Charging;

            RCLCPP_INFO(this->get_logger(), "Robot %zu reached charging station", index);
        } else {
            scheduler::releaseDock(robots_, index, warehouse_.docks);

            RCLCPP_ERROR(this->get_logger(), "Robot %zu failed to reach charger", index);
        }
    }
    void failTask(std::size_t index, std::size_t taskIndex) {
        tasks_[taskIndex].status = Task::TaskStatus::Failed;

        robots_[index].status = Robot::RobotStatus::Idle;
        robots_[index].taskIndex.reset();
    }

    void processTasks() {
        RCLCPP_INFO(this->get_logger(), "Processing tasks: %zu | Robots: %zu", tasks_.size(),
                    robots_.size());
        for (std::size_t i = 0; i < robots_.size(); ++i) {
            ready_[i] = scheduler::eligible(robots_[i]) && navClients_[i]->action_server_is_ready();
        }
        for (std::size_t i = 0; i < tasks_.size(); ++i) {
            const auto robot = scheduler::reserveTask(robots_, tasks_, i, ready_);
            if (robot && !sendGoal(*robot, i, tasks_[i].pickupPos)) {
                failTask(*robot, i);
            }
        }
    }
};
