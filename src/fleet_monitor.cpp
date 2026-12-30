#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include "conflux_interfaces/msg/fleet_state.hpp"
#include "fleetModel.hpp"

#include <ftxui/component/component.hpp>
#include <ftxui/component/screen_interactive.hpp>
#include <ftxui/dom/elements.hpp>

using namespace ftxui;
using FleetState = conflux_interfaces::msg::FleetState;

const Color BLUE = Color::RGB(56, 189, 248);
const Color GREEN = Color::RGB(74, 222, 128);
const Color AMBER = Color::RGB(251, 191, 36);
const Color RED = Color::RGB(248, 113, 113);
const Color GRAY = Color::RGB(148, 163, 184);

struct StatusStyle
{
    std::string label;
    Color tint;
};

StatusStyle robotStatus(uint8_t status)
{
    switch (static_cast<Robot::RobotStatus>(status))
    {
        case Robot::RobotStatus::Idle:
            return {"IDLE", GREEN};

        case Robot::RobotStatus::Busy:
            return {"BUSY", BLUE};

        case Robot::RobotStatus::Charging:
            return {"CHARGING", AMBER};

        default:
            return {"UNKNOWN", GRAY};
    }
}

StatusStyle taskStatus(uint8_t status)
{
    switch (static_cast<::Task::TaskStatus>(status))
    {
        case ::Task::TaskStatus::Pending:
            return {"PENDING", GRAY};

        case ::Task::TaskStatus::Assigned:
            return {"ASSIGNED", BLUE};

        case ::Task::TaskStatus::GoingToPickup:
            return {"PICKUP", BLUE};

        case ::Task::TaskStatus::GoingToDropoff:
            return {"DROPOFF", BLUE};

        case ::Task::TaskStatus::Completed:
            return {"COMPLETED", GREEN};

        case ::Task::TaskStatus::Failed:
            return {"FAILED", RED};

        case ::Task::TaskStatus::Cancelled:
            return {"CANCELLED", AMBER};

        default:
            return {"UNKNOWN", GRAY};
    }
}

std::string number(double value)
{
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(1) << value;
    return stream.str();
}

Element cell(const std::string& value, int width)
{
    return text(value) | size(WIDTH, EQUAL, width);
}

Element metric(const std::string& label,
               std::size_t value,
               Color tint)
{
    return vbox({
        text(label) | color(GRAY) | center,
        text(std::to_string(value)) | color(tint) | bold | center
    }) | borderRounded | flex;
}

Element batteryBar(float battery)
{
    if (!std::isfinite(battery))
        return cell("Unknown", 17);

    float level = std::clamp(battery / 100.0f, 0.0f, 1.0f);

    Color tint = battery < 20.0f ? RED :
                 battery < 40.0f ? AMBER : GREEN;

    return hbox({
        gauge(level) | color(tint) | size(WIDTH, EQUAL, 10),
        text(" " + std::to_string(static_cast<int>(level * 100))
             + "%") | color(tint)
    }) | size(WIDTH, EQUAL, 17);
}

Element renderFleet(const FleetState& state, bool live)
{
    Elements robotRows;
    Elements taskRows;

    std::size_t idle = 0;
    std::size_t active = 0;
    std::size_t completed = 0;
    std::size_t failed = 0;
    std::size_t pending = 0;

    robotRows.push_back(hbox({
        cell("ROBOT", 14),
        cell("STATUS", 13),
        cell("BATTERY", 17),
        cell("POSITION", 20),
        cell("TASK", 8)
    }) | bold | color(GRAY));

    robotRows.push_back(separator());

    for (const auto& robot : state.robots)
    {
        auto status = robotStatus(robot.status);

        if (robot.status ==
            static_cast<uint8_t>(Robot::RobotStatus::Idle))
        {
            ++idle;
        }

        robotRows.push_back(hbox({
            cell(robot.id, 14),
            cell(status.label, 13) | color(status.tint),
            batteryBar(robot.battery),

            cell(number(robot.x) + ", " + number(robot.y), 20),

            cell(robot.task_index < 0
                ? "-"
                : std::to_string(robot.task_index), 8)
        }));
    }

    taskRows.push_back(hbox({
        cell("TASK", 10),
        cell("STATUS", 15),
        cell("PICKUP", 20),
        cell("DROPOFF", 20)
    }) | bold | color(GRAY));

    taskRows.push_back(separator());

    for (const auto& task : state.tasks)
    {
        auto status = taskStatus(task.status);

        switch (static_cast<::Task::TaskStatus>(task.status))
        {
            case ::Task::TaskStatus::Pending:
                ++pending;
                break;

            case ::Task::TaskStatus::Completed:
                ++completed;
                break;

            case ::Task::TaskStatus::Failed:
                ++failed;
                break;

            case ::Task::TaskStatus::Assigned:
            case ::Task::TaskStatus::GoingToPickup:
            case ::Task::TaskStatus::GoingToDropoff:
                ++active;
                break;

            default:
                break;
        }

        taskRows.push_back(hbox({
            cell(std::to_string(task.index), 10),
            cell(status.label, 15) | color(status.tint),

            cell(number(task.pickup_x) + ", " +
                 number(task.pickup_y), 20),

            cell(number(task.dropoff_x) + ", " +
                 number(task.dropoff_y), 20)
        }));
    }

    return vbox({
        hbox({
            text(" CONFLUX | FLEET OPERATIONS ") | bold | color(BLUE),
            filler(),
            text(live ? " LIVE " : " STALE DATA ") |
                color(live ? GREEN : RED)
        }),

        separator(),

        hbox({
            metric("ROBOTS", state.robots.size(), BLUE),
            metric("IDLE", idle, GREEN),
            metric("ACTIVE", active, BLUE),
            metric("PENDING", pending, AMBER),
            metric("COMPLETED", completed, GREEN),
            metric("FAILED", failed, RED)
        }),

        window(
            text(" Robot Registry ") | bold | color(BLUE),
            vbox(robotRows)
        ),

        window(
            text(" Task Queue ") | bold | color(BLUE),
            vbox(taskRows)
        ),

        filler(),
        separator(),

        hbox({
            text(" /fleet/state ") | color(GRAY),
            filler(),
            text(" [Q] Quit ") | color(GRAY)
        })

    }) | borderRounded;
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<rclcpp::Node>("fleet_monitor");
    auto screen = ScreenInteractive::Fullscreen();

    FleetState::ConstSharedPtr fleetState;
    std::mutex stateMutex;

    using Clock = std::chrono::steady_clock;
    Clock::time_point lastUpdate{};

    auto subscriber = node->create_subscription<FleetState>(
        "/fleet/state",
        10,
        [&](FleetState::ConstSharedPtr msg)
        {
            {
                std::lock_guard<std::mutex> lock(stateMutex);
                fleetState = msg;
                lastUpdate = Clock::now();
            }

            screen.PostEvent(Event::Custom);
        }
    );

    auto refreshTimer = node->create_wall_timer(
        std::chrono::seconds(1),
        [&]()
        {
            screen.PostEvent(Event::Custom);
        }
    );

    auto renderer = Renderer([&]
    {
        FleetState::ConstSharedPtr state;
        Clock::time_point updated;

        {
            std::lock_guard<std::mutex> lock(stateMutex);
            state = fleetState;
            updated = lastUpdate;
        }

        if (!state)
        {
            return vbox({
                text("CONFLUX") | bold | color(BLUE) | center,
                text("Waiting for fleet data...") | center,
                text("/fleet/state") | color(GRAY) | center
            }) | center;
        }

        bool live = Clock::now() - updated <
                    std::chrono::seconds(2);

        return renderFleet(*state, live);
    });

    auto component = CatchEvent(renderer, [&](Event event)
    {
        if (event == Event::Character('q') ||
            event == Event::Character('Q'))
        {
            screen.ExitLoopClosure()();
            return true;
        }

        return false;
    });

    std::thread rosThread([&]
    {
        rclcpp::spin(node);
    });

    screen.Loop(component);

    rclcpp::shutdown();
    rosThread.join();

    return 0;
}
