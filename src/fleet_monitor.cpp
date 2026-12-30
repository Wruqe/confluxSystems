#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <ftxui/screen/terminal.hpp>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <utility>

#include "conflux_interfaces/msg/fleet_state.hpp"
#include "fleetModel.hpp"
#include <rclcpp/rclcpp.hpp>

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

struct StatusStyle {
    std::string label;
    Color tint;
};

StatusStyle robotStatus(uint8_t status) {
    switch (static_cast<Robot::RobotStatus>(status)) {
    case Robot::RobotStatus::Idle:
        return {"IDLE", GREEN};

    case Robot::RobotStatus::Busy:
        return {"BUSY", BLUE};

    case Robot::RobotStatus::GoingToCharge:
        return {"TO DOCK", AMBER};
    case Robot::RobotStatus::Charging:
        return {"CHARGING", AMBER};

    default:
        return {"UNKNOWN", GRAY};
    }
}

StatusStyle taskStatus(uint8_t status) {
    switch (static_cast<::Task::TaskStatus>(status)) {
    case ::Task::TaskStatus::Pending:
        return {"PENDING", GRAY};

    case ::Task::TaskStatus::Assigned:
        return {"ASSIGNED", BLUE};

    case ::Task::TaskStatus::GoingToPickup:
        return {"1/2 PICKUP", BLUE};

    case ::Task::TaskStatus::GoingToDropoff:
        return {"2/2 DROP-OFF", AMBER};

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

std::string number(double value) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(1) << value;
    return stream.str();
}

Element cell(const std::string& value, int width) {
    return text(value) | size(WIDTH, EQUAL, width);
}

struct Page {
    std::size_t index{};
    std::size_t count{1};

    std::size_t begin(std::size_t total, std::size_t capacity) {
        count = total == 0 ? 1 : 1 + (total - 1) / capacity;
        index = std::min(index, count - 1);
        return index * capacity;
    }

    void previous() {
        if (index > 0)
            --index;
    }
    void next() {
        if (index + 1 < count)
            ++index;
    }
};

Element heading(const std::string& title, const Page& page) {
    return hbox(
        {text(" " + title + " ") | bold | color(BLUE), separatorLight() | flex,
         text(" " + std::to_string(page.index + 1) + "/" + std::to_string(page.count) + " ") |
             color(GRAY)});
}

using TaskState = conflux_interfaces::msg::TaskState;
using RobotState = conflux_interfaces::msg::RobotState;

const TaskState* assignedTask(const FleetState& state, const RobotState& robot) {
    if (robot.task_index < 0)
        return nullptr;
    const auto index = static_cast<std::size_t>(robot.task_index);
    if (index >= state.tasks.size() || state.tasks[index].index != index)
        return nullptr;
    return &state.tasks[index];
}

std::string targetDistance(const RobotState& robot, const TaskState& task) {
    const auto stage = static_cast<::Task::TaskStatus>(task.status);
    const bool pickup = stage == ::Task::TaskStatus::GoingToPickup;
    if (!pickup && stage != ::Task::TaskStatus::GoingToDropoff)
        return "-";
    const double x = pickup ? task.pickup_x : task.dropoff_x;
    const double y = pickup ? task.pickup_y : task.dropoff_y;
    return number(std::hypot(x - robot.x, y - robot.y)) + " m";
}

std::string position(double x, double y) {
    return number(x) + ", " + number(y);
}

Element renderFleet(const FleetState& state, bool live, Page& robots, Page& tasks) {
    const auto terminal = Terminal::Size();
    if (terminal.dimx < 60 || terminal.dimy < 12)
        return text("Resize to 60 x 12 or larger | Q quit") | center;

    // Keep both lists visible even with hundreds of pending jobs.
    constexpr int fixedRows = 9; // border, title, summary, two section labels and headers, footer
    const auto rows = static_cast<std::size_t>(terminal.dimy - fixedRows);
    const auto robotRows = std::clamp(state.robots.size(), std::size_t{1}, rows / 2);
    const auto taskRows = rows - robotRows;
    const auto firstRobot = robots.begin(state.robots.size(), robotRows);
    const auto firstTask = tasks.begin(state.tasks.size(), taskRows);
    const bool wide = terminal.dimx >= 80;
    const bool batteryGauge = terminal.dimx >= 92;

    std::size_t pending = 0, active = 0, completed = 0, failed = 0;
    for (const auto& task : state.tasks) {
        switch (static_cast<::Task::TaskStatus>(task.status)) {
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
    }
    const auto idle =
        std::count_if(state.robots.begin(), state.robots.end(), [](const auto& robot) {
            return robot.status == static_cast<uint8_t>(Robot::RobotStatus::Idle);
        });

    Elements view{
        hbox({text(" CONFLUX  /  FLEET OPERATIONS") | bold | color(BLUE), filler(),
              text(live ? " LIVE " : " STALE DATA ") | color(live ? GREEN : RED)}),
        hbox({text(" Robots " + std::to_string(state.robots.size())) | bold,
              text("  Idle " + std::to_string(idle)) | color(GREEN),
              text("  Active " + std::to_string(active)) | color(BLUE),
              text(std::string(wide ? "  Pending " : "  Wait ") + std::to_string(pending)) |
                  color(AMBER),
              text("  Done " + std::to_string(completed)) | color(GREEN),
              text(std::string(wide ? "  Failed " : "  Fail ") + std::to_string(failed)) |
                  color(RED)}),
        heading("Robot Registry", robots),
        hbox({cell(" ROBOT", 12), cell("STATUS", 11),
              cell(batteryGauge ? "BATTERY" : "BAT", batteryGauge ? 18 : 6),
              wide ? cell("POSITION", 18) : text(""), cell("TASK", 6), cell("LEG", 14),
              text("DISTANCE")}) |
            color(GRAY) | bold};
    if (state.robots.empty())
        view.push_back(text(" No registered robots") | color(GRAY));
    for (auto i = firstRobot; i < std::min(firstRobot + robotRows, state.robots.size()); ++i) {
        const auto& robot = state.robots[i];
        const auto status = robotStatus(robot.status);
        const auto* task = assignedTask(state, robot);
        const auto stage = task ? taskStatus(task->status) : StatusStyle{"-", GRAY};
        const auto battery =
            std::isfinite(robot.battery)
                ? std::to_string(std::lround(std::clamp(robot.battery, 0.f, 100.f))) + "%"
                : "?";
        view.push_back(
            hbox({cell(" " + robot.id, 12), cell(status.label, 11) | color(status.tint),
                  batteryGauge && std::isfinite(robot.battery)
                      ? gauge(std::clamp(robot.battery / 100.f, 0.f, 1.f)) |
                            size(WIDTH, EQUAL, 11) | color(robot.battery < 20 ? RED : GREEN)
                      : text(batteryGauge ? "           " : ""),
                  cell(batteryGauge ? " " + battery : battery, batteryGauge ? 7 : 6) |
                      color(robot.battery < 20 ? RED : GREEN),
                  wide ? cell(position(robot.x, robot.y), 18) : text(""),
                  cell(task ? "#" + std::to_string(task->index) : "-", 6),
                  cell(stage.label, 14) | color(stage.tint),
                  text(task ? targetDistance(robot, *task) : "-")}));
    }
    view.push_back(heading("Task Queue", tasks));
    const int posWidth = wide ? 20 : 15;
    view.push_back(
        hbox({cell(" TASK", 7), cell("PROGRESS", 15), wide ? cell("ROBOT", 14) : text(""),
              cell("PICKUP", posWidth), text("DROP-OFF")}) |
        color(GRAY) | bold);
    if (state.tasks.empty())
        view.push_back(text(" No tasks") | color(GRAY));
    for (auto i = firstTask; i < std::min(firstTask + taskRows, state.tasks.size()); ++i) {
        const auto& task = state.tasks[i];
        const auto stage = taskStatus(task.status);
        std::string owner = "-";
        if (wide) {
            for (const auto& robot : state.robots) {
                if (assignedTask(state, robot) == &task) {
                    owner = robot.id;
                    break;
                }
            }
        }
        view.push_back(
            hbox({cell(" #" + std::to_string(task.index), 7),
                  cell(stage.label, 15) | color(stage.tint), wide ? cell(owner, 14) : text(""),
                  cell(position(task.pickup_x, task.pickup_y), posWidth),
                  text(position(task.dropoff_x, task.dropoff_y))}));
    }
    view.push_back(filler());
    view.push_back(hbox({text(" ←/→ Robots   ↑/↓ Tasks   Q Quit"), filler(),
                         text(" /fleet/state ") | color(GRAY)}));
    return vbox(std::move(view)) | borderRounded;
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<rclcpp::Node>("fleet_monitor");
    auto screen = ScreenInteractive::Fullscreen();

    FleetState::ConstSharedPtr fleetState;
    std::mutex stateMutex;

    using Clock = std::chrono::steady_clock;
    Clock::time_point lastUpdate{};

    auto subscriber = node->create_subscription<FleetState>(
        "/fleet/state", 10, [&](FleetState::ConstSharedPtr msg) {
            {
                std::lock_guard<std::mutex> lock(stateMutex);
                fleetState = msg;
                lastUpdate = Clock::now();
            }

            screen.PostEvent(Event::Custom);
        });

    auto refreshTimer = node->create_wall_timer(std::chrono::seconds(1),
                                                [&]() { screen.PostEvent(Event::Custom); });

    Page robots, tasks;
    auto renderer = Renderer([&] {
        FleetState::ConstSharedPtr state;
        Clock::time_point updated;

        {
            std::lock_guard<std::mutex> lock(stateMutex);
            state = fleetState;
            updated = lastUpdate;
        }

        if (!state) {
            return vbox({text("CONFLUX") | bold | color(BLUE) | center,
                         text("Waiting for fleet data...") | center,
                         text("/fleet/state") | color(GRAY) | center}) |
                   center;
        }

        bool live = Clock::now() - updated < std::chrono::seconds(2);

        return renderFleet(*state, live, robots, tasks);
    });

    auto component = CatchEvent(renderer, [&](Event event) {
        if (event == Event::ArrowLeft) {
            robots.previous();
            return true;
        }
        if (event == Event::ArrowRight) {
            robots.next();
            return true;
        }
        if (event == Event::ArrowUp) {
            tasks.previous();
            return true;
        }
        if (event == Event::ArrowDown) {
            tasks.next();
            return true;
        }
        if (event == Event::Character('q') || event == Event::Character('Q')) {
            screen.ExitLoopClosure()();
            return true;
        }

        return false;
    });

    std::thread rosThread([&] { rclcpp::spin(node); });

    screen.Loop(component);

    rclcpp::shutdown();
    rosThread.join();

    return 0;
}
