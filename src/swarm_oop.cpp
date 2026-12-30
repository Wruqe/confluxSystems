#include "swarm_manager.hpp"
#include <cstdlib>
#include <exception>

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<SwarmManager>());
    } catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("swarm_manager"), "%s", error.what());
        rclcpp::shutdown();
        return EXIT_FAILURE;
    }
    rclcpp::shutdown();
    return EXIT_SUCCESS;
}
