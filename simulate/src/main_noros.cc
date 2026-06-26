#include <rclcpp/rclcpp.hpp>
#include <iostream>
int main(int argc, char **argv) {
    std::cout << "MainNoRos: init..." << std::endl << std::flush;
    rclcpp::init(argc, argv);
    std::cout << "MainNoRos: creating node..." << std::endl << std::flush;
    auto node = std::make_shared<rclcpp::Node>("test");
    std::cout << "MainNoRos: OK!" << std::endl << std::flush;
    rclcpp::shutdown();
    return 0;
}
