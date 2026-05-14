#include "mpcc_ros2/mpcc_node.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<mpcc::MpccNode>());
    rclcpp::shutdown();
    return 0;
}
