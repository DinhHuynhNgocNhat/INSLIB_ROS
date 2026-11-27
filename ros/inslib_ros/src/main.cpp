// SPDX-License-Identifier: AGPL-3.0-or-later
#include <rclcpp/rclcpp.hpp>

#include "inslib_ros/inslib_node.hpp"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    // single-threaded executor: nav_suite_t is not thread-safe
    rclcpp::spin(std::make_shared<inslib_ros::InslibNode>());
    rclcpp::shutdown();
    return 0;
}