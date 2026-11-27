// SPDX-License-Identifier: AGPL-3.0-or-later
#include "inslib_ros/inslib_node.hpp"

namespace inslib_ros
{

InslibNode::InslibNode(const rclcpp::NodeOptions& options) : rclcpp::Node("inslib_node", options)
{
    declareAndLoad(*this, core_cfg_, ros_cfg_);
    logConfig(get_logger(), core_cfg_, ros_cfg_);
    core_ = std::make_unique<FilterCore>(core_cfg_);
}

} // namespace inslib_ros