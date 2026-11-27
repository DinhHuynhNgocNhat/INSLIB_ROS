// SPDX-License-Identifier: AGPL-3.0-or-later
// params.hpp - ROS parameters (config/inslib.yaml) -> CoreConfig + ROS wiring.
// Filter keys follow datasets/*/config.yaml (imu.*, gnss.*, ...), so a dataset
// config can be copied over almost 1:1.
#pragma once

#include <string>

#include <rclcpp/rclcpp.hpp>

#include "inslib_ros/filter_core.hpp"

namespace inslib_ros
{

struct RosConfig
{
    std::string imu_topic{"imu/data"};
    std::string gnss_fix_topic{"gnss/fix"};
    std::string gnss_vel_topic{"gnss/vel"};
    std::string map_frame{"map"};
    std::string base_frame{"base_link"};
    bool publish_tf{true};
    int qos_depth{500};
    int path_decimation{10}; // add every N-th epoch to nav_msgs/Path
    int path_max_len{20000};
};

void declareAndLoad(rclcpp::Node& node, CoreConfig& core, RosConfig& ros);
void logConfig(const rclcpp::Logger& log, const CoreConfig& core, const RosConfig& ros);

} // namespace inslib_ros