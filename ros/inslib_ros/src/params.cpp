// SPDX-License-Identifier: AGPL-3.0-or-later
#include "inslib_ros/params.hpp"

#include <algorithm>
#include <stdexcept>
#include <vector>

namespace inslib_ros
{

namespace
{
float getF(rclcpp::Node& n, const std::string& key, double def)
{
    return static_cast<float>(n.declare_parameter<double>(key, def));
}

// Fixed-size float array. NOTE: in the YAML every element must be a double
// (write 0.0, not 0) - ROS 2 rejects mixed int/double lists.
void getArr(rclcpp::Node& n, const std::string& key, float* out, size_t len)
{
    const auto v = n.declare_parameter<std::vector<double>>(key, std::vector<double>(len, 0.0));
    if (v.size() != len)
        throw std::invalid_argument(key + ": expected " + std::to_string(len) + " values, got " +
                                    std::to_string(v.size()));
    std::transform(v.begin(), v.end(), out, [](double x) { return static_cast<float>(x); });
}
} // namespace

void declareAndLoad(rclcpp::Node& n, CoreConfig& c, RosConfig& r)
{
    // --- ros: wiring ---
    r.imu_topic = n.declare_parameter<std::string>("ros.imu_topic", r.imu_topic);
    r.gnss_fix_topic = n.declare_parameter<std::string>("ros.gnss_fix_topic", r.gnss_fix_topic);
    r.gnss_vel_topic = n.declare_parameter<std::string>("ros.gnss_vel_topic", r.gnss_vel_topic);
    r.map_frame = n.declare_parameter<std::string>("ros.map_frame", r.map_frame);
    r.base_frame = n.declare_parameter<std::string>("ros.base_frame", r.base_frame);
    r.publish_tf = n.declare_parameter<bool>("ros.publish_tf", r.publish_tf);
    r.qos_depth = static_cast<int>(n.declare_parameter<int>("ros.qos_depth", r.qos_depth));
    r.path_decimation = static_cast<int>(n.declare_parameter<int>("ros.path_decimation", r.path_decimation));
    r.path_max_len = static_cast<int>(n.declare_parameter<int>("ros.path_max_len", r.path_max_len));

    // --- imu: (config.yaml) ---
    c.gyr_psd = getF(n, "imu.gyr_psd", 0.0);
    c.acc_psd = getF(n, "imu.acc_psd", 0.0);
    c.gyr_bias_rw = getF(n, "imu.gyr_bias_rw", 0.0);
    c.acc_bias_rw = getF(n, "imu.acc_bias_rw", 0.0);
    getArr(n, "imu.acc_misalignment", c.acc_misalignment, 9);
    getArr(n, "imu.gyr_misalignment", c.gyr_misalignment, 9);
    getArr(n, "imu.acc_fixed_bias", c.acc_fixed_bias, 3);
    getArr(n, "imu.gyr_fixed_bias", c.gyr_fixed_bias, 3);

    // --- gnss: ---
    getArr(n, "gnss.leverarm_frd", c.leverarm_frd, 3);
    c.gnss_delay_ms = static_cast<int>(n.declare_parameter<int>("gnss.delay_ms", 0));
    getArr(n, "gnss.pos_stddev_fallback_m", c.pos_stddev_fallback_m, 2);
    c.use_gnss_vel = n.declare_parameter<bool>("gnss.use_vel", false);

    // --- filter / init_stddev ---
    c.max_deadreckoning_sec = getF(n, "max_deadreckoning_sec", 0.0);
    c.automotive_mode = n.declare_parameter<bool>("automotive_mode", false);
    c.chi2_disable = n.declare_parameter<bool>("chi2_disable", false);
    c.rpy_init_stddev_deg = getF(n, "init_stddev.rpy_init_stddev_rad_deg", 3.0);
    c.acc_bias_init_stddev_mps2 = getF(n, "init_stddev.acc_bias_init_stddev_mps2", 0.05);
    c.gyr_bias_init_stddev_deg = getF(n, "init_stddev.gyr_bias_init_stddev_rps_deg", 0.5);
}

void logConfig(const rclcpp::Logger& log, const CoreConfig& c, const RosConfig& r)
{
    RCLCPP_INFO(log, "topics: imu='%s' fix='%s' vel='%s'%s, frames %s -> %s, tf=%d",
                r.imu_topic.c_str(), r.gnss_fix_topic.c_str(), r.gnss_vel_topic.c_str(),
                c.use_gnss_vel ? "" : " (unused)", r.map_frame.c_str(), r.base_frame.c_str(),
                r.publish_tf);
    RCLCPP_INFO(log, "imu: gyr_psd=%.3g acc_psd=%.3g gyr_bias_rw=%.3g acc_bias_rw=%.3g", c.gyr_psd,
                c.acc_psd, c.gyr_bias_rw, c.acc_bias_rw);
    RCLCPP_INFO(log, "imu: acc_fixed_bias=[%.4f %.4f %.4f] gyr_fixed_bias=[%.5f %.5f %.5f]",
                c.acc_fixed_bias[0], c.acc_fixed_bias[1], c.acc_fixed_bias[2], c.gyr_fixed_bias[0],
                c.gyr_fixed_bias[1], c.gyr_fixed_bias[2]);
    RCLCPP_INFO(log, "gnss: leverarm_frd=[%.3f %.3f %.3f] m, delay_ms=%d, max_dr=%.0f s",
                c.leverarm_frd[0], c.leverarm_frd[1], c.leverarm_frd[2], c.gnss_delay_ms,
                c.max_deadreckoning_sec);
}

} // namespace inslib_ros