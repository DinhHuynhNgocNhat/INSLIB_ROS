// SPDX-License-Identifier: AGPL-3.0-or-later
//
// filter_core.hpp - ROS-free wrapper around INSLIB nav_suite.
//
// Takes measurements already in ROS conventions (FLU body, ENU world,
// degrees for lat/lon, row-major covariance), converts them with frame_conv
// and drives nav_suite exactly like tools/insrcv.c / tools/replay.py:
//   * the IMU is the epoch clock: one onImu() = one nav_suite_update()
//   * GNSS is cached and attached ONCE to the next IMU epoch at or after it
//   * dt from consecutive IMU stamps, clamped to [0, 0.5] s
//   * time going backwards (bag loop) -> filter is reset
// Because it has no ROS dependency it can be unit-tested and replayed from
// CSV directly (M2 comparison with replay.py).
#pragma once

#include <cstdint>

extern "C" {
#include "nav_suite.h"
}

#include "inslib_ros/frame_conv.hpp"

namespace inslib_ros
{

// Values mirror datasets/*/config.yaml keys (see params.cpp for the mapping).
struct CoreConfig
{
    // imu:
    float gyr_psd{0.0f};      // [rad^2/s^2/Hz], 0 -> INSLIB default
    float acc_psd{0.0f};      // [m^2/s^4/Hz],   0 -> INSLIB default
    float gyr_bias_rw{0.0f};  // [rad/s/sqrt(s)]
    float acc_bias_rw{0.0f};  // [m/s^2/sqrt(s)]
    float acc_misalignment[9]{}; // col-major, all 0 -> identity
    float gyr_misalignment[9]{};
    float acc_fixed_bias[3]{};   // [m/s^2], FRD
    float gyr_fixed_bias[3]{};   // [rad/s], FRD
    // gnss:
    float leverarm_frd[3]{};     // [m]
    int gnss_delay_ms{0};
    float pos_stddev_fallback_m[2]{5.0f, 10.0f}; // hor, ver, when NavSatFix has no covariance
    bool use_gnss_vel{false};    // Q1 (M0): optional gnss/vel input
    // filter:
    float max_deadreckoning_sec{0.0f};
    bool automotive_mode{false};
    bool chi2_disable{false};
    // init_stddev: (defaults as tools/insrcv.c)
    float rpy_init_stddev_deg{3.0f};
    float acc_bias_init_stddev_mps2{0.05f};
    float gyr_bias_init_stddev_deg{0.5f};
};

struct CoreOutput
{
    bool ins_ready{false};
    nav_suite_mode_t mode{NAV_SUITE_MODE_NONE};
    double pos_enu[3]{};   // [m] relative to the INSLIB local origin
    double vel_enu[3]{};   // [m/s]
    double vel_flu[3]{};   // [m/s] body frame (Odometry.twist convention)
    double omega_flu[3]{}; // [rad/s] bias-corrected body rate
    Quat q_enu_flu{};      // base_link attitude in map
    double llh_deg[3]{};   // lat [deg], lon [deg], h ellipsoid [m]
    bool have_attitude{false};
    double rpy_var[3]{};   // attitude variance [rad^2] (roll, pitch, yaw)
};

class FilterCore
{
public:
    explicit FilterCore(const CoreConfig& cfg) : cfg_(cfg) {}

    // acc: specific force [m/s^2] (FLU, +9.81 on z at rest), gyr [rad/s] FLU.
    // Returns true when nav_suite_update() ran.
    bool onImu(int64_t t_us, const double acc_flu[3], const double gyr_flu[3]);

    // NavSatFix: status_ok = (status.status >= 0); cov_type = position_covariance_type
    void onGnssFix(int64_t t_us, bool status_ok, double lat_deg, double lon_deg, double alt_m,
                   const double cov_enu_rm[9], int cov_type);

    // TwistWithCovarianceStamped (ENU): linear velocity + top-left 3x3 of the 6x6 covariance
    void onGnssVel(int64_t t_us, const double vel_enu[3], const double cov_enu_rm[9]);

    void getOutput(CoreOutput& out) const;

    bool initialized() const { return initialized_; }
    int resets() const { return n_resets_; }
    long long epochs() const { return n_epochs_; }
    long long gnssUsed() const { return n_gnss_attached_; }
    const nav_suite_t& suite() const { return suite_; }

private:
    void bootstrap(int64_t t_us);
    void reset();

    CoreConfig cfg_;
    nav_suite_t suite_{};
    bool initialized_{false};
    bool have_last_{false};
    int64_t last_t_us_{0};

    struct PendingGnss
    {
        bool has_new{false};
        int64_t t_us{0};
        ins_meas_gnss_pos_t pos{};
    } gnss_;
    struct PendingVel
    {
        bool has_new{false};
        int64_t t_us{0};
        ins_meas_gnss_vel_t vel{};
    } vel_;

    int n_resets_{0};
    long long n_epochs_{0};
    long long n_gnss_attached_{0};
};

} // namespace inslib_ros