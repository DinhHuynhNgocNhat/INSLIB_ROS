// SPDX-License-Identifier: AGPL-3.0-or-later
// Smoke tests for FilterCore (no ROS needed): epoch handling, attitude-only
// mode without GNSS, reset on backwards time.
#include <gtest/gtest.h>

#include "inslib_ros/filter_core.hpp"

using namespace inslib_ros;

namespace
{
// 100 Hz, level and still, ROS convention (FLU): +g on z
void feedStatic(FilterCore& core, int64_t t0_us, int n)
{
    const double acc[3] = {0.0, 0.0, 9.80665};
    const double gyr[3] = {0.0, 0.0, 0.0};
    for (int i = 0; i < n; ++i) core.onImu(t0_us + i * 10000, acc, gyr);
}
} // namespace

TEST(FilterCore, AttitudeOnlyWithoutGnss)
{
    FilterCore core(CoreConfig{});
    feedStatic(core, 1000000, 1000); // 10 s
    CoreOutput out;
    core.getOutput(out);
    EXPECT_TRUE(core.initialized());
    EXPECT_EQ(core.epochs(), 1000);
    EXPECT_TRUE(out.mode == NAV_SUITE_MODE_ATTITUDE_ONLY);
    EXPECT_TRUE(!out.ins_ready); // no position without GNSS
    ASSERT_TRUE(out.have_attitude);

    // body z (up, FLU) must point up in ENU when the IMU lies flat
    const double up[3] = {0.0, 0.0, 1.0};
    double up_enu[3];
    rotateVector(out.q_enu_flu, up, up_enu);
    EXPECT_NEAR(up_enu[2], 1.0, 1e-3);
}

TEST(FilterCore, ResetWhenTimeGoesBackwards)
{
    FilterCore core(CoreConfig{});
    feedStatic(core, 5000000, 200);
    EXPECT_EQ(core.resets(), 0);
    feedStatic(core, 1000000, 200); // bag restarted
    EXPECT_EQ(core.resets(), 1);
    EXPECT_TRUE(core.initialized());
}

TEST(FilterCore, FixWithoutStatusIsIgnored)
{
    FilterCore core(CoreConfig{});
    const double cov[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    core.onGnssFix(1000000, false, 38.6, -0.27, 860.0, cov, 3); // NO_FIX
    feedStatic(core, 1000000, 10);
    EXPECT_EQ(core.gnssUsed(), 0);
    core.onGnssFix(1100000, true, 38.6, -0.27, 860.0, cov, 3);
    feedStatic(core, 1100000, 10);
    EXPECT_EQ(core.gnssUsed(), 1); // attached once, not on every epoch
}