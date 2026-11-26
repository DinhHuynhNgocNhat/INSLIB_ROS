// SPDX-License-Identifier: AGPL-3.0-or-later
// Unit tests for frame_conv: known rotations + round trips.
#include <gtest/gtest.h>
 
#include <cmath>
#include <random>
 
#include "inslib_ros/frame_conv.hpp"
 
using namespace inslib_ros;
 
namespace
{
constexpr double kEps = 1e-9;
constexpr double kDeg = M_PI / 180.0;
 
Quat fromAxisAngle(double ax, double ay, double az, double ang)
{
    const double n = std::sqrt(ax * ax + ay * ay + az * az);
    const double s = std::sin(ang / 2) / n;
    return Quat{std::cos(ang / 2), ax * s, ay * s, az * s};
}
 
// q and -q are the same rotation
void expectSameRotation(const Quat& a, const Quat& b, double tol = 1e-9)
{
    const double dot = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
    EXPECT_NEAR(std::fabs(dot), 1.0, tol);
}
 
void expectVec(const double a[3], double x, double y, double z, double tol = kEps)
{
    EXPECT_NEAR(a[0], x, tol);
    EXPECT_NEAR(a[1], y, tol);
    EXPECT_NEAR(a[2], z, tol);
}
} // namespace
 
// IMU lying flat and still: ROS reads +g on z (FLU), INSLIB expects -g on z (FRD)
TEST(FrameConv, FlatImuSpecificForce)
{
    const double acc_flu[3] = {0.0, 0.0, 9.81};
    double acc_frd[3];
    fluToFrd(acc_flu, acc_frd);
    expectVec(acc_frd, 0.0, 0.0, -9.81);
}
 
TEST(FrameConv, BodyAndWorldRoundTrip)
{
    const double v[3] = {1.25, -2.5, 3.75};
    double a[3], b[3];
    fluToFrd(v, a);
    frdToFlu(a, b);
    expectVec(b, v[0], v[1], v[2]);
    enuToNed(v, a);
    expectVec(a, -2.5, 1.25, -3.75); // (N, E, D) = (y, x, -z)
    nedToEnu(a, b);
    expectVec(b, v[0], v[1], v[2]);
}


// Level, nose to true North: identity in NED/FRD, yaw +90 deg in ENU/FLU
TEST(FrameConv, NorthIsYaw90InEnu)
{
    const Quat q = attitudeNedFrdToEnuFlu(Quat{});
    expectSameRotation(q, fromAxisAngle(0, 0, 1, 90 * kDeg));
}

// Level, nose to East: yaw 90 deg in NED -> identity in ENU
TEST(FrameConv, EastIsIdentityInEnu)
{
    const Quat q = attitudeNedFrdToEnuFlu(fromAxisAngle(0, 0, 1, 90 * kDeg));
    expectSameRotation(q, Quat{});
}

// Nose 10 deg up, heading North: body x must point (E,N,U) = (0, cos10, sin10)
TEST(FrameConv, PitchUpKeepsMeaning)
{
    const Quat q_ned_frd = fromAxisAngle(0, 1, 0, 10 * kDeg); // +pitch = nose up (ZYX, FRD)
    const Quat q = attitudeNedFrdToEnuFlu(q_ned_frd);
    const double fwd[3] = {1, 0, 0};
    double out[3];
    rotateVector(q, fwd, out);
    expectVec(out, 0.0, std::cos(10 * kDeg), std::sin(10 * kDeg));
}

// For random attitudes the converted quaternion must rotate a FLU vector
// exactly like "FLU->FRD, rotate with INSLIB q, NED->ENU" does.
TEST(FrameConv, RandomAttitudesConsistent)
{
    std::mt19937 rng(42);
    std::uniform_real_distribution<double> u(-1.0, 1.0);
    for (int k = 0; k < 200; ++k)
    {
        const Quat q_ned_frd = quatNormalized(Quat{u(rng), u(rng), u(rng), u(rng)});
        const Quat q_enu_flu = attitudeNedFrdToEnuFlu(q_ned_frd);
        const double v_flu[3] = {u(rng), u(rng), u(rng)};

        double v_frd[3], v_ned[3], expect_enu[3], got_enu[3];
        fluToFrd(v_flu, v_frd);
        rotateVector(q_ned_frd, v_frd, v_ned);
        nedToEnu(v_ned, expect_enu);
        rotateVector(q_enu_flu, v_flu, got_enu);
        expectVec(got_enu, expect_enu[0], expect_enu[1], expect_enu[2], 1e-12);

        expectSameRotation(attitudeEnuFluToNedFrd(q_enu_flu), q_ned_frd, 1e-12);
    }
}

// NavSatFix covariance (ENU, row-major) -> INSLIB Qll_ned (NED, column-major)
TEST(FrameConv, GnssCovarianceEnuToNed)
{
    // var E = 1, N = 4, U = 9, cov(E,N) = 0.5, cov(E,U) = 0.3, cov(N,U) = -0.2
    const double c_enu[9] = {1.0, 0.5, 0.3,
                             0.5, 4.0, -0.2,
                             0.3, -0.2, 9.0};
    float c_ned[9];
    covEnuRowMajorToNedColMajor(c_enu, c_ned);
    auto at = [&](int r, int c) { return static_cast<double>(c_ned[c * 3 + r]); }; // col-major
    EXPECT_NEAR(at(0, 0), 4.0, 1e-6);  // NN
    EXPECT_NEAR(at(1, 1), 1.0, 1e-6);  // EE
    EXPECT_NEAR(at(2, 2), 9.0, 1e-6);  // DD
    EXPECT_NEAR(at(0, 1), 0.5, 1e-6);  // NE = EN
    EXPECT_NEAR(at(1, 2), -0.3, 1e-6); // ED = -EU
    EXPECT_NEAR(at(0, 2), 0.2, 1e-6);  // ND = -NU
    EXPECT_NEAR(at(2, 0), at(0, 2), 1e-9); // symmetric

    double back[9];
    covNedColMajorToEnuRowMajor(c_ned, back);
    for (int i = 0; i < 9; ++i) EXPECT_NEAR(back[i], c_enu[i], 1e-6);
}

TEST(FrameConv, StampToMicroseconds)
{
    EXPECT_EQ(stampToUs(2020, 293659000U), 2020293659LL);
    EXPECT_EQ(stampToUs(0, 999U), 0LL); // sub-microsecond part is truncated
}