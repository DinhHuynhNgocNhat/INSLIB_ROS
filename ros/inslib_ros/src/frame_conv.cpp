// SPDX-License-Identifier: AGPL-3.0-or-later
#include "inslib_ros/frame_conv.hpp"
 
#include <cmath>
 
namespace inslib_ros
{

namespace
{
constexpr double kSqrtHalf = 0.70710678118654752440;

// q_ENU<-NED: 180 deg about the axis (1, 1, 0)/sqrt(2)
const Quat kQEnuNed{0.0, kSqrtHalf, kSqrtHalf, 0.0};
// q_FRD<-FLU: 180 deg about x (its own inverse up to sign)
const Quat kQFrdFlu{0.0, 1.0, 0.0, 0.0};

// rotation matrices (row-major) of the two fixed frame changes
const double kREnuNed[9] = {0, 1, 0, 1, 0, 0, 0, 0, -1}; // v_enu = R * v_ned
const double kRFrdFlu[9] = {1, 0, 0, 0, -1, 0, 0, 0, -1}; // v_frd = R * v_flu

// out = R * C * R^T, all row-major
void sandwich(const double R[9], const double C[9], double out[9])
{
    double tmp[9];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
        {
            double s = 0.0;
            for (int k = 0; k < 3; ++k) s += R[i * 3 + k] * C[k * 3 + j];
            tmp[i * 3 + j] = s;
        }
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
        {
            double s = 0.0;
            for (int k = 0; k < 3; ++k) s += tmp[i * 3 + k] * R[j * 3 + k];
            out[i * 3 + j] = s;
        }
}
} // namespace

// ---- TODO (step 3.4): write these four yourself ---------------------------
void fluToFrd(const double flu[3], double frd[3])
{
    frd[0] = flu[0];
    frd[1] = -flu[1];
    frd[2] = -flu[2];
}
 
void frdToFlu(const double frd[3], double flu[3])
{
    fluToFrd(frd, flu); 
}
 
void enuToNed(const double enu[3], double ned[3])
{
    ned[0] = enu[1];
    ned[1] = enu[0];
    ned[2] = -enu[2];
}
 
void nedToEnu(const double ned[3], double enu[3])
{
    enuToNed(ned, enu);
}
 
// ---- stubs, filled in later in step 3.4 -----------------------------------

Quat quatMultiply(const Quat& a, const Quat& b)
{
    return Quat{a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
                a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
 
Quat quatConjugate(const Quat& q) { return Quat{q.w, -q.x, -q.y, -q.z}; }
 
Quat quatNormalized(const Quat& q)
{
    const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (n <= 0.0) return Quat{};
    Quat r{q.w / n, q.x / n, q.y / n, q.z / n};
    if (r.w < 0.0) r = Quat{-r.w, -r.x, -r.y, -r.z}; // canonical sign: w >= 0
    return r;
}
 
void quatToRotRowMajor(const Quat& q, double R[9])
{
    const double w = q.w, x = q.x, y = q.y, z = q.z;
    R[0] = 1 - 2 * (y * y + z * z);
    R[1] = 2 * (x * y - w * z);
    R[2] = 2 * (x * z + w * y);
    R[3] = 2 * (x * y + w * z);
    R[4] = 1 - 2 * (x * x + z * z);
    R[5] = 2 * (y * z - w * x);
    R[6] = 2 * (x * z - w * y);
    R[7] = 2 * (y * z + w * x);
    R[8] = 1 - 2 * (x * x + y * y);
}
 
void rotateVector(const Quat& q, const double v[3], double out[3])
{
    double R[9];
    quatToRotRowMajor(q, R);
    for (int i = 0; i < 3; ++i) out[i] = R[i * 3 + 0] * v[0] + R[i * 3 + 1] * v[1] + R[i * 3 + 2] * v[2];
}
 
Quat attitudeNedFrdToEnuFlu(const Quat& q_ned_frd)
{
    return quatNormalized(quatMultiply(quatMultiply(kQEnuNed, q_ned_frd), kQFrdFlu));
}
 
Quat attitudeEnuFluToNedFrd(const Quat& q_enu_flu)
{
    // q_ned_frd = q_NED<-ENU (x) q_enu_flu (x) q_FLU<-FRD
    return quatNormalized(
        quatMultiply(quatMultiply(quatConjugate(kQEnuNed), q_enu_flu), quatConjugate(kQFrdFlu)));
}

void covEnuRowMajorToNedColMajor(const double c_enu_rm[9], float c_ned_cm[9])
{
    double c_ned_rm[9];
    sandwich(kREnuNed, c_enu_rm, c_ned_rm); // kREnuNed is its own inverse
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            c_ned_cm[j * 3 + i] = static_cast<float>(c_ned_rm[i * 3 + j]); // transpose layout
}
 
void covNedColMajorToEnuRowMajor(const float c_ned_cm[9], double c_enu_rm[9])
{
    double c_ned_rm[9];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) c_ned_rm[i * 3 + j] = c_ned_cm[j * 3 + i];
    sandwich(kREnuNed, c_ned_rm, c_enu_rm);
}
 
void covFluToFrd(const double c_flu[9], double c_frd[9]) { sandwich(kRFrdFlu, c_flu, c_frd); }
 
long long stampToUs(int sec, unsigned int nanosec)
{
    return static_cast<long long>(sec) * 1000000LL + static_cast<long long>(nanosec / 1000U);
}

 
} // namespace inslib_ros
