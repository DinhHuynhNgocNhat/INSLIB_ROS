// SPDX-License-Identifier: AGPL-3.0-or-later
//
// frame_conv.hpp - the ONLY place where INSLIB conventions (body FRD, world NED)
// are converted to/from ROS conventions (REP-103: body FLU, world ENU).
//
// Every vector, quaternion and covariance that crosses the INSLIB <-> ROS
// boundary goes through one of these functions. Unit-tested in
// test/test_frame_conv.cpp with known rotations.
//
// Quaternions: Hamilton convention, scalar first (w, x, y, z), like INSLIB.
// ROS geometry_msgs/Quaternion stores (x, y, z, w) - use toRos() in inslib_node.cpp
// in the node, never reorder by hand.
// Matrices in this file: 3x3 ROW-major unless the name says ColMajor.
#pragma once
 
namespace inslib_ros
{
 
struct Quat
{
    double w{1.0};
    double x{0.0};
    double y{0.0};
    double z{0.0};
};
 
// ---- body frame: FLU <-> FRD (180 deg about x, self-inverse) -------------
void fluToFrd(const double flu[3], double frd[3]);
void frdToFlu(const double frd[3], double flu[3]);
 
// ---- world frame: ENU <-> NED (swap x/y, flip z, self-inverse) -----------
void enuToNed(const double enu[3], double ned[3]);
void nedToEnu(const double ned[3], double enu[3]);
 
// ---- quaternion helpers ---------------------------------------------------
Quat quatMultiply(const Quat& a, const Quat& b); // a (x) b
Quat quatConjugate(const Quat& q);
Quat quatNormalized(const Quat& q);
void quatToRotRowMajor(const Quat& q, double R[9]); // R * v_body = v_world
void rotateVector(const Quat& q, const double v[3], double out[3]);
 
// ---- attitude: q_NED<-FRD (INSLIB)  <->  q_ENU<-FLU (ROS) ----------------
//   q_enu_flu = q_ENU<-NED (x) q_ned_frd (x) q_FRD<-FLU
Quat attitudeNedFrdToEnuFlu(const Quat& q_ned_frd);
Quat attitudeEnuFluToNedFrd(const Quat& q_enu_flu);
 
// ---- 3x3 covariance: C' = R C R^T -----------------------------------------
// ROS messages store covariance row-major in ENU (NavSatFix.position_covariance)
// INSLIB wants NED and column-major (ins_meas_gnss_pos_t.Qll_ned).
void covEnuRowMajorToNedColMajor(const double c_enu_rm[9], float c_ned_cm[9]);
void covNedColMajorToEnuRowMajor(const float c_ned_cm[9], double c_enu_rm[9]);
// body-frame covariance (e.g. IMU noise), both row-major
void covFluToFrd(const double c_flu[9], double c_frd[9]);
 
// ---- time ------------------------------------------------------------------
// builtin_interfaces/Time (sec, nanosec) -> INSLIB int64 microseconds
long long stampToUs(int sec, unsigned int nanosec);
 
} // namespace inslib_ros
