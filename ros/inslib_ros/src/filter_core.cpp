// SPDX-License-Identifier: AGPL-3.0-or-later
#include "inslib_ros/filter_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace inslib_ros
{

namespace
{
constexpr double kDeg2Rad = M_PI / 180.0;
constexpr double kRad2Deg = 180.0 / M_PI;
constexpr float kMaxDtSec = 0.5f;
} // namespace

// Same structure as suite_bootstrap() in tools/insrcv.c: lazy init on the
// first IMU sample, auto_init on, position seeded by the first usable fix.
void FilterCore::bootstrap(int64_t t_us)
{
    ins_init_t init;
    std::memset(&init, 0, sizeof(init));
    init.time = t_us;
    init.acc_bias_pred_stddev_mps2_sqrts = cfg_.acc_bias_rw;
    init.gyr_bias_pred_stddev_rps_sqrts = cfg_.gyr_bias_rw;
    // Must be > 0, otherwise the bias states are "perfectly known" and the
    // filter can never learn them (see comment in insrcv.c).
    init.rpy_init_stddev_rad[0] = static_cast<float>(cfg_.rpy_init_stddev_deg * kDeg2Rad);
    init.rpy_init_stddev_rad[1] = static_cast<float>(cfg_.rpy_init_stddev_deg * kDeg2Rad);
    init.acc_bias_init_stddev_mps2 = cfg_.acc_bias_init_stddev_mps2;
    init.gyr_bias_init_stddev_rps = static_cast<float>(cfg_.gyr_bias_init_stddev_deg * kDeg2Rad);

    ins_options_t opt;
    std::memset(&opt, 0, sizeof(opt));
    opt.auto_init = true;
    opt.max_deadreckoning_sec = cfg_.max_deadreckoning_sec;
    opt.automotive_mode = cfg_.automotive_mode;
    opt.chi2_disable = cfg_.chi2_disable;
    std::memcpy(opt.imu_acc_misalignment, cfg_.acc_misalignment, sizeof(opt.imu_acc_misalignment));
    std::memcpy(opt.imu_gyr_misalignment, cfg_.gyr_misalignment, sizeof(opt.imu_gyr_misalignment));
    std::memcpy(opt.imu_acc_fixed_bias, cfg_.acc_fixed_bias, sizeof(opt.imu_acc_fixed_bias));
    std::memcpy(opt.imu_gyr_fixed_bias, cfg_.gyr_fixed_bias, sizeof(opt.imu_gyr_fixed_bias));

    std::memset(&suite_, 0, sizeof(suite_));
    initialized_ = (nav_suite_init(&suite_, &init, &opt) == 0);
}

void FilterCore::reset()
{
    initialized_ = false;
    have_last_ = false;
    gnss_.has_new = false;
    vel_.has_new = false;
    ++n_resets_;
}


bool FilterCore::onImu(int64_t t_us, const double acc_flu[3], const double gyr_flu[3])
{
    if (have_last_ && t_us < last_t_us_) reset(); // time jumped backwards (bag loop)
    if (!initialized_) bootstrap(t_us);
    if (!initialized_) return false;

    float dt = have_last_ ? static_cast<float>(static_cast<double>(t_us - last_t_us_) * 1e-6) : 0.0f;
    if (!(dt >= 0.0f && dt <= kMaxDtSec)) dt = 0.0f;
    last_t_us_ = t_us;
    have_last_ = true;

    ins_measurements_t m;
    std::memset(&m, 0, sizeof(m)); // zero EVERY epoch
    m.timestamp = t_us;
    m.strapdown_dt_sec = dt;

    double acc_frd[3], gyr_frd[3];
    fluToFrd(acc_flu, acc_frd);
    fluToFrd(gyr_flu, gyr_frd);
    for (int i = 0; i < 3; ++i)
    {
        m.acc.data[i] = static_cast<float>(acc_frd[i]);
        m.gyr.data[i] = static_cast<float>(gyr_frd[i]);
        m.acc.Qll_diag[i] = cfg_.acc_psd; // PSD, 0 -> INSLIB default
        m.gyr.Qll_diag[i] = cfg_.gyr_psd;
    }
    m.acc.is_valid = true;
    m.gyr.is_valid = true;

    // Attach the newest fix ONCE, on the first IMU epoch at/after its stamp.
    if (gnss_.has_new && gnss_.t_us <= t_us)
    {
        m.gnss_pos = gnss_.pos;
        m.gnss_delay_ms = cfg_.gnss_delay_ms;
        m.gnss_delay_us = static_cast<int32_t>(std::max<int64_t>(0, t_us - gnss_.t_us));
        std::copy(cfg_.leverarm_frd, cfg_.leverarm_frd + 3, m.gnss_leverarm_b);
        if (cfg_.use_gnss_vel && vel_.has_new && vel_.t_us == gnss_.t_us)
        {
            m.gnss_vel = vel_.vel; // same epoch as the position (like replay.py)
            vel_.has_new = false;
        }
        gnss_.has_new = false;
        ++n_gnss_attached_;
    }

    nav_suite_update(&suite_, &m);
    ++n_epochs_;
    return true;
}


void FilterCore::onGnssFix(int64_t t_us, bool status_ok, double lat_deg, double lon_deg, double alt_m,
                           const double cov_enu_rm[9], int cov_type)
{
    if (!status_ok || !std::isfinite(lat_deg) || !std::isfinite(lon_deg) || !std::isfinite(alt_m)) return;

    PendingGnss g;
    g.t_us = t_us;
    g.pos.llh[0] = lat_deg * kDeg2Rad;
    g.pos.llh[1] = lon_deg * kDeg2Rad;
    g.pos.llh[2] = alt_m; // NavSatFix altitude = WGS84 ellipsoid (sensor_msgs/NavSatFix.msg)
    if (cov_type > 0) // COVARIANCE_TYPE_APPROXIMATED / DIAGONAL_KNOWN / KNOWN
    {
        covEnuRowMajorToNedColMajor(cov_enu_rm, g.pos.Qll_ned);
    }
    else
    {
        const float h = cfg_.pos_stddev_fallback_m[0], v = cfg_.pos_stddev_fallback_m[1];
        std::fill(g.pos.Qll_ned, g.pos.Qll_ned + 9, 0.0f);
        g.pos.Qll_ned[0] = h * h;
        g.pos.Qll_ned[4] = h * h;
        g.pos.Qll_ned[8] = v * v;
    }
    g.pos.is_valid = true;
    g.has_new = true;
    gnss_ = g; // a newer fix replaces an unused older one
}

void FilterCore::onGnssVel(int64_t t_us, const double vel_enu[3], const double cov_enu_rm[9])
{
    PendingVel v;
    v.t_us = t_us;
    double vel_ned[3];
    enuToNed(vel_enu, vel_ned);
    for (int i = 0; i < 3; ++i) v.vel.vel_ned[i] = static_cast<float>(vel_ned[i]);
    covEnuRowMajorToNedColMajor(cov_enu_rm, v.vel.Qll_ned);
    v.vel.is_valid = true;
    v.has_new = true;
    vel_ = v;
}


void FilterCore::getOutput(CoreOutput& out) const
{
    out = CoreOutput{};
    if (!initialized_) return;
    out.mode = nav_suite_get_mode(&suite_);
    const ins_t* ins = &suite_.ins;
    out.ins_ready = ins_is_ready(ins);

    float q[4];
    if (out.ins_ready && ins_get_quaternion(ins, q))
    {
        out.q_enu_flu = attitudeNedFrdToEnuFlu(Quat{q[0], q[1], q[2], q[3]});
        out.have_attitude = true;
    }
    else
    {
        // nav_suite still has an attitude (ARS/AHRS) when the INS is not ready
        float r, p, y;
        if (nav_suite_get_rpy(&suite_, &r, &p, &y))
        {
            // ZYX Euler (body FRD -> NED) to quaternion
            const double cr = std::cos(r / 2), sr = std::sin(r / 2);
            const double cp = std::cos(p / 2), sp = std::sin(p / 2);
            const double cy = std::cos(y / 2), sy = std::sin(y / 2);
            const Quat qn{cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                          cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy};
            out.q_enu_flu = attitudeNedFrdToEnuFlu(qn);
            out.have_attitude = true;
        }
    }

    if (!out.ins_ready) return;

    float pos_ned[3], vel_ned[3], w_frd[3];
    if (ins_get_position_local(ins, pos_ned))
    {
        const double p[3] = {pos_ned[0], pos_ned[1], pos_ned[2]};
        nedToEnu(p, out.pos_enu);
    }
    if (ins_get_velocity_ned(ins, vel_ned))
    {
        const double v[3] = {vel_ned[0], vel_ned[1], vel_ned[2]};
        nedToEnu(v, out.vel_enu);
        rotateVector(quatConjugate(out.q_enu_flu), out.vel_enu, out.vel_flu); // world -> body
    }
    if (ins_get_omega_b_nb(ins, w_frd))
    {
        const double w[3] = {w_frd[0], w_frd[1], w_frd[2]};
        frdToFlu(w, out.omega_flu);
    }
    double llh[3];
    if (ins_get_latlonh(ins, llh))
    {
        out.llh_deg[0] = llh[0] * kRad2Deg;
        out.llh_deg[1] = llh[1] * kRad2Deg;
        out.llh_deg[2] = llh[2];
    }
    float sr, sp, sy;
    if (ins_get_rpy_stddev(ins, &sr, &sp, &sy))
    {
        out.rpy_var[0] = static_cast<double>(sr) * sr;
        out.rpy_var[1] = static_cast<double>(sp) * sp;
        out.rpy_var[2] = static_cast<double>(sy) * sy;
    }
}

} // namespace inslib_ros