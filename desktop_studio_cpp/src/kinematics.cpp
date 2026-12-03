#include "kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace {
constexpr double kPi = 3.14159265358979323846;

double deg2rad(double deg) {
    return deg * kPi / 180.0;
}

double rad2deg(double rad) {
    return rad * 180.0 / kPi;
}

double wrapDeg180(double deg) {
    double wrapped = std::fmod(deg + 180.0, 360.0);
    if (wrapped < 0.0) {
        wrapped += 360.0;
    }
    return wrapped - 180.0;
}

double clampVal(double v, double lo, double hi) {
    if (std::isnan(v) || std::isinf(v)) {
        return lo;
    }
    return std::max(lo, std::min(hi, v));
}
} // namespace

ArmKinematicsEngine::ArmKinematicsEngine(const ArmLinkParams& params)
    : params_(params) {}

double ArmKinematicsEngine::minJerkAlpha(double u) {
    const double s = clampVal(u, 0.0, 1.0);
    return s * s * s * (10.0 + s * (-15.0 + 6.0 * s));
}

ForwardKinematicsResult ArmKinematicsEngine::computeFK(const JointAngles4& q_deg) const {
    const double q1 = deg2rad(q_deg[0]);
    const double q2 = deg2rad(q_deg[1]);
    const double q3 = deg2rad(q_deg[2]);
    const double q4 = deg2rad(q_deg[3]);

    const double c1 = std::cos(q1);
    const double s1 = std::sin(q1);

    const double th2 = q2;
    const double th3 = th2 + q3;
    const double th4 = th3 + q4;

    ForwardKinematicsResult res;
    res.joints[0] = Vec3{0.0, 0.0, 0.0};
    res.joints[1] = Vec3{0.0, 0.0, params_.base_h};

    const double r2 = params_.upper_l * std::cos(th2);
    const double z2 = params_.base_h + params_.upper_l * std::sin(th2);
    res.joints[2] = Vec3{r2 * c1, r2 * s1, z2};

    const double r3 = r2 + params_.fore_l * std::cos(th3);
    const double z3 = z2 + params_.fore_l * std::sin(th3);
    res.joints[3] = Vec3{r3 * c1, r3 * s1, z3};

    const double r4 = r3 + params_.wrist_l * std::cos(th4);
    const double z4 = z3 + params_.wrist_l * std::sin(th4);
    res.joints[4] = Vec3{r4 * c1, r4 * s1, z4};

    res.tcp = res.joints[4];
    res.pitch_deg = rad2deg(th4);
    return res;
}

std::vector<JointAngles4> ArmKinematicsEngine::planJointMinJerk(
    const JointAngles4& q_start,
    const JointAngles4& q_goal,
    double duration_s,
    const JointLimits4& limits
) const {
    const double dur = clampVal(duration_s, 0.15, 8.0);
    const int steps = std::max(10, static_cast<int>(std::llround(dur / 0.02)));

    JointAngles4 safe_goal{};
    for (int i = 0; i < 4; ++i) {
        safe_goal[i] = clampVal(q_goal[i], limits[i][0], limits[i][1]);
    }

    std::vector<JointAngles4> traj;
    traj.reserve(static_cast<size_t>(steps));
    for (int k = 1; k <= steps; ++k) {
        const double s = minJerkAlpha(static_cast<double>(k) / static_cast<double>(steps));
        JointAngles4 pt{};
        for (int i = 0; i < 4; ++i) {
            pt[i] = (1.0 - s) * q_start[i] + s * safe_goal[i];
        }
        traj.push_back(pt);
    }
    return traj;
}

bool ArmKinematicsEngine::planCartesianMinJerk(
    const JointAngles4& q_start,
    const JointAngles4& q_goal,
    double duration_s,
    const JointLimits4& limits,
    std::vector<JointAngles4>& out_traj,
    std::string& out_reason
) const {
    out_traj.clear();
    const ForwardKinematicsResult fk0 = computeFK(q_start);
    const ForwardKinematicsResult fk1 = computeFK(q_goal);

    const double dur = clampVal(duration_s, 0.2, 8.0);
    const int steps = std::max(15, static_cast<int>(std::llround(dur / 0.02)));

    JointAngles4 seed = q_start;
    for (int k = 1; k <= steps; ++k) {
        const double s = minJerkAlpha(static_cast<double>(k) / static_cast<double>(steps));
        const double px = (1.0 - s) * fk0.tcp.x + s * fk1.tcp.x;
        const double py = (1.0 - s) * fk0.tcp.y + s * fk1.tcp.y;
        const double pz = (1.0 - s) * fk0.tcp.z + s * fk1.tcp.z;
        const double pit = deg2rad((1.0 - s) * fk0.pitch_deg + s * fk1.pitch_deg);

        const double horiz = std::hypot(px, py);
        const double q1_r = (horiz > 1e-4) ? std::atan2(py, px) : deg2rad(seed[0]);
        const double rw = horiz - params_.wrist_l * std::cos(pit);
        const double zw = pz - params_.base_h - params_.wrist_l * std::sin(pit);

        const double d2 = rw * rw + zw * zw;
        const double d = std::sqrt(d2);
        const double l2 = params_.upper_l;
        const double l3 = params_.fore_l;

        if (d > (l2 + l3) - 1e-4 || d < std::abs(l2 - l3) + 1e-4) {
            out_reason = "末端直线路径超出可达工作空间";
            return false;
        }

        const double c3 = clampVal((d2 - l2 * l2 - l3 * l3) / (2.0 * l2 * l3), -1.0, 1.0);
        bool found = false;
        double best_cost = 1e18;
        JointAngles4 best_deg{};

        for (double branch : {1.0, -1.0}) {
            const double q3_r = branch * std::acos(c3);
            const double k1 = l2 + l3 * std::cos(q3_r);
            const double k2 = l3 * std::sin(q3_r);
            const double q2_r = std::atan2(zw, rw) - std::atan2(k2, k1);
            const double q4_r = pit - q2_r - q3_r;

            JointAngles4 cand{
                wrapDeg180(rad2deg(q1_r)),
                wrapDeg180(rad2deg(q2_r)),
                wrapDeg180(rad2deg(q3_r)),
                wrapDeg180(rad2deg(q4_r))
            };

            bool within_lim = true;
            for (int i = 0; i < 4; ++i) {
                if (cand[i] < limits[i][0] - 0.5 || cand[i] > limits[i][1] + 0.5) {
                    within_lim = false;
                    break;
                }
                cand[i] = clampVal(cand[i], limits[i][0], limits[i][1]);
            }

            if (within_lim) {
                double dist2 = 0.0;
                for (int i = 0; i < 4; ++i) {
                    const double diff = cand[i] - seed[i];
                    dist2 += diff * diff;
                }
                if (dist2 < best_cost) {
                    best_cost = dist2;
                    best_deg = cand;
                    found = true;
                }
            }
        }

        if (!found) {
            out_reason = "末端直线路径触及关节软限位";
            return false;
        }

        out_traj.push_back(best_deg);
        seed = best_deg;
    }

    out_reason = "OK";
    return true;
}
