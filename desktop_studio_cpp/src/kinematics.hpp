#pragma once

#include <array>
#include <string>
#include <vector>

struct ArmLinkParams {
    double base_h = 90.0;
    double upper_l = 115.0;
    double fore_l = 105.0;
    double wrist_l = 70.0;
};

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

using JointAngles4 = std::array<double, 4>;
using JointLimits4 = std::array<std::array<double, 2>, 4>;

struct ForwardKinematicsResult {
    Vec3 tcp;
    double pitch_deg = 0.0;
    std::array<Vec3, 5> joints;
};

class ArmKinematicsEngine {
public:
    explicit ArmKinematicsEngine(const ArmLinkParams& params = ArmLinkParams{});

    static double minJerkAlpha(double u);
    ForwardKinematicsResult computeFK(const JointAngles4& q_deg) const;

    std::vector<JointAngles4> planJointMinJerk(
        const JointAngles4& q_start,
        const JointAngles4& q_goal,
        double duration_s,
        const JointLimits4& limits
    ) const;

    bool planCartesianMinJerk(
        const JointAngles4& q_start,
        const JointAngles4& q_goal,
        double duration_s,
        const JointLimits4& limits,
        std::vector<JointAngles4>& out_traj,
        std::string& out_reason
    ) const;

    const ArmLinkParams& params() const { return params_; }

private:
    ArmLinkParams params_;
};
