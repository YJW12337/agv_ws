#pragma once

#include <Eigen/Geometry>
#include <cmath>

namespace fast_lio {

// One rigid transform per iteration group. The EKF state remains in odom.
// z_offset raises the prior in odom, equivalently lowering the query.
struct PriorAlignment
{
    Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
    Eigen::Vector3d translation = Eigen::Vector3d::Zero();

    bool assign(const Eigen::Quaterniond & q, const Eigen::Vector3d & t, double z_offset)
    {
        if (!q.coeffs().allFinite() || !t.allFinite() || !std::isfinite(z_offset) ||
            std::abs(q.squaredNorm() - 1.0) > 1e-3) return false;
        rotation = q.normalized().toRotationMatrix();
        translation = t - z_offset * rotation.col(2);
        return true;
    }

    Eigen::Vector3d mapPoint(const Eigen::Vector3d & odom_point) const
    {
        return rotation * odom_point + translation;
    }

    // d(n_map.dot(R * p_odom + t) + d)/dp_odom = R^T n_map.
    Eigen::Vector3d odomNormal(const Eigen::Vector3d & map_normal) const
    {
        return rotation.transpose() * map_normal;
    }
};

}  // namespace fast_lio
