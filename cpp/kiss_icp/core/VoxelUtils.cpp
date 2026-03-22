#include "VoxelUtils.hpp"

#include <tsl/robin_map.h>

#include <Eigen/Eigenvalues>

namespace kiss_icp {

std::vector<Eigen::Vector3d> VoxelDownsample(const std::vector<Eigen::Vector3d> &frame,
                                             const double voxel_size) {
    tsl::robin_map<Voxel, Eigen::Vector3d> grid;
    grid.reserve(frame.size());
    std::for_each(frame.cbegin(), frame.cend(), [&](const auto &point) {
        const auto voxel = PointToVoxel(point, voxel_size);
        if (!grid.contains(voxel)) grid.insert({voxel, point});
    });
    std::vector<Eigen::Vector3d> frame_dowsampled;
    frame_dowsampled.reserve(grid.size());
    std::for_each(grid.cbegin(), grid.cend(), [&](const auto &voxel_and_point) {
        frame_dowsampled.emplace_back(voxel_and_point.second);
    });
    return frame_dowsampled;
}




std::pair<Eigen::Vector3d, bool> ComputeNormal(const std::vector<Eigen::Vector3d> &points,
                                                 const Eigen::Vector3d &sensor_origin,
                                                 int min_points) {
    // Check minimum point count
    if (points.size() < static_cast<size_t>(min_points)) {
        return {Eigen::Vector3d::Zero(), false};
    }

    // Compute centroid
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    for (const auto &point : points) {
        centroid += point;
    }
    centroid /= static_cast<double>(points.size());

    // Build covariance matrix
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const auto &point : points) {
        Eigen::Vector3d centered = point - centroid;
        covariance += centered * centered.transpose();
    }
    covariance /= static_cast<double>(points.size());

    // Eigendecomposition
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen_solver(covariance);
    if (eigen_solver.info() != Eigen::Success) {
        return {Eigen::Vector3d::Zero(), false};
    }

    // Normal = eigenvector with the smallest eigenvalue (least variance direction)
    Eigen::Vector3d normal = eigen_solver.eigenvectors().col(0);

    // Orient normal towards sensor (required for consistent LiDAR normals)
    Eigen::Vector3d to_sensor = sensor_origin - centroid;
    if (normal.dot(to_sensor) < 0.0) {
        normal = -normal;
    }

    return {normal.normalized(), true};
}



}  // namespace kiss_icp
