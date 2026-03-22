// MIT License
//
// Copyright (c) 2022 Ignacio Vizzo, Tiziano Guadagnino, Benedikt Mersch, Cyrill
// Stachniss.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
#include "KissICP.hpp"

#include <Eigen/Core>
#include <vector>

#include "kiss_icp/core/Preprocessing.hpp"
#include "kiss_icp/core/Registration.hpp"
#include "kiss_icp/core/VoxelHashMap.hpp"

namespace kiss_icp::pipeline {

KissICP::Vector3dVectorTuple KissICP::RegisterFrame(
    const std::vector<Eigen::Vector3d> &frame,
    const std::vector<double> &timestamps,
    const Sophus::SE3d &external_motion) {

    // Check whether external_motion carries meaningful movement
    auto has_valid_external_motion = [&]() -> bool {
        const double trans_norm = external_motion.translation().norm();
        const double rot_norm = external_motion.so3().log().norm();
        return (trans_norm > 1e-6 || rot_norm > 1e-6);
    };

    // Warm-up period: accumulate initial map without running ICP
    if (!warmup_completed_) {
        warmup_frames_count_++;

        const auto &preprocessed_frame = preprocessor_.Preprocess(
            frame, timestamps, Sophus::SE3d());

        const auto &[source, frame_downsample] = Voxelize(preprocessed_frame);

        local_map_.Update(frame_downsample, Sophus::SE3d());

        if (warmup_frames_count_ >= warmup_frames_required_) {
            warmup_completed_ = true;
        }

        return {preprocessed_frame, source};
    }

    // Normal operation (after warm-up)

    // Select motion for deskewing: prefer encoder, fallback to constant velocity
    const Sophus::SE3d motion_for_deskew = has_valid_external_motion()
        ? external_motion
        : last_delta_;

    // Preprocess the input cloud
    const auto &preprocessed_frame = preprocessor_.Preprocess(frame, timestamps, motion_for_deskew);

    // Voxelize
    const auto &[source, frame_downsample] = Voxelize(preprocessed_frame);

    // Get adaptive_threshold
    const double sigma = adaptive_threshold_.ComputeThreshold();

    // Select motion for ICP initial guess: prefer encoder, fallback to constant velocity
    const Sophus::SE3d prediction_delta = has_valid_external_motion()
        ? external_motion
        : last_delta_;

    // Compute initial guess for ICP
    const auto initial_guess = last_pose_ * prediction_delta;

    // Run ICP
    const auto new_pose = registration_.AlignPointsToMap(
        source,
        local_map_,
        initial_guess,
        3.0 * sigma,
        sigma);
    
    // Compute the difference between the prediction and the actual estimate
    const auto model_deviation = initial_guess.inverse() * new_pose;
    
    // Update step: threshold, local map, delta, and the last pose
    adaptive_threshold_.UpdateModelDeviation(model_deviation);
    local_map_.Update(frame_downsample, new_pose);
    last_delta_ = last_pose_.inverse() * new_pose;
    last_pose_ = new_pose;
    
    // Return the (deskew) input raw scan (preprocessed_frame) and the points used for registration (source)
    return {preprocessed_frame, source};
}

KissICP::Vector3dVectorTuple KissICP::Voxelize(const std::vector<Eigen::Vector3d> &frame) const {
    const auto voxel_size = config_.voxel_size;
    const auto frame_downsample = kiss_icp::VoxelDownsample(frame, voxel_size * 0.5);
    const auto source = kiss_icp::VoxelDownsample(frame_downsample, voxel_size * 1.5);
    return {source, frame_downsample};
}

void KissICP::Reset() {
    last_pose_ = Sophus::SE3d();
    last_delta_ = Sophus::SE3d();
    
    warmup_frames_count_ = 0;
    warmup_completed_ = false;
    
    // Clear the local map
    local_map_.Clear();
    
    // Reset adaptive threshold (it will start fresh)
    adaptive_threshold_ = AdaptiveThreshold(
        config_.initial_threshold, 
        config_.min_motion_th, 
        config_.max_range);
}

}  // namespace kiss_icp::pipeline
