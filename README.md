<div align="center">
    <h1>KISS-ICP Modified</h1>
    <p>Point-to-Plane ICP with optional encoder-based motion prediction</p>
</div>

<hr />

## Overview

This is a modified version of [KISS-ICP](https://github.com/PRBonn/kiss-icp), a LiDAR Odometry pipeline developed by PRBonn. The original KISS-ICP uses **point-to-point** ICP registration. This fork introduces two key modifications:

1. **Point-to-Plane ICP**: The registration module now uses surface normals computed via PCA on each voxel, replacing the original point-to-point error metric with a point-to-plane formulation for improved accuracy on planar surfaces.

2. **Encoder-based motion prediction** (optional): When an external encoder (e.g., a rotary encoder) publishes TF transforms, the pipeline can use that information for:
   - **Scan deskewing**: Compensate for motion distortion during a LiDAR scan.
   - **ICP initial guess**: Provide a better starting estimate for the ICP solver.

   When encoder data is not available, the system falls back to the default constant-velocity motion model.

## Modifications from the original KISS-ICP

| Component | Original | Modified |
|-----------|----------|----------|
| `Registration.cpp` | Point-to-point error | Point-to-plane error with surface normals |
| `VoxelHashMap` | Stores points only | Stores points + surface normals per voxel |
| `VoxelUtils` | Voxel grid only | Added `VoxelData` struct and `ComputeNormal` (PCA) |
| `KissICP` pipeline | Constant velocity model | Supports external motion input (encoder) + warm-up period |
| `OdometryServer` | No encoder support | Reads encoder TF and passes motion delta to pipeline |

## Dependencies

- ROS 2 (Humble / Jazzy / Kilted)
- Eigen3
- Sophus
- TBB
- tsl-robin-map

## Install

```sh
cd ~/ros2_ws/src/
git clone https://github.com/FernandoVaras/kiss-icp-p2plane-encoder.git kiss_icp
cd ~/ros2_ws/
colcon build --packages-select kiss_icp
```

## Usage

### Basic usage (without encoder)

```sh
ros2 launch kiss_icp odometry.launch.py topic:=/your/pointcloud_topic
```

### With encoder prediction

Set the encoder parameters in `ros/config/config.yaml`:

```yaml
encoder:
  use_prediction: true
  prerotor_frame: "prerotor_link"
  rotor_frame: "rotor_link"
```

Then launch normally:

```sh
ros2 launch kiss_icp odometry.launch.py topic:=/your/pointcloud_topic
```

The encoder prediction requires a TF tree where transforms between `prerotor_frame` and `rotor_frame` are published at the scan timestamps.

### Playing from a rosbag

```sh
ros2 launch kiss_icp odometry.launch.py topic:=/your/pointcloud_topic bagfile:=/path/to/your/rosbag
```

## Configuration

All parameters can be set in `ros/config/config.yaml`. Key parameters:

| Parameter | Default | Description |
|-----------|---------|-------------|
| `data.max_range` | 100.0 | Maximum point range (m) |
| `data.min_range` | 0.0 | Minimum point range (m) |
| `data.deskew` | true | Enable scan deskewing |
| `mapping.voxel_size` | auto | Voxel size (default: max_range / 100) |
| `mapping.max_points_per_voxel` | 20 | Max points stored per voxel |
| `registration.max_num_iterations` | 500 | Max ICP iterations |
| `registration.convergence_criterion` | 0.0001 | ICP convergence threshold |
| `warmup_frames` | 5 | Frames to accumulate before running ICP |
| `encoder.use_prediction` | false | Enable encoder-based motion prediction |
| `encoder.prerotor_frame` | "prerotor_link" | TF frame before the encoder joint |
| `encoder.rotor_frame` | "rotor_link" | TF frame after the encoder joint |

## Citation

This work is based on the original KISS-ICP paper. If you use this code, please cite:

```bibtex
@article{vizzo2023ral,
  author    = {Vizzo, Ignacio and Guadagnino, Tiziano and Mersch, Benedikt and Wiesmann, Louis and Behley, Jens and Stachniss, Cyrill},
  title     = {{KISS-ICP: In Defense of Point-to-Point ICP -- Simple, Accurate, and Robust Registration If Done the Right Way}},
  journal   = {IEEE Robotics and Automation Letters (RA-L)},
  pages     = {1029--1036},
  doi       = {10.1109/LRA.2023.3236571},
  volume    = {8},
  number    = {2},
  year      = {2023},
  codeurl   = {https://github.com/PRBonn/kiss-icp},
}
```

## License

MIT License - See [LICENSE](LICENSE) for details.
