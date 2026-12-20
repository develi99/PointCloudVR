# PointCloudVR

Real-time point-cloud streaming and visualization for Meta Quest, built with Python, Unity, C#, and GPU shaders.

PointCloudVR explores two ways to get 3D camera data into a VR headset:

1. **RGB-D reconstruction on the headset:** stream color and depth images to Unity, then reconstruct and render the point cloud with a compute shader.
2. **Point-cloud streaming:** generate and process point clouds on the host, send XYZ coordinates and RGB colors over ZeroMQ, and render them on the headset.

In the point-cloud pipeline, the host combines point data from multiple cameras into one cloud, crops the area of interest, and applies **voxel-grid downsampling** (`voxel_down_sample`) before transmission. Instead of sending every camera's full-resolution RGB-D pixels to the headset, it sends the reduced point cloud. This can lower network traffic; the actual reduction depends on the scene and voxel size. The current example concatenates camera clouds but does not apply its computed extrinsic alignment transform.

Both clips below show the point-cloud streaming pipeline:

| Streaming latency | Point-cloud streaming in action |
| --- | --- |
| ![Point-cloud streaming latency demo](video/Latency.gif) | ![Point-cloud streaming in action](video/PushT.gif) |

The action clip shows two Intel RealSense D435 cameras positioned on the left and right sides of the table.

## What's in the repository

- **Unity renderer:** Quest-oriented RGB-D and point-cloud scenes, GPU compute, and indirect instanced rendering.
- **Python streamer:** RealSense camera acquisition, RGB-D-to-point-cloud conversion, optional multi-camera processing, cropping, voxel downsampling, and ZeroMQ publishing.
- **Network discovery:** the point-cloud receiver can discover the host on the local subnet instead of requiring a fixed IP address.

### Technology

`Python` · `Unity 6` · `C#` · `HLSL` · `Open3D` · `ZeroMQ` · `Meta XR`

## Get started

### Open the Unity project

1. Install Unity **6000.0.24f1** with Android Build Support.
2. Open the [`Unity/`](Unity) folder as a Unity project and let the Unity Package Manager resolve the packages.
3. Open either [`Points.unity`](Unity/Assets/Scenes/Points.unity) or [`RGBD.unity`](Unity/Assets/Scenes/RGBD.unity).
4. Configure the scene and XR settings for your target headset, then build and deploy to an Android/Meta Quest device.

An APK is also included as [`PointCloudVR.apk`](PointCloudVR.apk).

### Run the Python point-cloud streamer

The included [`Streamer.py`](Streamer/Streamer.py) is a hardware-specific example, not a plug-and-play demo. It currently expects three Intel RealSense cameras, a calibration YAML file, camera serial numbers, and an Open3D CUDA device. Before running it:

1. Install the Python dependencies used by the streamer (`numpy`, `opencv-python`, `open3d`, `pyzmq`, `PyYAML`, `numba`, and the Intel RealSense and Stereolabs ZED Python SDKs).
2. Provide a calibration file containing the expected `upper_cam` and `down_cam` extrinsics. Set `POINTCLOUDVR_CALIBRATION` to its path; by default the script looks for `calibration.yaml` in the current directory.
3. Set the camera serial numbers in `Streamer.py` to match your devices. If your Open3D installation has no CUDA support, change the device from `CUDA:0` to `CPU:0`.
4. From the repository root, run:

   ```bash
   export POINTCLOUDVR_CALIBRATION=/path/to/calibration.yaml
   python Streamer/Streamer.py
   ```

The RGB-D Unity scene includes the headset-side receiver and reconstruction path, but this repository does not include a general-purpose RGB-D image sender. See the [documentation](Documentation/documentation.md) for the architecture, data formats, and setup notes.

## Project notes

- Camera calibration, device availability, network setup, and Unity scene configuration are environment-specific.
- The demos are illustrative recordings; this repository does not publish benchmark results.
- The Unity project includes archived experimental assets under `Unity/Assets/Archiv/`.

## License

This project is distributed under the [MIT License](LICENSE).
