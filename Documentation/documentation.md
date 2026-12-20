# Documentation

PointCloudVR contains two headset rendering paths and a Python-based point-cloud streamer:

| Path | Processing location | Data sent to the headset | Unity scene |
| --- | --- | --- | --- |
| RGB-D reconstruction | Meta Quest GPU | RGB and depth images, camera intrinsics, and culling parameters | [`RGBD.unity`](../Unity/Assets/Scenes/RGBD.unity) |
| Point-cloud rendering | Host computer | XYZ coordinates and RGB colors | [`Points.unity`](../Unity/Assets/Scenes/Points.unity) |

## Architecture

- The Python camera and point-cloud pipeline is in [`Streamer/`](../Streamer/).
- The point-cloud publisher and its ZeroMQ message format are described in [Sender and message format](docu_sender.md).
- The Unity point-cloud renderer is described in [Point-cloud renderer](docu_renderer).
- Camera sources and their shared-memory interface are described in [Sources](docu_source.md).
- The end-to-end point-cloud flow is described in [Main loop](docu_mainloop.md).

## Requirements and setup

### Unity

The project uses Unity **6000.0.24f1**. Open the [`Unity/`](../Unity) directory as a Unity project, allow the Package Manager to resolve dependencies, and configure Android Build Support and XR for your headset. The scenes are in [`Unity/Assets/Scenes/`](../Unity/Assets/Scenes/).

### Python streamer

The example in [`Streamer.py`](../Streamer/Streamer.py) is configured for three Intel RealSense cameras and requires a user-provided calibration YAML file. Set the `POINTCLOUDVR_CALIBRATION` environment variable to its location, and update the camera serial numbers in the script. It defaults to `CUDA:0`; use `CPU:0` if your Open3D installation does not support CUDA.

The streamer imports NumPy, OpenCV, Open3D, PyZMQ, PyYAML, Numba, and the Intel RealSense and Stereolabs ZED Python SDKs. Native SDK and hardware requirements depend on the cameras you use. There is no dependency lockfile or generic camera configuration in this repository.

Run the example from the repository root:

```bash
python Streamer/Streamer.py
```

The RGB-D Unity scene implements the receiving and reconstruction path, but a general-purpose RGB-D sender is not included. Camera calibration, network connectivity, and headset settings must be supplied for each environment.

## Data flow

```text
RealSense cameras
    -> Python acquisition and point-cloud generation
    -> crop and voxel downsample
    -> ZeroMQ publisher
    -> Unity point-cloud renderer on Meta Quest
```

For the RGB-D path, image data is sent to Unity and reconstructed on the headset using a compute shader. The two paths have different message formats; see [Sender and message format](docu_sender.md).
