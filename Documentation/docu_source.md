# Camera sources

[`Source.py`](../Streamer/Source.py) defines the camera-source interface and the current RealSense and virtual-camera implementations. The base class starts a separate acquisition process and uses shared memory to expose RGB-D frames and generated point clouds to the host-side pipeline.

![Source class diagram](Imgs/Source_Classdiagram.png)

## Source interface

The `Source` base class supports optional RGB-D sharing, point-cloud generation, and segmentation. Subclasses implement `connect()`, `get_frame()`, and `close()`. The acquisition process resizes frames when needed, adjusts camera intrinsics to the output resolution, and can write point positions and colors into shared memory.

Use `get_pcd(device="CPU:0")` to read a new Open3D tensor point cloud. Set `use_pc_creation=True` when constructing the source. Use `get_rgbd_and_config()` when RGB and depth sharing is enabled with `use_imgs=True`.

## RealSense cameras

`RealSenseCamera` uses the Intel RealSense SDK to connect to a camera by serial number, acquire aligned color and depth frames, and retrieve camera intrinsics. The example streamer configures the camera IDs and resolutions in [`Streamer.py`](../Streamer/Streamer.py).

## Virtual cameras and receiver

`VirtualCamera` obtains frames from a `Receiver` buffer, allowing RGB-D data from another process to use the same source interface. The receiver reads a binary ZeroMQ message containing a camera name, image dimensions, RGB and depth byte arrays, and four camera intrinsics (`fx`, `fy`, `cx`, `cy`).

This path requires a sender that follows the packet layout parsed in `Source.py`; the repository does not include a general-purpose RGB-D sender.

## Segmentation

When enabled, the source sends RGB frames to a local ZeroMQ segmentation service and uses the returned mask when generating point clouds. The service is external to this repository; leave segmentation disabled unless the expected service is running.

## Acquisition flow

1. Acquire RGB, depth, and camera intrinsics.
2. Resize frames and update intrinsics when configured output dimensions differ.
3. Optionally generate a point cloud and request a segmentation mask.
4. Publish the latest data through shared memory for the main process.

![Source acquisition activity diagram](Imgs/Source_Activitydiagram.png)
