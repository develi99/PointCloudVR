# Point-cloud streaming pipeline

[`Streamer.py`](../Streamer/Streamer.py) is the example host-side entry point. It acquires point clouds from three configured RealSense cameras, processes them, and publishes them through [`ZMQPublishPointCloudAction`](../Streamer/Action.py).

## Processing flow

1. Read a point cloud from each camera.
2. Combine the point and color tensors.
3. Crop points to the configured 3D bounds.
4. Voxel-downsample the cropped point cloud.
5. Copy the resulting coordinates and colors to the CPU and publish them over ZeroMQ.

The example selects `CUDA:0` for Open3D processing. Change the device in `Streamer.py` to `CPU:0` when using a CPU-only Open3D build.

## Configuration and limitations

The script requires a calibration YAML file and camera serial numbers for the local setup. Set `POINTCLOUDVR_CALIBRATION` to the file path and update the serial numbers before running it. The example computes an extrinsic transform, but the current merge path concatenates the original camera point clouds; it does not apply that transform to the merged points.

The crop bounds and voxel size are constants in the example and should be tuned for the capture environment. The Unity renderer's point capacity must be large enough for the largest published frame; see [Sender and message format](docu_sender.md).

## Publish a point cloud

The publisher expects XYZ positions in meters and RGB colors in the range `[0, 1]`:

```python
import Action as a

publisher = a.ZMQPublishPointCloudAction()
publisher.set_pointcloud(xyz, rgb)
publisher.execute(num_points=100_000)
```

`num_points` configures the renderer's buffer capacity; it should be at least as large as the number of points in the payload. The publisher sends the actual coordinates and colors in separate ZeroMQ frames. See the [message format](docu_sender.md).
