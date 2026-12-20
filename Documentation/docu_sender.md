# Sender and point-cloud message format

[`ZMQPublishPointCloudAction`](../Streamer/Action.py) publishes point clouds for the Unity point-cloud renderer. The Unity subscriber discovers the host on the local subnet using UDP, then subscribes to the `PointCloud` topic over ZeroMQ.

## Usage

Pass positions in meters and colors as normalized RGB values:

```python
publisher = ZMQPublishPointCloudAction()
publisher.set_pointcloud(xyz, rgb)
publisher.execute(num_points=100_000)
```

`xyz` and `rgb` should each have shape `(N, 3)`. The default `num_points` is `100000`; choose a value at least as large as the largest frame you expect to send. Unity uses it to allocate its GPU buffers.

## ZeroMQ multipart message

The publisher sends four frames in this order:

| Frame | Encoding | Contents |
| --- | --- | --- |
| 1 | UTF-8 | Topic: `PointCloud` |
| 2 | 4-byte little-endian unsigned integer | Renderer buffer capacity (`num_points`) |
| 3 | Signed 16-bit integers | XYZ positions converted from meters to millimeters, interleaved as `x, y, z` |
| 4 | Unsigned 8-bit integers | RGB colors converted from `[0, 1]` to `[0, 255]`, interleaved as `r, g, b` |

The coordinate and color frames contain data for the actual `N` points. Keep `num_points >= N` so the Unity GPU buffers can hold the frame. The receiver currently assumes the publisher's packed numeric data uses the host's byte order.

## Network discovery and ports

- UDP discovery listens on port `5556` and responds to `DISCOVER_ZMQ_SERVER`.
- The point-cloud publisher binds a ZeroMQ PUB socket on TCP port `5555`.
- The Unity receiver connects to the discovered host and subscribes to `PointCloud`.
