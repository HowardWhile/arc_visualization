# arc_visualization

> [繁體中文](README_zh.md)

## 1. Quick start

On Linux `amd64` or `arm64`, download and install the latest release packages for
your ROS 2 distribution (`humble`, `jazzy`, or `lyrical`):

```bash
wget -qO- https://raw.githubusercontent.com/HowardWhile/arc_visualization/develop/scripts/install-arc-visualization.sh | bash
```

## 2. What's included

### 2.1. `arc_rviz_plugins`

```text
arc_rviz_plugins
├── CameraInfo         # Camera frustum display (DDS-discovered image projection, 5 s rolling frequency)
├── DepthView          # Rectified depth-to-points 3D display (aligned RGB, frame skip, stride, max-Z filter)
└── TFTrajectory       # Trajectory path display for a selected TF frame
```

### 2.2. `arc_rqt_plugins`

```text
arc_rqt_plugins
└── arc_image_view     # Standalone & rqt image viewer (raw/compressed RGB, colorized depth, pixel readout, export)
```

## 3. Supported platforms

| ROS 2 Distro | Architecture | Qt Version | Debian Packaging |
| --- | --- | --- | --- |
| Humble | `amd64`, `arm64` | Qt5 | Nightly & manual CI |
| Jazzy | `amd64`, `arm64` | Qt5 | Nightly & manual CI |
| Lyrical | `amd64`, `arm64` | Qt6 | Nightly & manual CI |

## 4. Plugin highlights

### 4.1. `arc_image_view` (`arc_rqt_plugins`)

![arc_image_view in rqt showing zoomed compressed RGB, colorized compressedDepth with range bar, grayscale depth, and context menu](./pic/README/image-20261211160556679.png)

- **Topic discovery & QoS**: Select or type any topic and press Enter (use **Refresh** to update the list). Accepts `sensor_msgs/msg/Image` and `sensor_msgs/msg/CompressedImage` (including `compressedDepth` PNG and RVL). If a typed topic has no publisher yet, the panel waits and discovers its type automatically. Defaults to **Best Effort** (switchable to **Reliable**) with volatile durability, keep-last depth 1, and inline QoS mismatch reporting.
- **Image & depth modes**:
  - **Auto** interprets `16UC1` as millimetre depth and `32FC1` as metre depth; **Image** mode displays them as numeric grayscale preserving original values.
  - **Depth** mode renders valid depths in metres using a linear red-to-blue palette (near to far), with black for invalid or non-positive values.
  - **Auto range** tracks the current frame's valid min/max; uncheck it to lock a manual range (initializes from the current auto range, expanding constant depth by ±0.5 m or falling back to `0–10 m`).
- **Interactive inspection & export**: Mouse-wheel zoom, drag pan, **Fit**, hover pixel readout (decoded RGB for compressed images), **Pause**/**Resume** (keeps receiving in the background), and **Save** to PNG, JPEG, or BMP (depth exports include the metre color legend). Disconnected sources retain the last frame and report after 2 seconds. `rqt` perspectives persist topic and depth-range settings.

### 4.2. RViz2 displays (`arc_rviz_plugins`)

- **`CameraInfo`**: Projects camera frustums and optional images onto the view. Image topics support both `sensor_msgs/msg/Image` and `sensor_msgs/msg/CompressedImage` regardless of topic suffix, retrying unknown topics once per second until discovered. Topic frequency uses a 5-second monotonic rolling window and drops to `0 Hz` after 5 seconds of silence.
- **`DepthView`**: Converts rectified depth images into 3D points directly in RViz2 with optional aligned RGB coloring, frame skipping, pixel stride subsampling, and maximum-Z filtering.
- **`TFTrajectory`**: Renders the motion trajectory of any TF frame in the RViz2 scene.

## 5. Development & packaging

Run the unit and integration tests for both packages:

```bash
colcon test --packages-select arc_rqt_plugins arc_rviz_plugins
colcon test-result --verbose
```

To build and verify `.deb` packages locally with Docker and `gh act`, see
[Local Debian packaging](packaging/NOTE.md).

## 6. Help improve it

If `arc_visualization` helps you debug ROS 2 perception pipelines,
[star the project](https://github.com/HowardWhile/arc_visualization/stargazers)
to make it easier for other ROS developers to find. Bug reports and workflow
feedback are welcome through the
[issue tracker](https://github.com/HowardWhile/arc_visualization/issues).

## 7. License

[MIT](LICENSE). The RViz2 display sources in `arc_rviz_plugins` derived from
`jsk_rviz_plugins` retain their original `BSD-3-Clause` license notices.
