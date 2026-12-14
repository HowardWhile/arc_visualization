# arc_visualization

> [繁體中文](README_zh.md)

## 1. Quick start

On Linux `amd64` or `arm64`, download and install the latest release packages for
your ROS 2 distribution (`humble`, `jazzy`, or `lyrical`):

```bash
wget -qO- https://raw.githubusercontent.com/HowardWhile/arc_visualization/develop/scripts/install-arc-visualization.sh | bash
```

## 2. What's included

### 2.1. `arc_rqt_plugins`

| Plugin | Description |
| --- | --- |
| `arc_image_view` | Image viewer (raw/compressed RGB, colorized depth, pixel readout, export) |

### 2.2. `arc_rviz_plugins`

| Plugin | Description |
| --- | --- |
| `CameraInfo` | Camera frustum display |
| `DepthView` | Depth image to 3D point cloud |
| `TFTrajectory` | Display trajectory for a selected TF frame |

## 3. Supported platforms

| ROS 2 Distro | Architecture | Qt Version | Debian Packaging |
| --- | --- | --- | --- |
| Humble | `amd64`, `arm64` | Qt5 | Nightly & manual CI |
| Jazzy | `amd64`, `arm64` | Qt5 | Nightly & manual CI |
| Lyrical | `amd64`, `arm64` | Qt6 | Nightly & manual CI |

## 4. Showcase

### 4.1. rqt plugins (`arc_rqt_plugins`)

- **`arc_image_view`**: Inspects raw and compressed images/depth maps (including `compressedDepth`) in rqt with zoom/pan, pixel readout, depth colorization, and export.

  ![arc_image_view in rqt showing zoomed compressed RGB, colorized compressedDepth with range bar, grayscale depth, and context menu](./pic/README/image-20261211160556679.png)

### 4.2. RViz2 displays (`arc_rviz_plugins`)

- **`CameraInfo`**: Projects camera frustums and optional images onto the scene.
- **`DepthView`**: Converts rectified depth images into 3D point clouds directly in RViz2 with aligned RGB coloring.

  ![DepthView in RViz2](./pic/README/image-20261214091527914.png)

- **`TFTrajectory`**: Renders the motion trajectory of any TF frame in the RViz2 scene.

## 5. Help improve it

If `arc_visualization` helps you debug ROS 2 perception pipelines,
[star the project](https://github.com/HowardWhile/arc_visualization/stargazers)
to make it easier for other ROS developers to find. Bug reports and workflow
feedback are welcome through the
[issue tracker](https://github.com/HowardWhile/arc_visualization/issues).
