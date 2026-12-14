## Quick Install

On Linux `amd64` or `arm64`, download and install the Debian packages for your ROS 2 distribution (`humble`, `jazzy`, or `lyrical`):

```bash
wget -qO- https://raw.githubusercontent.com/HowardWhile/arc_visualization/master/scripts/install-arc-visualization.sh | bash
```

## Highlights

### `arc_rqt_plugins`
- **`arc_image_view`**: New rqt plugin and standalone image viewer supporting raw and compressed RGB/depth images (including `compressedDepth` PNG and RVL), inverted Turbo depth colorization, interactive dual-slider range control, image rotation, smooth cursor-centered zoom, zoomed-in pixel value readout, canvas right-click image export, and `--benchmark` asynchronous performance mode.

### `arc_rviz_plugins`
- **`DepthView`**: New RViz2 display converting rectified depth images into 3D point clouds in real time, with inverted Turbo depth coloring, aligned RGB coloring, frame skipping, pixel stride subsampling, and max-Z filtering.
- **`CameraInfo`**: Automatic image subscription discovery via DDS topic types, 5-second sliding-window receive rate reporting, and improved subscription status and error feedback.
- **`TFTrajectory`**: Renders the motion trajectory of any selected TF frame in RViz2.

### Supported Platforms
- Debian packages for ROS 2 **Humble** (Qt5), **Jazzy** (Qt5), and **Lyrical** (Qt6) on `amd64` and `arm64`.
