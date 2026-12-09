# arc_visualization

ROS 2 visualization packages. The RViz displays live in `arc_rviz_plugins/` and rqt tools in `arc_rqt_plugins/`.

## arc_image_view

Build with `colcon build --packages-select arc_rqt_plugins` in a ROS 2 Jazzy workspace, source the workspace, and run `ros2 run arc_rqt_plugins arc_image_view`. The same plugin is available under **Plugins → Visualization → arc_image_view** in rqt. Add another instance through the rqt menu to compare topics in independent panels.

Choose or type an image topic and press Enter; Refresh updates the topic list. The panel accepts `sensor_msgs/msg/Image` and `sensor_msgs/msg/CompressedImage`, including compressedDepth PNG and RVL. If a typed topic has no publisher yet, the panel waits for one and discovers its message type. The default subscription is Best Effort; use Reliable when needed. A QoS incompatibility is reported in the status line.

Auto interpretation treats `16UC1` as millimetre depth and `32FC1` as metre depth. Image mode displays these encodings as numeric grayscale and preserves their original pixel values. Depth mode uses metres, black for invalid or nonpositive values, and a linear red-to-blue palette from near to far. Auto range uses the current frame's valid minimum and maximum. Uncheck Auto range to fix the range; values outside it use the endpoint colors. On first selecting manual range, the current auto range is copied; a constant depth value is expanded by 0.5 m on each side (with a minimum lower bound of 0 and at least a 1 m interval), and 0–10 m is used if no valid depth is available. Subsequent switches retain the manual range. Single-valued numeric grayscale uses middle gray; nonfinite values are black.

Use the mouse wheel to zoom, drag to pan, and Fit to show the full image. Hover to inspect source pixels; compressed color values are decoded RGB values. Pause freezes the displayed frame while reception continues, and Resume displays the latest received frame. Save writes the complete displayed image as PNG, JPEG or BMP; depth output includes the current color scale in metres. A disconnected source retains its last image and is reported after two seconds. Rqt perspectives retain the topic and depth range settings.

Reception uses a depth-one ROS subscription and retains only the latest pending frame; the displayed reception rate is an exponentially smoothed estimate based on message arrival intervals. QoS uses volatile durability and a keep-last history of one. Depth colors are interpolated linearly between RGB (255, 0, 0) and (0, 0, 255), with the midpoint used for a constant depth. For images shorter than the legend's 80-pixel minimum, saved output adds space below the full-resolution image to keep the legend readable.

## arc_rviz_plugins

RViz2 displays copied from `jsk_rviz_plugins`, with package and C++ namespace renamed to `arc_rviz_plugins`. Image subscriptions use the message type discovered from DDS; no transport hints are required.

- `arc_rviz_plugins/CameraInfo`
- `arc_rviz_plugins/TFTrajectory`
- `arc_rviz_plugins/DepthView` — rectified depth to Points, optional aligned RGB, frame skipping, pixel stride and maximum Z filtering. See [DepthView usage and validation](docs/depth-view.md).

Build in a ROS 2 workspace with `colcon build --packages-select arc_rviz_plugins`, source the workspace, then select these displays under `arc_rviz_plugins` in RViz2. In existing RViz configurations, replace the corresponding `Class: jsk_rviz_plugins/...` or `Class: arc_visualization/...` values with `Class: arc_rviz_plugins/...`.

The imported display sources retain their original JSK BSD license notices. The original `jsk_rviz_plugins` package is unchanged.

CameraInfo topic reception frequency uses a fixed rolling five-second window (messages received in the last five seconds divided by five), measured with a monotonic clock. The initial five seconds are a warm-up period. The status updates even without incoming messages and reaches 0 Hz after five seconds of silence. Resetting the display or changing the topic clears the window.

Image Topic supports `sensor_msgs/msg/Image` and `sensor_msgs/msg/CompressedImage` regardless of the topic name suffix. Unknown topics are retried once per second without creating a subscription until their type is discovered. Unsupported or ambiguous types are reported in the display status.
