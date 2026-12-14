## Quick Install

On Linux `amd64` or `arm64`, download and install the Debian packages for your ROS 2 distribution (`humble`, `jazzy`, or `lyrical`):

```bash
wget -qO- https://raw.githubusercontent.com/HowardWhile/arc_visualization/master/scripts/install-arc-visualization.sh | bash
```

**Installed packages:**
- `ros-<distro>-arc-rqt-plugins` (`arc_image_view`)
- `ros-<distro>-arc-rviz-plugins` (`CameraInfo`, `DepthView`, `TFTrajectory`)

**Uninstall:**
```bash
sudo apt remove ros-<distro>-arc-rqt-plugins ros-<distro>-arc-rviz-plugins
```

---

## 快速安裝

在 Linux `amd64` 或 `arm64` 上執行以下指令，自動下載並安裝對應 ROS 2 發行版（`humble`、`jazzy`、`lyrical`）的 Debian 套件：

```bash
wget -qO- https://raw.githubusercontent.com/HowardWhile/arc_visualization/master/scripts/install-arc-visualization.sh | bash
```

**會安裝的套件：**
- `ros-<distro>-arc-rqt-plugins`（`arc_image_view`）
- `ros-<distro>-arc-rviz-plugins`（`CameraInfo`、`DepthView`、`TFTrajectory`）

**卸載方式：**
```bash
sudo apt remove ros-<distro>-arc-rqt-plugins ros-<distro>-arc-rviz-plugins
```
