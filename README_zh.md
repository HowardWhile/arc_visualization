# arc_visualization

> [English](README.md)

## 1. 快速開始

在 Linux `amd64` 或 `arm64` 上執行以下指令，自動下載並安裝對應 CPU 架構與
ROS 2 發行版（`humble`、`jazzy`、`lyrical`）的最新版本：

```bash
wget -qO- https://raw.githubusercontent.com/HowardWhile/arc_visualization/develop/scripts/install-arc-visualization.sh | bash
```

## 2. 包含項目

### 2.1. `arc_rqt_plugins`

| 外掛 | 說明 |
| --- | --- |
| `arc_image_view` | 影像檢視器（原始／壓縮 RGB、深度色條、像素檢視、匯出） |

### 2.2. `arc_rviz_plugins`

| 外掛 | 說明 |
| --- | --- |
| `CameraInfo` | 顯示相機視錐 |
| `DepthView` | 深度影像轉 3D 點雲 |
| `TFTrajectory` | 顯示指定 TF frame 的軌跡 |

## 3. 支援平台

| ROS 2 發行版 | 架構 | Qt 版本 | Debian 打包 |
| --- | --- | --- | --- |
| Humble | `amd64`, `arm64` | Qt5 | Nightly 與手動 CI |
| Jazzy | `amd64`, `arm64` | Qt5 | Nightly 與手動 CI |
| Lyrical | `amd64`, `arm64` | Qt6 | Nightly 與手動 CI |

## 4. 功能展示

### 4.1. rqt plugins（`arc_rqt_plugins`）

- **`arc_image_view`**：在 rqt 中檢視原始與壓縮影像／深度圖（含 `compressedDepth`），支援縮放平移、像素數值檢視、深度範圍上色與影像匯出。

  ![arc_image_view 在 rqt 中並列檢視壓縮 RGB 放大畫面、彩色深度圖、灰階深度圖與右鍵操作選單](./pic/README/image-20261211160556679.png)



### 4.2. RViz2 displays（`arc_rviz_plugins`）

- **`CameraInfo`**：在場景中顯示相機視錐與可選影像投影。
- **`DepthView`**：直接在 RViz2 內將校正後的深度影像轉為 3D 點雲，支援對齊 RGB 上色。

![image-20261214091527914](./pic/README/image-20261214091527914.png)

- **`TFTrajectory`**：在 RViz2 場景中繪製任意 TF frame 的歷史軌跡。

## 5. 一起讓它更好

如果 `arc_visualization` 對你的 ROS 2 感知除錯有幫助，歡迎
[給專案一顆 Star](https://github.com/HowardWhile/arc_visualization/stargazers)，
讓更多 ROS 開發者能找到它。問題回報與使用情境建議歡迎透過
[Issue Tracker](https://github.com/HowardWhile/arc_visualization/issues) 提出。
