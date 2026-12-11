# arc_visualization

> [English](README.md)

## 1. 快速開始

在 Linux `amd64` 或 `arm64` 上執行以下指令，自動下載並安裝對應 CPU 架構與
ROS 2 發行版（`humble`、`jazzy`、`lyrical`）的最新版本：

```bash
wget -qO- https://raw.githubusercontent.com/HowardWhile/arc_visualization/develop/scripts/install-arc-visualization.sh | bash
```

## 2. 包含項目

### 2.1. `arc_rviz_plugins`

```text
arc_rviz_plugins
├── CameraInfo         # 相機視錐顯示（DDS 自動探索影像投影、5 秒滑動視窗頻率監控）
├── DepthView          # 校正後深度影像轉 3D 點雲（對齊 RGB、跳幀、步距取樣、最大 Z 過濾）
└── TFTrajectory       # 指定 TF frame 移動軌跡顯示
```

### 2.2. `arc_rqt_plugins`

```text
arc_rqt_plugins
└── arc_image_view     # 獨立與 rqt 影像檢視器（原始／壓縮 RGB、深度色條、像素檢視、匯出）
```

## 3. 支援平台

| ROS 2 發行版 | 架構 | Qt 版本 | Debian 打包 |
| --- | --- | --- | --- |
| Humble | `amd64`, `arm64` | Qt5 | Nightly 與手動 CI |
| Jazzy | `amd64`, `arm64` | Qt5 | Nightly 與手動 CI |
| Lyrical | `amd64`, `arm64` | Qt6 | Nightly 與手動 CI |

## 4. 外掛功能重點

### 4.1. `arc_image_view`（`arc_rqt_plugins`）

![arc_image_view 在 rqt 中並列檢視壓縮 RGB 放大畫面、彩色深度圖、灰階深度圖與右鍵操作選單](./pic/README/image-20261211160556679.png)

- **Topic 探索與 QoS**：選擇或輸入任意 topic 後按 Enter（按 **Refresh** 更新列表）。支援 `sensor_msgs/msg/Image` 與 `sensor_msgs/msg/CompressedImage`（含 `compressedDepth` PNG 與 RVL）。若輸入的 topic 尚未有 publisher，面板會自動等待並在發佈者出現後探索訊息型別。預設採用 **Best Effort**（可切換為 **Reliable**），使用 volatile durability 與 keep-last depth 1，並在狀態列回報 QoS 不相容訊息。
- **影像與深度顯示模式**：
  - **Auto** 模式會將 `16UC1` 視為毫米深度、`32FC1` 視為公尺深度；**Image** 模式則以數值灰階顯示並保留原始像素值。
  - **Depth** 模式以公尺為單位，使用由近到遠的線性紅到藍配色，無效或非正值顯示為黑色。
  - **Auto range** 會追蹤當前畫面的有效最小／最大值；取消勾選即可鎖定手動範圍（首次切換會沿用當前自動範圍，常數深度會向兩側擴展 ±0.5 m，若無有效深度則預設 `0–10 m`）。
- **互動檢視與匯出**：支援滾輪縮放、拖曳平移、**Fit** 全圖顯示、游標懸停像素數值檢視（壓縮影像顯示解碼後的 RGB）、**Pause**／**Resume**（暫停時背景仍持續接收），以及 **Save** 匯出 PNG、JPEG 或 BMP（深度影像會自動附上公尺色條圖例）。來源斷線時保留最後一張畫面，並在 2 秒後回報狀態；`rqt` perspective 會記住 topic 與深度範圍設定。

### 4.2. RViz2 displays（`arc_rviz_plugins`）

- **`CameraInfo`**：在場景中顯示相機視錐與可選影像投影。Image Topic 支援 `sensor_msgs/msg/Image` 與 `sensor_msgs/msg/CompressedImage`，不限 topic 名稱後綴；未知 topic 會每秒重試一次直到探索完成。接收頻率以單調時鐘計算 5 秒滑動視窗，停止接收滿 5 秒後歸零至 `0 Hz`。
- **`DepthView`**：直接在 RViz2 內將校正後的深度影像轉為 3D 點雲，支援對齊 RGB 上色、跳幀（frame skipping）、像素步距（pixel stride）與最大 Z 值過濾。
- **`TFTrajectory`**：在 RViz2 場景中繪製任意 TF frame 的歷史軌跡。

## 5. 開發與打包

執行兩個套件的單元與整合測試：

```bash
colcon test --packages-select arc_rqt_plugins arc_rviz_plugins
colcon test-result --verbose
```

若想在本機透過 Docker 與 `gh act` 建置並驗證 `.deb` 套件，請參考
[本機 Debian 打包指南](packaging/NOTE.md)。

## 6. 一起讓它更好

如果 `arc_visualization` 對你的 ROS 2 感知除錯有幫助，歡迎
[給專案一顆 Star](https://github.com/HowardWhile/arc_visualization/stargazers)，
讓更多 ROS 開發者能找到它。問題回報與使用情境建議歡迎透過
[Issue Tracker](https://github.com/HowardWhile/arc_visualization/issues) 提出。

## 7. 授權條款

[MIT](LICENSE)。`arc_rviz_plugins` 中衍生自 `jsk_rviz_plugins` 的 RViz2 display
原始碼保留其原有的 `BSD-3-Clause` 授權聲明。
