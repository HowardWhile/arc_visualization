# Changelog

此專案的所有顯著變更都會記錄在此檔案中。

格式基於 [Keep a Changelog](https://keepachangelog.com/zh-TW/1.0.0/)，
並且本專案遵循 [語意化版本](https://semver.org/lang/zh-TW/spec/v2.0.0.html)。

## [Unreleased]

## [0.2.0] - 2026-12-14

### 新增

- **`arc_rqt_plugins`**：新增 `arc_image_view` rqt 外掛與獨立影像檢視器，支援原始與壓縮影像／深度圖（含 `compressedDepth` PNG 與 RVL）、反轉 Turbo 深度著色、互動式色階雙滑桿、旋轉控制、平滑游標縮放、放大像素數值檢視、畫布右鍵另存影像，以及 `--benchmark` 非同步效能測試模式。
- **`arc_rviz_plugins`**：新增 `CameraInfo`（相機視錐與影像投影）與 `TFTrajectory`（指定 TF frame 歷史軌跡）RViz2 displays。
- **`arc_rviz_plugins`**：新增 `DepthView` RViz2 display 與 `DepthViewProcessor`，可將校正後深度影像轉為 3D 點雲，支援對齊 RGB 上色、跳幀、像素步距取樣與最大 Z 值過濾。
- **CI 與打包**：新增 GitHub Actions Debian 打包工作流程（`_build-deb.yml` 與 `deb-manual`／`deb-nightly` 入口），支援 ROS 2 `humble`、`jazzy`、`lyrical` 及 `amd64`／`arm64` 雙架構，並提供 GitHub Release 一鍵安裝腳本。
- **文件**：新增中英文雙語 README（`README.md`、`README_zh.md`）與 `arc_image_view`／`DepthView` 展示截圖。

### 變更

- 將 RViz displays 整理至 `arc_rviz_plugins` 子套件，並將 `arc_rviz_plugins` 與 `arc_rqt_plugins` 版本升級至 `0.2.0`。
- **`arc_rviz_plugins`（`CameraInfo`）**：改由 DDS topic 型別自動探索影像訂閱、改用 5 秒滑動視窗統計接收頻率，並強化訂閱狀態與錯誤回報。
- **`arc_rviz_plugins`（`DepthView`）**：
  - 深度著色改用與 `arc_image_view` 一致的反轉 Turbo colormap（近暖遠冷）。
  - 將 `CameraInfo Topic` 更名為 `Depth CameraInfo Topic`，空白 Topic 屬性顯示灰色 `<select topic>` 提示字。
  - `Use Color Image` 預設改為 `false`，將 `Color Topic` 與 `Color Time Tolerance (s)` 收納至其下並於勾選時自動展開，啟用彩色影像時隱藏 `Color Min/Max Depth (m)`。
- **`arc_rqt_plugins`（`arc_image_view`）**：拆分功能模組並精簡工具列，改為下拉自動刷新 topic 清單與畫布右鍵儲存。

### 移除

- **`arc_rviz_plugins`**：移除 `ImageTransportHintsProperty` 的 `theora` 選項。

### 修復

- **`arc_rqt_plugins`**：改善深度與灰階影像顯示穩定度，並修正 perspective 模式保存問題。
- **跨版本相容性**：補齊 Humble、Jazzy（Qt5）與 Lyrical（Qt6）的 CMake 與 C++ 相容性修正。

[Unreleased]: https://github.com/HowardWhile/arc_visualization/compare/v0.2.0...HEAD
[0.2.0]: https://github.com/HowardWhile/arc_visualization/releases/tag/v0.2.0
