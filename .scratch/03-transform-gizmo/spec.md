# TransformGizmo

Status: ready-for-agent

## Problem Statement

RViz2 內建的 Interactive Markers 操作手感笨重且視覺雜亂：六自由度箭頭與圓環常混在一起容易誤觸、難以快速在純位移與純旋轉之間切換、預設缺乏直覺的雙軸平面（XY / YZ / XZ）拖曳操作，且常被點雲或機器人模型遮擋導致無法選取。

使用者希望在 RViz2 中擁有接近 Isaac Sim / Omniverse 風格的 3D Transform Gizmo，能夠乾淨地切換位移與旋轉模式、直覺地沿單軸與雙軸平面操作、不被場景物件遮擋，並直接以標準 `geometry_msgs/msg/PoseStamped` 與 ROS 2 系統溝通。

## Solution

在既有 `arc_rviz_plugins` 套件中新增一組搭配運作的 RViz2 Plugin：`TransformGizmo`（Display）與 `TransformGizmoTool`（Tool）。

- `TransformGizmo` Display 負責以 Ogre3D 繪製 Isaac Sim 風格的 3D Gizmo（Unlit 純色、Always-on-top 不被遮擋、固定螢幕大小）、維護單一目標 Pose 狀態、提供屬性數值微調（含 Position、RPY 與 Quaternion 雙向同步），並以標準 `geometry_msgs/msg/PoseStamped` 發布與選擇性接收外部同步。
- `TransformGizmoTool` 負責滑鼠射線拾取、拖曳操作與鍵盤快捷鍵（`W` 位移、`E` 旋轉、`L` Local/World、`Esc` 取消、`Shift` 反轉吸附），並將空白處與視角相關滑鼠事件透傳給 RViz2 `ViewController`，維持順暢的視角操作。多個啟用中的 Gizmo Display 可同時存在於畫面中，由 Tool 自動選取離攝影機最近被命中的 Gizmo。

## User Stories

1. As an RViz2 使用者, I want a Display named `arc_rviz_plugins/TransformGizmo`, so that I can 在場景中持續顯示一個 Isaac Sim 風格的 3D Transform Gizmo。
2. As an RViz2 使用者, I want a Tool named `arc_rviz_plugins/TransformGizmoTool`（預設快捷鍵 `g`）, so that I can 快速切換進入 Gizmo 互動模式。
3. As an RViz2 使用者, I want 切換到其他 RViz2 工具時 Gizmo 仍保持可見, so that I can 持續觀察目前目標點的位置與姿態。
4. As an RViz2 使用者, I want 在使用 `TransformGizmoTool` 時於空白處拖曳或滾動滾輪仍能操作視角, so that I can 不必反覆切回 Move Camera 工具就能調整觀察角度。
5. As an RViz2 使用者, I want 在場景中新增多個 `TransformGizmo` Display 並由同一個 `TransformGizmoTool` 自動拾取最近命中的 Gizmo, so that I can 同時操作多個獨立的目標 Pose。
6. As an RViz2 使用者, I want to press `W` 或透過屬性切換至 Translate 模式, so that I can 專心調整目標位置而不誤觸旋轉。
7. As an RViz2 使用者, I want to press `E` 或透過屬性切換至 Rotate 模式, so that I can 專心調整目標姿態而不誤觸位移。
8. As an RViz2 使用者, I want Translate 模式顯示 +X（紅）/ +Y（綠）/ +Z（藍）細軸桿與實心圓錐箭頭, so that I can 清楚辨識各軸方向並沿單軸拖曳。
9. As an RViz2 使用者, I want Translate 模式在 -X / -Y / -Z 方向顯示浮空同色小圓錐並可拖曳該軸, so that I can 像 Isaac Sim 一樣輕鬆從負方向拉動且不讓中心過於擁擠。
10. As an RViz2 使用者, I want Translate 模式顯示 XY（藍）/ YZ（紅）/ XZ（綠）三塊與軸線留有間隙的半透明平面方塊, so that I can 精準地只沿單一平面移動而不會誤點到單軸。
11. As an RViz2 使用者, I want Translate 模式在原點顯示面向攝影機的灰色半透明方塊, so that I can 沿目前視角平行平面自由移動目標。
12. As an RViz2 使用者, I want Rotate 模式顯示 X（紅）/ Y（綠）/ Z（藍）三個正交細圓環, so that I can 直覺地繞單一軸旋轉。
13. As an RViz2 使用者, I want 拖曳旋轉時在對應圓環內顯示半透明角度扇形與方向線, so that I can 一眼看出目前轉了多少角度。
14. As an RViz2 使用者, I want Gizmo 採用 Unlit 純色材質與 Always-on-top 渲染, so that I can 在濃密點雲或機器人模型內部依然清晰看見並點選 Gizmo。
15. As an RViz2 使用者, I want Gizmo 預設維持固定螢幕大小（Screen-space scaling）且可調整倍率, so that I can 不論攝影機拉近或拉遠都能順手點擊。
16. As an RViz2 使用者, I want 滑鼠移到可互動部件上時該部件立刻高亮為亮黃色, so that I can 在按下滑鼠前就確認即將操作哪一軸或哪個平面。
17. As an RViz2 使用者, I want 拖曳時在 RViz2 狀態列即時看到位移量或旋轉角度, so that I can 精確掌握操作幅度。
18. As an RViz2 使用者, I want 拖曳中按 `Esc` 立即取消本次操作並還原到拖曳前的 Pose, so that I can 誤拖時快速復原。
19. As an RViz2 使用者, I want to press `L` 或透過屬性在 Local 與 World 座標空間之間切換（預設 Local）, so that I can 依需求選擇沿物件自身方向或參考座標軸操作。
20. As an RViz2 使用者, I want 拖曳預設啟用吸附（位移預設 `0.05 m`、旋轉預設 `15°`）, so that I can 預設就輕鬆對齊整齊的數值。
21. As an RViz2 使用者, I want 拖曳時按住 `Shift` 暫時反轉吸附狀態（預設吸附時按住 `Shift` 取消吸附）, so that I can 隨時進行連續無段微調。
22. As an RViz2 使用者, I want 在屬性中自訂是否啟用吸附與位移／旋轉吸附步距, so that I can 配合不同場景的精度需求。
23. As an RViz2 使用者, I want 拖曳結果輸出為標準 `geometry_msgs/msg/PoseStamped` topic, so that I can 直接對接既有 ROS 2 控制或規劃節點。
24. As an RViz2 使用者, I want 指定 Reference Frame（預設 `<Fixed Frame>`）且 Gizmo 跟隨該 TF frame 移動, so that I can 以 `base_link` 或任意座標系為基準發布 Pose。
25. As an RViz2 使用者, I want 發布模式預設為 `On Drag`（拖曳中節流發布並於放開時補發最終值）, so that I can 即時驅動下游跟隨且不洗版。
26. As an RViz2 使用者, I want 可將發布模式切換為 `On Release`, so that I can 在對接規劃型節點時避免拖曳中途就觸發運動。
27. As an RViz2 使用者, I want 透過選填的 Input Topic 訂閱外部 `geometry_msgs/msg/PoseStamped` 來更新 Gizmo 位置（支援自動 TF 轉換）, so that I can 將 Gizmo 對齊到機器人目前末端姿態或外部指定點。
28. As an RViz2 使用者, I want 拖曳進行中忽略 Input Topic 更新且收到 Input Topic 時不回發至 Output Topic, so that I can 避免外部回授搶走控制權或造成發布迴圈。
29. As an RViz2 使用者, I want 在 Display 屬性欄檢視與手動編輯 `Position (x, y, z)`, so that I can 直接輸入精確座標或歸零。
30. As an RViz2 使用者, I want 在 Display 屬性欄同時檢視與編輯 `Orientation` 的 RPY（度）與 Quaternion（`x, y, z, w`）且兩者自動雙向同步, so that I can 依習慣用歐拉角或四元數檢視與設定姿態。
31. As an RViz2 使用者, I want 在修改 Quaternion 屬性時自動進行正規化並安全處理零向量, so that I can 永遠輸出合法單位四元數。

## Implementation Decisions

- **Plugin 註冊與模組切分**：
  - 在 `arc_rviz_plugins` 新增兩個 RViz2 plugin class：`TransformGizmoDisplay`（註冊為 `arc_rviz_plugins/TransformGizmo`）與 `TransformGizmoTool`（註冊為 `arc_rviz_plugins/TransformGizmoTool`，預設工具快捷鍵 `g`）。
  - 將核心數學與互動邏輯獨立為不依賴 Ogre / Qt / ROS 的純 C++ 核心模組（`TransformGizmoCore`），專責 3D 射線拾取、拖曳幾何計算、吸附與 `Shift` 反轉、取消還原、螢幕縮放係數計算與 RPY ↔ Quaternion 轉換。
  - 將 Ogre3D 幾何建構與材質管理封裝為獨立繪製模組（`TransformGizmoVisual`），管理 Translate 與 Rotate 模式的 `Ogre::ManualObject`、Unlit 材質（關閉 depth check / depth write、設定於 Overlay 之前的獨立高優先級 RenderQueue 以確保 Always-on-top）、Hover 高亮著色與旋轉角度扇形繪製。
  - 建立輕量進程內註冊表（Registry）讓啟用中的 `TransformGizmoDisplay` 實例向 `TransformGizmoTool` 註冊與註銷；每個 Display 對應單一 Gizmo 與單一 Output Topic。

- **射線拾取與多 Gizmo 競爭契約**：
  - 拾取完全採用解析幾何計算（不依賴 Ogre selection buffer）：對正負軸桿與圓錐做 Ray-Segment / Ray-Cone 距離判定、對 XY / YZ / XZ 平面方塊與中心螢幕方塊做 Ray-Plane 求交與邊界檢查、對 X / Y / Z 旋轉圓環做 Ray-Plane 求交與半徑容差判定。
  - 當場景中存在多個啟用中的 Gizmo 時，`TransformGizmoTool` 對所有啟用中 Gizmo 執行拾取並取離攝影機最近且命中的 Gizmo 進行 Hover 高亮或拖曳。
  - 中心灰色方塊採朝向攝影機的 billboard 平面；當未命中任何 Gizmo 部件（或使用中鍵、滾輪、右鍵等非拖曳操作）時，`TransformGizmoTool` 將滑鼠事件透傳給 `context_->getViewManager()->getCurrent()->handleMouseEvent(event)`。

- **拖曳計算與座標空間契約**：
  - 單軸平移（`±X` / `±Y` / `±Z`）：將滑鼠射線投影至該軸線（Ray-Line 最近點），計算相對拖曳起點的軸向位移。
  - 雙軸平面平移（`XY` / `YZ` / `XZ`）與中心螢幕平面平移：計算滑鼠射線與對應平面的交點，取相對拖曳起點的平面位移；若射線幾乎平行平面則安全維持上一有效狀態，避免數值爆衝。
  - 旋轉（`RotX` / `RotY` / `RotZ`）：計算滑鼠射線與旋轉軸垂直平面的交點，以起始向量與當前向量的有號夾角（`atan2`）累算旋轉角度，並在視覺模組同步更新角度扇形。
  - Local 模式以 Gizmo 自身旋轉後的軸向操作；World 模式以 Reference Frame 軸向操作（旋轉仍套用於 Gizmo 姿態，軸向對齊 Reference Frame）。
  - 吸附規則：`effective_snap = snap_enabled XOR shift_held`；啟用時對本次拖曳增量做步距四捨五入（位移步距預設 `0.05 m`，旋轉步距預設 `15°`，步距 `<= 0` 視為不吸附）。
  - 拖曳中按 `Esc` 立即結束拖曳、恢復拖曳開始前的 Pose，並在 `On Drag` 模式下補發一次還原後的 Pose（若拖曳過程中已發過中間值）確保下游狀態一致。

- **ROS 2 資料流與 TF 契約**：
  - Output Topic 發布標準 `geometry_msgs/msg/PoseStamped`，`header.frame_id` 為使用者選定的 Reference Frame（若為 `<Fixed Frame>` 則解析為當前 Fixed Frame 名稱），`header.stamp` 取自 RViz2 ROS node clock。
  - `On Drag` 模式於拖曳中以固定最低間隔（例如 ~30 Hz）節流發布，放開滑鼠時無條件補發最終 Pose；`On Release` 模式僅於放開滑鼠時發布一次。使用者手動編輯屬性數值時即時發布一次。
  - Input Topic 預設為空（不建立 subscription）；填入 topic 後訂閱 `geometry_msgs/msg/PoseStamped`。當 Gizmo 處於非拖曳狀態收到訊息時，若 `header.frame_id` 與 Reference Frame 不同則透過 RViz2 `FrameManager` 轉換至 Reference Frame，更新內部 Pose、視覺與屬性顯示，但**不觸發** Output Topic 發布。

- **Display 屬性與雙向同步契約**：
  - 屬性包含：Output Topic、Publish Mode（`On Drag` / `On Release`）、Input Topic、Reference Frame（`TfFrameProperty`，預設 `<Fixed Frame>`）、Mode（`Translate` / `Rotate`）、Space（`Local` / `World`，預設 `Local`）、Scale（螢幕固定大小倍率，預設 `1.0`）、Snap Enabled（預設 `true`）、Translate Snap (m)（預設 `0.05`）、Rotate Snap (deg)（預設 `15.0`）、Position（`x, y, z`）、Orientation RPY (deg)（`roll, pitch, yaw`）、Orientation Quaternion（`x, y, z, w`）。
  - RPY 採用標準 ZYX（extrinsic XYZ / ROS `tf2` 慣例）與 Quaternion 互轉；編輯任一組屬性時以防重入旗標避免循環觸發，編輯 Quaternion 時自動正規化，若四分量皆近似零則還原為上一個有效單位四元數。

## Testing Decisions

- **好測試的原則**：只驗證對外可觀察行為（拾取結果、Pose 輸出、ROS 2 訊息收發、屬性同步與狀態切換），不綁定 Ogre 內部頂點結構或私有輔助函式，確保重構繪製或內部資料結構時測試仍然穩定。
- **測試切面一（純 C++ 無頭單元測試）**：針對 `TransformGizmoCore` 撰寫 gtest，涵蓋：
  - Translate 模式正負三軸、三平面方塊與中心方塊的射線拾取與邊界容差。
  - Rotate 模式三圓環拾取與多 Gizmo 重疊時取最近命中。
  - 單軸／雙軸平面／螢幕平面位移、三軸旋轉角度計算、平行射線退化保護。
  - Local 與 World 座標空間差異、預設吸附與 `Shift` 反轉吸附、`Esc` 取消還原。
  - RPY（度）↔ Quaternion（`x, y, z, w`）雙向換算、非單位四元數正規化與零四元數保護。
  - 透視與正交投影下的螢幕固定縮放係數計算。
- **測試切面二（RViz2 Plugin 整合測試）**：比照 `arc_rviz_plugins` 既有 RViz2 整合測試模式，使用真實 `VisualizationManager`、`RenderPanel` 與 `RosNodeAbstraction` 載入 `arc_rviz_plugins/TransformGizmo` 與 `arc_rviz_plugins/TransformGizmoTool`（無 `DISPLAY` 時自動 `GTEST_SKIP`），驗證：
  - pluginlib 載入、所有屬性預設值、RPY ↔ Quaternion 屬性雙向同步。
  - `On Drag` 與 `On Release` 真實發布 `geometry_msgs/msg/PoseStamped`（含 `frame_id` 與座標正確性）。
  - Input Topic 接收外部 Pose 更新（含不同 frame TF 轉換、拖曳中忽略、不回發至 Output Topic）。
  - `Tool` 快捷鍵（`W` / `E` / `L` / `Esc`）切換與滑鼠事件透傳／拖曳流程。
- **既有測試先例**：沿用 `arc_rviz_plugins` 現有的「純邏輯處理器無頭 gtest + 真實 RViz2 環境整合 gtest」雙層測試慣例（參照既有 DepthView 單元測試與整合測試）。

## Out of Scope

- 內建 `tf2_ros::TransformBroadcaster` TF 廣播（本版先專注於標準 `geometry_msgs/msg/PoseStamped` 輸出）。
- 相容原生 `visualization_msgs/msg/InteractiveMarker` 協定。
- 額外的獨立 RViz2 `Panel` UI（數值檢視與編輯直接整合於 Display 屬性欄）。
- Scale（縮放）Gizmo 模式與 Rotate 模式的第四圈螢幕軸旋轉環。
- 單一 Display 內建多 waypoint 清單或 `PoseArray` 管理（多目標點直接以新增多個 Display 達成）。

## Further Notes

- 視覺設計以使用者提供的 Isaac Sim / Omniverse Translate Gizmo 參考圖為基準：+X/+Y/+Z 細軸桿配實心圓錐、-X/-Y/-Z 浮空同色圓錐、三塊與軸留間隙的半透明平面方塊（XY 藍、YZ 紅、XZ 綠）與原點灰色面向攝影機方塊。
- 目標環境為 ROS 2 Jazzy，且需維持對既有 `arc_rviz_plugins` Qt5 / Qt6 條件編譯的相容性。
