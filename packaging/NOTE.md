# Local Debian Packaging with `gh act`

使用 `nektos/gh-act` 在本機透過 Docker 直接執行 `.github/workflows/build-deb.yml`，驗證 ROS 2 Jazzy 的 `amd64` 與 `arm64` `.deb` 打包流程。

## 1. 環境需求

- Docker（本機需支援 QEMU binfmt 才能跨架構執行 `linux/arm64`）
- GitHub CLI（`gh`）

安裝 `gh-act` 擴充：

```bash
gh extension install https://github.com/nektos/gh-act
```

## 2. 本機編譯 `.deb`

在 repo 根目錄（`arc_visualization/`）執行。流程已內建 `actions/cache@v4` 快取 `/var/cache/apt/archives`（首次執行建立快取，第二次起免重下載相依套件）；加上 `--pull=false` 可略過重拉 Docker 映像，若想連安裝時間都省下可額外加上 `--reuse` 重用容器。

### `amd64`

```bash
gh act workflow_dispatch \
  -W .github/workflows/build-deb.yml \
  --matrix arch:amd64 \
  --pull=false \
  --artifact-server-path ./dist
```

### `arm64`

```bash
gh act workflow_dispatch \
  -W .github/workflows/build-deb.yml \
  --matrix arch:arm64 \
  -P ubuntu-24.04-arm=catthehacker/ubuntu:act-24.04 \
  --container-architecture linux/arm64 \
  --pull=false \
  --artifact-server-port 34568 \
  --artifact-server-path ./dist
```

### 同時編譯 `amd64` 與 `arm64`

`act` 的 `--container-architecture` 為全域參數，平行執行時需分開啟動並指定不同 `--artifact-server-port`（兩者 artifact 名稱不同，共用 `./dist` 不會互蓋）：

```bash
gh act workflow_dispatch \
  -W .github/workflows/build-deb.yml \
  --matrix arch:amd64 \
  --pull=false \
  --artifact-server-port 34567 \
  --artifact-server-path ./dist &

gh act workflow_dispatch \
  -W .github/workflows/build-deb.yml \
  --matrix arch:arm64 \
  -P ubuntu-24.04-arm=catthehacker/ubuntu:act-24.04 \
  --container-architecture linux/arm64 \
  --pull=false \
  --artifact-server-port 34568 \
  --artifact-server-path ./dist &

wait
```

## 3. 產物位置與清理

- 上傳的 artifact 會儲存在 `./dist/`：
  - `ros-jazzy-arc_rqt_plugins_<version>_<arch>.deb`
  - `ros-jazzy-arc_rviz_plugins_<version>_<arch>.deb`
- 確認測試完成後可清理產物目錄（避免誤加入 git）：

```bash
rm -rf ./dist
```
