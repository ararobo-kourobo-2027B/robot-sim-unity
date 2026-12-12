# robot-sim-unity (交流ロボコン2027「富士登山」シミュレータ)

第24回交流ロボコン2027「富士登山」向けの Unity 6 + ROS 2 シミュレータです。  
[tmcit-ararobo-2026a/robot-sim-unity](https://github.com/tmcit-ararobo-2026a/robot-sim-unity) をベースに、`field.stl` のフィールド・バケツ・ボールを取り込み、Livox Mid-360 3D LiDAR・IMU・RealSense D435i のシミュレーションおよび [gn10-pointcloud-localization](https://github.com/tmcit-ararobo-2026a/gn10-pointcloud-localization) との連携テストを行えます。

---

## 1. 主な機能と構成

- **2027年「富士登山」フィールド (`Assets/Scenes/Kourobo2027_SimScene.unity`)**:
  - `field.stl` から静的フィールド (`field_static.obj`)、バケツ12個 (`bucket.obj`, 0.978kg)、ボール24個 (`ball.obj`) を分離・メートル単位変換（原点＝フィールド床上面中心）して配置。
  - スタートゾーン（4か所）、進入禁止ゾーン（黄色・山頂正面2か所）、オブジェクト交換ゾーン（緑・2か所）を可視化。
- **簡易ロボット（700mm角以内・20kg）**:
  - `KinematicOmniDrive`: `W/A/S/D` + `Q/E` による手動操縦、および ROS 2 `/cmd_vel` 受信による速度制御。
  - `LivoxMid360Sim`: `/livox/lidar` (`sensor_msgs/PointCloud2`) と `/livox/imu` (`sensor_msgs/Imu`) を配信。
  - `RealSenseDepthSim`: `/camera/color/image_raw`、`/camera/depth/image_rect_raw` 等を配信。
  - `Kourobo2027Dashboard`: 画面上に ROS `map` 座標、速度、進入禁止ゾーン警告、リセットボタンを表示。
- **座標定義・静的PCDマップ生成ツール**:
  - `config/kourobo2027_map.json`: フィールド、山（山頂1.52m / 山小屋0.60m）、各ゾーン、バケツ・ボール初期位置の座標定義。
  - `config/kourobo2027_static.pcd`: `gn10-pointcloud-localization` 用の静的3D点群マップ（195,052点）。
  - `docs/field_coordinates.md`: ROS (REP-103) / Unity 座標系の詳細リファレンス。

---

## 2. クイックスタート（Unity単体での動作確認）

1. **Unity 6 (`6000.0.51f1` 推奨)** で本プロジェクトを開きます。
2. `Assets/Scenes/Kourobo2027_SimScene.unity` を開きます（再生成したい場合はメニュー `RobotSim > Build Kourobo 2027 Scene` を実行）。
3. **Play** ボタンを押します。
   - `W / A / S / D`: 前後左右移動
   - `Q / E`: 左右旋回
   - `R`: スタートゾーンへ位置リセット

---

## 3. ROS 2 / `gn10-pointcloud-localization` との連携

### ROS 2 トピック一覧
| トピック | 型 | 方向 | 内容 |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Sub | ロボット速度指令 |
| `/livox/lidar` | `sensor_msgs/msg/PointCloud2` | Pub | Mid-360 3D点群 |
| `/livox/imu` | `sensor_msgs/msg/Imu` | Pub | Mid-360 内蔵IMU |
| `/camera/camera/color/image_raw` | `sensor_msgs/msg/Image` | Pub | RealSense RGB画像 |
| `/camera/camera/depth/image_rect_raw` | `sensor_msgs/msg/Image` | Pub | RealSense 深度画像 |
| `/camera/camera/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | Pub | RealSense カメラ内部パラメータ |

### 自己位置推定の起動例（Ubuntu / WSL2 / Jetson）
1. 本リポジトリの `config/kourobo2027_static.pcd` を `gn10_pointcloud_localization` の `map/` へコピーします。
2. `gn10_pointcloud_localization` のパラメータで `map_source_type: "pcd"`, `map_file_path: "kourobo2027_static.pcd"` を指定して起動します。
3. Unity を Play 状態にすると、`/livox/lidar` と `/livox/imu` を受信して `map -> base_link` の TF が推定されます。

### Windows 版 Unity と WSL2 (Ubuntu 22.04) を連携させる場合
Windows 側には `Assets/Ros2ForUnity/Plugins/Windows/x86_64` および `Assets/StreamingAssets/fastdds_windows_udp.xml`（UDPv4 専用・`maxMessageSize=1400`）を同梱しています。WSL2 側（`networkingMode=mirrored` 推奨）では以下の環境変数を設定して ROS 2 を起動してください。

```bash
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/mnt/c/<path-to-repo>/Assets/StreamingAssets/fastdds_windows_udp.xml
```

---

## 4. STL 再変換・PCD 再生成コマンド

`field.stl` を差し替えた場合や点群密度を変更したい場合は以下を実行します。

```bash
# STL -> OBJ 分離変換 & 座標JSON生成
python tools/convert_field_stl.py

# 静的フィールドOBJ -> PCDマップ生成 (第2引数: 点間隔[m])
python tools/export_static_pcd.py config/kourobo2027_static.pcd 0.025
```

---

## 5. ライセンス / クレジット

- ベースシミュレータ: [tmcit-ararobo-2026a/robot-sim-unity](https://github.com/tmcit-ararobo-2026a/robot-sim-unity) (MIT License)
- 本リポジトリも MIT License に準拠します。
