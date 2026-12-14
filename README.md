# robot-sim-unity (交流ロボコン2027「富士登山」シミュレータ)

第24回交流ロボコン2027「富士登山」向けの Unity 6 + ROS 2 シミュレータです。  
[tmcit-ararobo-2026a/robot-sim-unity](https://github.com/tmcit-ararobo-2026a/robot-sim-unity) をベースに、`field.stl` のフィールド・バケツ・ボールを取り込み、Livox Mid-360 3D LiDAR・IMU・RealSense D435i のシミュレーションおよび [gn10-pointcloud-localization](https://github.com/tmcit-ararobo-2026a/gn10-pointcloud-localization) との連携テストを行えます。

---

## 1. 主な機能と構成

- **2027年「富士登山」フィールド (`Assets/Scenes/Kourobo2027_SimScene.unity`)**:
  - 静的フィールド（フェンス・山頂の机・山小屋・木枠・各ゾーン表示）は `Assets/Models/Field2027/robocon2027_field.fbx` を Y 軸 +90° 回転して ROS `map` に合わせて配置（FBX 内の静的なバケツ・ボール `GameObjects` は非表示）。
  - FBX の床面（`Floor` グループ）は厚さ 1〜4mm の閉じたメッシュで、押し込まれた物体が床を抜けるため、そのコライダーは接触に参加させず（`excludeLayers`、レイキャストには従来どおり当たる）、床下に見えない厚さ 0.2m の `FloorSolidCollider` を置いてロボット・バケツ・ボールを支えています。
  - `field.stl` から分離した中空複合コライダー付きバケツ12個 (`bucket.obj`, 0.978kg)、ボール24個 (`ball.obj`) を物理オブジェクトとして配置。
  - スタートゾーン（4か所）、進入禁止ゾーン（黄色・山頂正面2か所）、オブジェクト交換ゾーン（緑・各タッグ左右境界端 `exchange_tag1` / `exchange_tag2`）、登山口・置き場を可視化。
  - ゾーン・構造物の寸法とルールは公式「競技フィールド図面 ver2」「ルールブック ver2（12月13日修正版）」に準拠。チームの色は点対称（タッグ1左・タッグ2右が赤、タッグ1右・タッグ2左が青）。
- **競技ルール・自動採点・試合AI (`Kourobo2027MatchManager`, `KouroboMatchRobotAI`)**:
  - 3分タイマー、山頂(`×4`)・山小屋(`×2`)・登山口(`×1`)・交換(`×5`)のリアルタイム採点、3D反則・強制リトライ判定。
  - 富士山（山頂・山小屋・登山口）とその上空は両タッグの共有範囲として判定。交換の `×5` はオブジェクトの色で判定（詳細は `docs/field_coordinates.md`）。
  - 自機 (`Robot_Tag1_Left`) に加え、タッグメイト (`Robot_Tag1_Right`) と敵タッグ2台 (`Robot_Tag2_Left/Right`) が試合フロー通りに自律動作。
- **最高得点デモシーン (`Assets/Scenes/Kourobo2027_MaxScoreDemo.unity`)**:
  - `RobotSim > Build Kourobo 2027 Max-Score Demo Scene` で生成。600pt全山頂 / 350pt各段1セットの試合フローを、スコアボード・フェーズ解説・倍速再生・カメラ切替付きで観戦可能。
- **ロボット機構・センサー (`KinematicOmniDrive`, `RobotMechanismController`, `ROSTfPublisher`)**:
  - `W/A/S/D` + `Q/E` 移動に加え、`U/J`（昇降）・`I/K`（リーチ）・`F/Space`（バケツ）・`G/V`（ボール）および ROS 2 `/cmd_vel`, `/mechanism_cmd` に対応。
  - `LivoxMid360Sim` (`/clock`, `/livox/lidar`, `/livox/imu`)、`RealSenseDepthSim` (`/camera/camera/...`)、`ROSTfPublisher` (`/tf`: `base_link -> livox_frame / camera_depth_optical_frame`)。
  - `Kourobo2027Dashboard`: 座標、速度、指令追従誤差(RMS)、スコア、AI難易度・置き場ランダム配置切替を表示。
- **描画 (Universal Render Pipeline 17.7)**:
  - 品質レベルごとの URP アセットと Forward レンダラーは `Assets/URPDefaultResources/` にあります。色空間は Gamma のままです。
  - マテリアルは `Universal Render Pipeline/Lit` です。透明バケツは Alpha + Preserve Specular Lighting で、Built-in Standard の Transparent と同じ合成です。フィールド FBX のマテリアルは、URP が有効な状態で取り込むと Lit になります。
  - URP には `Camera.RenderWithShader` がないため、RealSense の深度と MID-360 の GPU 取得は `SensorDepthRenderer` がパイプラインに依存せず描画します。RealSense の RGB は URP のカメラ描画です。
  - RealSense は ROS 2 のパブリッシャーがあるときだけ毎フレーム撮影します。画像の上下反転と深度の mm 変換は Burst のジョブで行います。深度シェーダーは `Assets/Resources/RealSense/` にあるため、ビルドにも含まれます。
- **座標定義・静的PCDマップ生成ツール**:
  - `config/kourobo2027_map.json`: フィールド、山（山頂1.52m / 山小屋0.60m）、各ゾーン、木枠などの障害物、バケツ・ボール初期位置の座標定義。
  - `config/kourobo2027_static.pcd`: `gn10-pointcloud-localization` 用の静的3D点群マップ（195,052点）。
  - `docs/field_coordinates.md`: ROS (REP-103) / Unity 座標系の詳細リファレンス。

---

## 2. クイックスタート（Unity単体での動作確認）

1. **Unity 6.7 (`6000.7.0f1`)** で本プロジェクトを開きます。
2. `Assets/Scenes/Kourobo2027_SimScene.unity` を開きます（再生成したい場合はメニュー `RobotSim > Build Kourobo 2027 Scene` を実行）。
3. **Play** ボタンを押します。
   - `W / A / S / D`: 前後左右移動
   - `Q / E`: 左右旋回
   - `R`: スタートゾーンへ位置リセット

---

## 3. ROS 2 / `gn10-pointcloud-localization` との連携

### ROS 2 プラグイン（Jazzy）
`Assets/Ros2ForUnity` は [ta9ma12/ros2-for-unity](https://github.com/ta9ma12/ros2-for-unity) 1.4.0 の Jazzy standalone 版（Ubuntu 24.04・Windows 11）です。ROS 2 のライブラリを同梱しているので、Unity 側には ROS 2 のインストールも `source` も要りません。
- Unity は ROS 2 を `source` していない環境（Unity Hub など）から起動します。`source` した端末から起動すると、standalone 版はエラーを出し、正しく動かないことがあります。
- 通信相手の ROS 2 には Jazzy を使います（例：Ubuntu 24.04 の `/opt/ros/jazzy`）。

### ROS 2 トピック一覧
| トピック | 型 | 方向 | 内容 |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Sub | ロボット速度指令 |
| `/mechanism_cmd` | `std_msgs/msg/Float64MultiArray` | Sub | `[lift_m, reach_m, bucket, ball, drop]` |
| `/mechanism_state` | `std_msgs/msg/Float64MultiArray` | Pub | `[actual_lift_m, actual_reach_m, has_bucket, balls]` |
| `/robot/emergency_stop` | `std_msgs/msg/Bool` | Sub | 遠隔非常停止 (Ⅳ-2⑨) |
| `/sim/match_state` | `std_msgs/msg/String` | Pub | 試合フェーズ・残り時間・スコアJSON |
| `/clock` | `rosgraph_msgs/msg/Clock` | Pub | シミュレーション時刻 |
| `/tf` | `tf2_msgs/msg/TFMessage` | Pub | `base_link -> livox_frame / camera_depth_optical_frame` |
| `/livox/lidar` | `sensor_msgs/msg/PointCloud2` | Pub | Mid-360 3D点群 |
| `/livox/imu` | `sensor_msgs/msg/Imu` | Pub | Mid-360 内蔵IMU |
| `/camera/camera/color/image_raw` | `sensor_msgs/msg/Image` | Pub | RealSense RGB画像 |
| `/camera/camera/color/camera_info` | `sensor_msgs/msg/CameraInfo` | Pub | RealSense RGB内部パラメータ |
| `/camera/camera/depth/image_rect_raw` | `sensor_msgs/msg/Image` | Pub | RealSense 深度画像 |
| `/camera/camera/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | Pub | RealSense 深度内部パラメータ |

### 自己位置推定・経路計画の起動例（Ubuntu 24.04 / ROS 2 Jazzy）
1. Unity と ROS 2 ターミナルの `ROS_DOMAIN_ID`（デフォルト `0`）を一致させた状態で、Unity で `Kourobo2027_SimScene.unity` を Play します。
2. ROS 2 側で以下を実行すると、`gn10_pointcloud_localization`（`kourobo2027_static.pcd`）と `gn10_navigation`（進入禁止・境界回避マップ）が起動します。
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/ros2_ws/install/setup.bash
   ros2 launch robot_bringup kourobo2027_sim.launch.py
   ```

---

## 4. STL 再変換・PCD 再生成コマンド

`field.stl` を差し替えた場合や点群密度を変更したい場合は以下を実行します。

> `export_static_pcd.py` は旧 STL 由来の `field_static.obj` から点群を生成します。Unity 上のフィールドは `robocon2027_field.fbx` なので、PCD と形状が一致しない箇所があります。

```bash
# STL -> OBJ 分離変換 & 座標JSON生成
python tools/convert_field_stl.py

# 公式寸法のゾーン・障害物だけ再生成（バケツ・ボールの位置は保持）
python tools/convert_field_stl.py --zones-only

# 静的フィールドOBJ -> PCDマップ生成 (第2引数: 点間隔[m])
python tools/export_static_pcd.py config/kourobo2027_static.pcd 0.025
```

---

## 5. ライセンス / クレジット

- ベースシミュレータ: [tmcit-ararobo-2026a/robot-sim-unity](https://github.com/tmcit-ararobo-2026a/robot-sim-unity) (MIT License)
- 本リポジトリも MIT License に準拠します。
