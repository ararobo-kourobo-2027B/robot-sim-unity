# robot-sim-unity（交流ロボコン2027「富士登山」シミュレータ）

第24回交流ロボコン2027「富士登山」（競技フィールド図面 ver2・ルールブック ver2 準拠）向けの **Unity 6 + ROS 2 Jazzy** シミュレータです。  
実機（Jetson / Ubuntu 24.04）と同じ ROS 2 トピック構成で、自己位置推定・経路生成/追従・強化学習・物体認識を事前に検証できます。

---

## 1. シミュレータにある機能

- **公式フィールド & 物理オブジェクト (`Assets/Scenes/Kourobo2027_SimScene.unity`)**
  - 図面 ver2 準拠のフィールド、バケツ 12 個（透明ポリカ＋色画用紙）、ボール 24 個を物理演算つきで再現。置き場ランダム配置にも対応。
- **自動審判 & 4台自律試合 AI (`Kourobo2027MatchManager`, `KouroboMatchRobotAI`)**
  - 3 分タイマー、山頂（×4）・山小屋（×2）・登山口（×1）・色による交換（×5）のリアルタイム採点、V ゴール判定、3D 反則・強制リトライ。
  - 自機 (`Robot_Tag1_Left`) に加え、タッグメイト 1 台・敵タッグ 2 台が試合フロー通りに自律動作（AI 難易度切替・OFF も可能）。
- **最高得点観戦デモ (`Assets/Scenes/Kourobo2027_MaxScoreDemo.unity`)**
  - 600pt 全山頂 / 350pt 各段 1 セットの試合フローを、スコアボード・フェーズ解説・倍速再生・カメラ切替付きで観戦可能（`RobotSim > Build Kourobo 2027 Max-Score Demo Scene`）。
- **ロボット駆動・機構 & ダッシュボード (`KinematicOmniDrive`, `RobotMechanismController`, `Kourobo2027Dashboard`)**
  - オムニ移動、昇降・リーチ・バケツ/ボール把持をキーボードおよび ROS 2 で操作。
  - 画面上のダッシュボードで、ロボット座標・速度・**速度指令追従誤差（RMS）**・スコア・AI 難易度・カメラ視点をリアルタイム確認。
- **搭載センサー（ROS 2 配信）**
  - **Livox Mid-360**: 3D 点群（モーション歪み再現あり）＋ 内蔵 IMU ＋ `/clock`
  - **RealSense D435i**: RGB 画像 ＋ 深度画像 ＋ `camera_info`
  - **Lakibeam 1**: 2D `LaserScan`（`/lakibeam/scan`、利用時）

---

## 2. チームでやりたいこと × ROS 2 で使うもの

| やりたいこと | Unity シミュレータで使う機能・ファイル | ROS 2 トピック / 連携ポイント |
|---|---|---|
| **① シミュレーション（Unity）** | `Kourobo2027_SimScene.unity`（4台対戦・ルール検証）<br>`Kourobo2027_MaxScoreDemo.unity`（戦略イメージ確認） | 単体プレイ＋`/sim/reset_match`, `/sim/randomize_storage` で反復検証 |
| **② Jetson Orin Nano / Ubuntu 24.04 環境連携** | `Assets/Ros2ForUnity`（Jazzy standalone 版を同梱） | Unity 側は ROS 2 を `source` せず起動し、`ROS_DOMAIN_ID` を合わせるだけで通信可能 |
| **③ 自己位置推定（`gn10-pointcloud-localization`）** | `LivoxMid360Sim`, `ROSTfPublisher`<br>静的 3D マップ: `config/kourobo2027_static.pcd` | `/livox/lidar` (`PointCloud2`)<br>`/livox/imu` (`Imu`), `/tf`, `/clock` |
| **④ 経路生成・経路追従・強化学習 ＆ 指令追従精度確認** | `KinematicOmniDrive`, `RobotMechanismController`<br>`Kourobo2027Dashboard`（**RMS 追従誤差表示**）<br>座標・ゾーン定義: `config/kourobo2027_map.json`<br>強化学習（ML-Agents）: `Kourobo2027_RLNavTraining.unity`, `rl/`, `ros2/kourobo2027_rl_nav`（[docs/rl_navigation.md](docs/rl_navigation.md)） | `/cmd_vel` (Sub), `/mechanism_cmd` (Sub)<br>`/mechanism_state` (Pub), `/sim/match_state` (Pub)<br>`/robot/emergency_stop` (Sub)<br>`/rl_nav/goal` → `/cmd_vel`（推論ノード） |
| **⑤ 物体認識（カメラ / RealSense）** | `RealSenseDepthSim`（D435i モデル・RGB+深度）<br>ランダム配置リセット: `/sim/randomize_storage` | `/camera/camera/color/image_raw`<br>`/camera/camera/depth/image_rect_raw`<br>`.../camera_info` |

---

## 3. クイックスタート

### Unity 単体での動作確認
1. **Unity `6000.7.0f1`** で本プロジェクトを開きます。
2. `Assets/Scenes/Kourobo2027_SimScene.unity` を開いて **Play** ボタンを押します（再生成は `RobotSim > Build Kourobo 2027 Scene`）。

| キー | 操作 | キー | 操作 |
|---|---|---|---|
| `W / A / S / D` | 前後左右移動 | `R` / `Shift+R` | 自機リスポーン / 試合リセット |
| `Q / E` | 左右旋回 | `T` | 任意リトライ |
| `U / J` | マスト昇降 | `X` | 非常停止トグル |
| `I / K` | アーム伸縮（リーチ） | `C` | カメラ視点切替 |
| `F / Space` | バケツ 把持 / 解放 | `G / V` | ボール 把持 / 解放 |

### ROS 2（Ubuntu 24.04 Jazzy / Jetson Orin Nano）との連携
- Unity 側は ROS 2 ライブラリ（`Ros2ForUnity` Jazzy standalone）を同梱しているため、**ROS 2 を `source` していない環境**（Unity Hub 等）から起動してください（`source` 済み端末からの起動は動作不良の原因になります）。
- Unity と ROS 2 側の `ROS_DOMAIN_ID`（既定 `0`）を一致させて `Kourobo2027_SimScene.unity` を Play し、ROS 2 側でナビゲーションや自己位置推定を起動します：

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch robot_bringup kourobo2027_sim.launch.py
```

---

## 4. ROS 2 トピック・サービス一覧

| トピック / サービス | 型 | 方向 | 内容 |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Sub | ロボット速度指令 |
| `/mechanism_cmd` | `std_msgs/msg/Float64MultiArray` | Sub | `[lift_m, reach_m, bucket, ball, drop]` |
| `/mechanism_state` | `std_msgs/msg/Float64MultiArray` | Pub | `[actual_lift_m, actual_reach_m, has_bucket, balls]` |
| `/robot/emergency_stop` | `std_msgs/msg/Bool` | Sub | 遠隔非常停止 (Ⅳ-2⑨) |
| `/sim/match_state` | `std_msgs/msg/String` | Pub | 試合フェーズ・残り時間・スコア・Vゴール JSON |
| `/sim/reset_match` | `std_srvs/srv/SetBool` | Srv | 試合リセット（`data: true` で置き場ランダム配置） |
| `/sim/randomize_storage` | `std_srvs/srv/Trigger` | Srv | 置き場バケツ・ボールのみランダム再配置 |
| `/clock` | `rosgraph_msgs/msg/Clock` | Pub | シミュレーション時刻 |
| `/tf` | `tf2_msgs/msg/TFMessage` | Pub | `base_link -> livox_frame / camera_depth_optical_frame` |
| `/livox/lidar` | `sensor_msgs/msg/PointCloud2` | Pub | Mid-360 3D 点群 |
| `/livox/imu` | `sensor_msgs/msg/Imu` | Pub | Mid-360 内蔵 IMU |
| `/camera/camera/color/image_raw` | `sensor_msgs/msg/Image` | Pub | RealSense RGB 画像 |
| `/camera/camera/color/camera_info` | `sensor_msgs/msg/CameraInfo` | Pub | RealSense RGB 内部パラメータ |
| `/camera/camera/depth/image_rect_raw` | `sensor_msgs/msg/Image` | Pub | RealSense 深度画像 |
| `/camera/camera/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | Pub | RealSense 深度内部パラメータ |

---

## 5. マップ・点群ファイル更新コマンド

- `config/kourobo2027_static.pcd` は Unity 上の `Assets/Models/Field2027/robocon2027_field.fbx`（図面 ver2 準拠・静的バケツ/ボール除外）からサンプリングして生成します。

```bash
# 公式寸法のゾーン・障害物JSONだけ再生成（バケツ・ボールの位置は保持）
python3 tools/convert_field_stl.py --zones-only

# FBX静的フィールド -> PCDマップ生成 (第2引数: 点間隔[m])
python3 tools/export_static_pcd.py config/kourobo2027_static.pcd 0.025
```

---

## 6. 関連ドキュメント・ライセンス

- [docs/mechanical_overview.md](docs/mechanical_overview.md): 制御・ソフト側でやりたいこと（機械班向けのわかりやすいまとめ）
- [docs/upper_layer_plan.md](docs/upper_layer_plan.md): 上位レイヤー（Jetson Orin Nano / ROS 2）方針・下位への要望まとめ
- [docs/field_coordinates.md](docs/field_coordinates.md): 座標系（ROS `map` ⇔ Unity）、公式図面寸法、審判判定仕様
- [docs/simulation_details.md](docs/simulation_details.md): コライダー構成、物理マテリアル係数、URP 17.7 描画の内部仕様
- [docs/unity-agent.md](docs/unity-agent.md): Unity Pipeline / CLI を使ったエージェント操作・自動検証手順
- [docs/rl_navigation.md](docs/rl_navigation.md): ML-Agents 強化学習による目標姿勢への移動（gn10 入力、ドメインランダム化、ROS 2 推論ノード）

**ライセンス / クレジット**:  
ベースシミュレータ [tmcit-ararobo-2026a/robot-sim-unity](https://github.com/tmcit-ararobo-2026a/robot-sim-unity)（MIT License）をベースに構築しており、本リポジトリも MIT License に準拠します。
