# robot-sim-unity (交流ロボコン2027「富士登山」シミュレータ)

第24回交流ロボコン2027「富士登山」向けの Unity 6 + ROS 2 シミュレータです。  
[tmcit-ararobo-2026a/robot-sim-unity](https://github.com/tmcit-ararobo-2026a/robot-sim-unity) をベースに、`field.stl` のフィールド・バケツ・ボールを取り込み、Livox Mid-360 3D LiDAR・IMU・RealSense D435i のシミュレーションおよび [gn10-pointcloud-localization](https://github.com/tmcit-ararobo-2026a/gn10-pointcloud-localization) との連携テストを行えます。

---

## 1. 主な機能と構成

- **2027年「富士登山」フィールド (`Assets/Scenes/Kourobo2027_SimScene.unity`)**:
  - 静的フィールド（フェンス・山頂の机・山小屋・木枠・各ゾーン表示）は `Assets/Models/Field2027/robocon2027_field.fbx` を Y 軸 +90° 回転して ROS `map` に合わせて配置（FBX 内の静的なバケツ・ボール `GameObjects` は非表示）。
  - FBX の床面（`Floor` グループ）は厚さ 1〜4mm の閉じたメッシュで、押し込まれた物体が床を抜けるため、そのコライダーは接触に参加させず（`excludeLayers`、レイキャストには従来どおり当たる）、床下に見えない厚さ 0.2m の `FloorSolidCollider` を置いてロボット・バケツ・ボールを支えています。
  - `field.stl` から分離した中空複合コライダー付きバケツ12個 (`bucket.obj`, 0.978kg)、ボール24個 (`ball.obj`) を物理オブジェクトとして配置。
  - 当たり判定は見た目に合わせつつ、プリミティブ中心で軽くしています。フィールドは FBX の低ポリゴンメッシュ（約1,300三角形）をそのまま静的 `MeshCollider` にし、机の脚の間もボールが通れます。バケツは実寸の円すい（底 r=0.108m → 縁 r=0.137m、高さ 0.255m）に沿う12枚の壁と底板、ボールは球です。ロボットは車体の箱に加え、マスト・伸縮マスト・LED・アーム・MID-360 筐体にもそれぞれ箱か球の当たり判定があります。クランプ爪だけは当たり判定がありません（つかむ動作は運動学的で、AI は置いたばかりのバケツを開いた爪で囲んだまま動くため）。
  - 摩擦と反発は `Assets/PhysicsMaterials/` の物理マテリアル6種類で、すべてのコライダーに実物の素材のものを割り当てています。値は `Kourobo2027PhysicsMaterials.cs` が定義し、シーンをビルドするとアセットもその値になります。ルールブックに係数はないため、素材の組み合わせの一般的な値から推定しています（静止摩擦 / 動摩擦、反発）。
    - `FieldFloorVinyl`: 床（ロンリウム＝塩ビの床シート、Ⅱ-⑧）0.55 / 0.45、0.30
    - `FieldWood`: 角材・山小屋の木箱・フェンス（Ⅱ-⑥⑦⑨。フェンスの L 字材は材質の記載がないため木製と仮定）0.50 / 0.40、0.35
    - `FieldDesk`: 山頂の机（コクヨ SSD-N6BG-P。化粧板の天板と塗装スチールの枠が1つのメッシュ）0.35 / 0.28、0.35
    - `BucketPolycarbonate`: バケツ（PO-24A、ポリカーボネート、Ⅴ）0.40 / 0.32、0.25
    - `BallSoftPVC`: ボール（フレンドボール8号、軟質塩ビ、Ⅴ）0.65 / 0.55、0.65
    - `RobotFrame`: ロボットの車体・マスト・アーム・MID-360 筐体 0.40 / 0.32、0.15
  - 摩擦はすべて平均で合成するため、組み合わせの係数は2つの値の平均です（例: バケツと床 0.48 / 0.39、ボールとバケツ 0.53 / 0.44）。反発はボールだけ最大で合成します。膨らんだボールは自分が変形して跳ねるので、どの硬い面に当たっても 0.65 で跳ね返ります。2 m/s（約0.2m の落下）未満の衝突は PhysX が跳ねさせません（`Physics.bounceThreshold`）。
  - ロボットの車体の箱は、下の 40mm を `OmniWheelContact` として分けています。床に触れるのはここだけで、マテリアルを付けず、`KinematicOmniDrive` がオムニホイールの転がり摩擦（0.05、最小で合成）を与えます。その上の車体の箱は 5mm 外に出ているため、横から当たるバケツやボールは車体の摩擦で受けます。
  - バケツ・ボールはシーン上の位置から試合を始めます。Editor で持ち上げたり動かしたりすると、Play Mode 開始時にその位置から重力で落下し、試合リセットやリトライでもその位置に戻ります（置き場ランダム配置がオンのときは置き場内のランダムな位置）。Edit Mode では物理演算が動かないため、落下するのは Play Mode 中だけです。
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
