# 強化学習による目標姿勢への移動（ML-Agents）

ロボットを指定した位置と向き `(x, y, yaw)` へ速く移動させ、そこで安定して止める制御を、Unity ML-Agents の強化学習（PPO）で作ります。
柵・富士山（山頂の机、山小屋）・進入禁止ゾーンと木枠・中央の角材・自チームの物品保管エリア・タッグメイト側・敵タッグ側には入りません。

- 自己位置の入力は **gn10-pointcloud-localization の出力だけ**です。真値やオドメトリは使いません。
- 学習では gn10 の誤差を再現した誤差モデルを使い、評価と実機では本物の gn10 の出力を入力にします。
- 機体・指令経路・自己位置推定の誤差を毎エピソードでランダムに変え、実機の差に耐えるようにします。
- 実機では ROS 2 ノード（onnxruntime）が gn10 の姿勢を購読し、`/cmd_vel` を出します。シミュレータでも同じ構成で評価します。
- 現在のモデルは `kourobo_nav_v10` です。SimScene ＋ gn10 で 60 ゴールすべてに到達し、到達時の誤差は平均 11〜14 mm、0.6 m 以上の移動は 1 m あたり約 1.6 s でした（[8. 結果](#8-結果kourobo_nav_v102026-12-18)）。

---

## 1. 構成

```text
学習（並列・高速）
  Kourobo2027_RLNavTraining.unity（実フィールド × 16、センサーなしのロボット）
    真の姿勢 ──> LocalizationErrorModel（gn10 の誤差を再現） ──> 観測 ──> 方策 ──> 指令経路の遅延・誤差 ──> KinematicOmniDrive
    報酬・終了判定だけが真の姿勢を使う
  mlagents-learn（ML-Agents release/4.2.0, Python 3.10.12, uv）× Linux プレイヤー 4 プロセス

評価・実機（実時間）
  LiDAR（Mid-360） ──> gn10-pointcloud-localization ──> /platform_constraint
                                                           │
  /rl_nav/goal ──> kourobo2027_rl_nav（観測 → ONNX 方策） ──> /cmd_vel ──> 足回り（Unity / 実機）
```

| ファイル | 役割 |
|---|---|
| `Assets/StreamingAssets/rl_nav/kourobo2027_nav_spec.json` | Unity とノードの共通仕様（制御周期、速度スケール、観測スケール、機体寸法、禁止領域）。`tools/make_rl_nav_spec.py` が `config/kourobo2027_map.json` から生成 |
| `Assets/Scripts/RL/NavObservationBuilder.cs`, `NavGeometry.cs`, `NavSpec.cs` | 観測と禁止領域の計算。`ros2/kourobo2027_rl_nav/kourobo2027_rl_nav/nav_features.py` が同じ計算を Python で行う |
| `Assets/Scripts/RL/LocalizationErrorModel.cs`, `NavRandomization.cs` | gn10 誤差モデルとランダム化の範囲 |
| `Assets/Scripts/RL/KouroboNavAgent.cs` | Agent（エピソード、報酬、指令経路） |
| `Assets/Scripts/Editor/KouroboNavTrainingSceneBuilder.cs` | 学習シーンと Linux プレイヤーの生成（`RobotSim > RL Navigation`） |
| `rl/` | uv プロジェクト、学習設定 `config/kourobo_nav_ppo.yaml`、モデル書き出し、解析ツール |
| `ros2/kourobo2027_rl_nav/` | ROS 2 推論ノード、評価用ゴール送信、gn10 記録 |
| `tools/unity/RLNavSimTools.cs`, `RLNavParityExport.cs`, `RLNavPolicyCheck.cs` | SimScene での真値記録・較正走行、C#/Python 一致テスト用データの出力、学習シーンでの決定論的な方策の確認 |
| `tools/rl_nav_sim_eval.sh` | SimScene ＋ gn10 ＋ ノードでの評価を一括で実行 |

---

## 2. 観測・行動・報酬

### 観測（39 値、`NavObservationBuilder`）
すべて「gn10 の最新姿勢」と「その履歴」から計算します。

| 番号 | 内容 |
|---|---|
| 0-1 | ロボット座標系でのゴール位置 / 2 m（±2 で打ち切り） |
| 2-3 | tanh(ロボット座標系でのゴール位置 / 0.1 m)：最終位置決め用の細かいスケール |
| 4 | ゴールまでの距離 / 4 m（1 で打ち切り） |
| 5-7 | ヨー誤差の sin, cos, tanh(誤差 / 0.1 rad) |
| 8-10 | 姿勢履歴（0.1 s 前との差分）から求めた速度 vx, vy, wz（最大速度で正規化） |
| 11-13 | 直前の行動 |
| 14 | 姿勢の古さ（今の時刻 − header.stamp）/ 0.5 s |
| 15-38 | 推定姿勢から 15° ごと 24 方向に、機体（0.64 m 角、推定ヨーの向き）をそのまま平行移動したとき禁止領域に触れるまでの距離 / 2 m（最大 2 m） |

距離は機体中心からではなく機体の形で測ります（仕様の `ray_mode: footprint`、仕様 version 2）。中心からのレイでは、幅 9 cm の中央の角材や構造物の角がレイの間に入って見えず、回転中の機体の角が当たる位置も分からないためです。
機体の角から進む方向へのレイと、禁止領域の角から逆向きのレイの最小値で求めます（凸形どうしが最初に触れるのはどちらかの角なので厳密です）。

禁止領域は `tag1_left` の軸平行矩形で定義し、他チームは x・y の符号反転で使います（フィールドは x = 0、y = 0 について対称）。

| 矩形 | 根拠 |
|---|---|
| `fence_left`, `fence_front` | 柵（床の端 `|x| = 3.25`, `|y| = 3.30`。柵の内面より 20 mm 内側） |
| `enemy_side` | `y > 0`（敵タッグ側）。登山口の敵側半分はルール上入れるが、安全側に禁止 |
| `tagmate_side`, `tagmate_side_beyond_exchange` | `x > 0`（タッグメイト側）。交換ゾーン（`|x| ≤ 0.45`, `y ≤ −2.1`）だけ越えてよい |
| `summit_and_hut` | 山頂の机と山小屋 |
| `no_entry_frame` | 進入禁止ゾーンと木枠 |
| `center_divider` | 中央の角材（自チーム側の半分） |
| `object_storage` | 自チームの物品保管エリア（350×2400、`x ≤ −2.9`, `y ≥ −2.4`）。バケツ 3 個とボール 6 個が試合開始時から置かれるため、足回りは入らず、アームで外から取る前提です |

### 行動
`(vx, vy, wz)` 各 [-1, 1] を 2.0 m/s・2.0 m/s・3.14 rad/s 倍した、ロボット座標系の速度指令です。0.04 s（25 Hz）ごとに決めます。ノードはこれをそのまま `/cmd_vel` に出します。

### 報酬（真の姿勢で計算）
| 項 | 値 |
|---|---|
| ゴールへの接近 | +1.5 × 距離の減少 [m] + 0.3 × ヨー誤差の減少 [rad] |
| 時間 | −0.01 / 判断 |
| ゴール上の精度 | +0.015 × exp(−(d/0.05)² − (yaw/0.05)²) |
| ゴール付近の速さ | −0.004 × exp(−(d/0.08)²) × min(3, v/0.1 + \|ω\|/0.2)：ゴールで止まることを教える |
| 行動の変化 | −k × ‖a − a_prev‖²（k はカリキュラムで 0.002 → 0.008 → 0.02） |
| 柵・構造物への接触 | −1、エピソード終了。柵に当てて止まる動きを覚えると、物理的に止めてくれない保管エリアやチーム境界でも同じ動きをするため |
| 禁止領域への接近 | −0.05 × ((0.03 − 隙間) / 0.03)² / 判断（機体と禁止領域の隙間が 3 cm 未満のとき）。保管エリアやチーム境界はテープだけで機体を止めないため、終了ペナルティだけでは回転中の角のはみ出しや行き過ぎを学びにくい |
| 止まれない速さでの接近 | 真の速度の向きに機体が動ける距離が 0.03 + 0.2 s × 速さ より短いとき、−0.05 × (不足分 / 必要距離)² / 判断。壁沿いに走るのは罰さず、壁へ向かう速さだけを制限する |
| 到達（許容内に 0.4 s 留まり、速度 0.25 m/s・0.5 rad/s 未満） | +1、すぐ次のゴール |
| 禁止領域への侵入（機体 0.64 m 角が 10 mm 以上めり込む） | −1、エピソード終了 |

1 エピソードは 30 s で、到達するたびに次のゴールが出ます。開始位置の 2 割は公式のスタートゾーン（900×900、機体が収まる位置、半分はスタートの向き）です。毎試合ここから出ますが、柵と保管エリアに挟まれていてその場で回転できないため、出方を学ばせます。残りは回転しても禁止領域に触れない位置から始めます。3% / s の確率で到達前にゴールが変わります（経路の再計画）。
ゴールは 30% が 0.03〜0.6 m の短い移動、70% が 0.6〜5 m で、向きの半分は 90° 刻みです。ゴールの機体は禁止領域・構造物から 8 cm 以上離します。gn10 の誤差（p95 で 28 mm）と行き過ぎより大きく取らないと、推定上のゴールに着いただけで境界を越えたり柵に触れたりするためです（5 cm では接触が多発しました）。ノードもこれより近いゴールには警告を出します。

### カリキュラム（学習の進み具合で切り替え）
| パラメータ | 0〜4% | 4〜15% | 15〜100% |
|---|---|---|---|
| ランダム化の幅 `dr_scale` | 0.3 | 0.7 | 1.0 |
| 到達の位置許容 `tolerance_xy` | 0.08 m | 0.05 m | 0.03 m |
| 到達のヨー許容 `tolerance_yaw` | 0.07 rad | 0.045 rad | 0.026 rad（1.5°） |
| 行動変化ペナルティ `action_rate_penalty` | 0.002 | 0.008 | 0.02 |

固定値（`rl/config/kourobo_nav_ppo.yaml` の環境パラメータ）: `settle_speed` 0.25、`settle_yaw_rate` 0.5、`near_goal_speed_penalty` 0.004、`goal_margin` 0.08、`goal_max_distance` 5.0、`clearance_penalty` 0.05、`clearance_margin` 0.03、`approach_penalty` 0.05、`approach_time` 0.2、`contact_ends_episode` 1。開始位置の割合 `start_zone_probability` は既定 0.2（`KouroboNavAgent` の値）です。

学習中の行動は探索ノイズを含みます（行動の標準偏差 0.4〜0.7、速度で 1 m/s 前後）。この状態で「瞬間速度 0.05 m/s 未満」を到達条件にすると到達が一度も起きず学習が進まなかったため（v2・v3 で確認）、到達は「許容範囲内に 0.4 s 留まる」を主条件とし、止まる動作はゴール付近の速さのペナルティで学ばせます。決定論的に動かす評価・実機ではノイズがないので止まります。

---

## 3. ランダム化（`NavRandomization.cs`）

### 自己位置推定（gn10 誤差モデル）
2026-12-18 に SimScene で gn10（v1.4.1、`kourobo2027_sim` 設定）を走らせ、真値と比べた結果（`tools/unity/RLNavSimTools.cs DriveCalibrationRoute` と `rl/tools/analyze_localization.py`、最高 2 m/s）:

| 項目 | 実測 | 学習での範囲（公称値） |
|---|---|---|
| 出力周期 | 50 Hz、欠損なし | 12〜50 Hz（50）、周期ゆらぎ 0〜20% |
| 遅延（受信時刻 − stamp） | 平均 35 ms、p95 50 ms、最大 70 ms | 最小 10〜80 ms（25）+ サンプルごと 0〜50 ms（25） |
| 位置誤差 | 平均 16 mm、p95 28 mm、最大 61 mm | 下の合計 |
| 場所依存の偏り | x に 13 mm、相関時間 0.5 s | エピソード固定の偏り σ 0〜15 mm（8、±2σ で打ち切り）+ OU 過程 σ 2〜15 mm（8）、相関 0.2〜2 s |
| 白色雑音 | 3.6 mm | 2〜10 mm（3.6） |
| ヨー誤差 | 平均 0.035°、σ 0.06° | 白色 0.01〜0.17°、偏り σ 0〜0.23°、OU σ 0〜0.17° |
| 動きに対する遅れ | ほぼ 0（stamp 時点に補正済み） | 0〜40 ms |
| 推定の途切れ・外れ値 | なし | 途切れ 0〜0.3 回/s（0.1〜0.6 s）、外れ値 0〜1%（20〜100 mm） |

実フィールドではシミュレータより誤差が大きくなる前提で、範囲を広げています。

### 駆動と指令経路
| 項目 | 範囲（公称値 = シミュレータの値） |
|---|---|
| 最高速度 | 1.5〜2.2 m/s（2.0）、旋回 2.4〜3.5 rad/s（3.14） |
| 指令の加速・減速の傾き | 加速 2.5〜6、減速 3.5〜9 m/s²、旋回 5〜12 / 7〜16 rad/s² |
| モーターの加速度上限 | 6〜14 m/s²、旋回 12〜24 rad/s² |
| 車輪の摩擦 | 0.02〜0.055（0.05） |
| 質量（慣性モーメントも比例） | 16〜27 kg（20） |
| 指令の遅延 | 0〜80 ms（20） |
| 軸ごとのゲイン誤差 | 0.85〜1.15 |
| 速度の偏り | ±0.03 m/s、旋回 ±0.06 rad/s（曲がり癖） |
| 指令の雑音 | 最大速度の 0〜3% |
| 外乱（押される） | 0〜0.2 回/s、0.1〜0.6 m/s |

車輪の摩擦の上限は、シミュレータの接触モデルで旋回できる範囲に合わせています（摩擦 0.065・旋回加速度 10 rad/s² では旋回が止まります）。
`KinematicOmniDrive` は低速で摩擦の分だけ速度が出ない（指令 0.2 rad/s で 0.05 rad/s）ため、方策はこの不感帯も補償して位置決めします。

---

## 4. 環境構築

| 項目 | バージョン |
|---|---|
| Unity | 6000.7.0f1、`com.unity.ml-agents` 4.2.0（`com.unity.ai.inference` 2.6.1） |
| Python（学習） | 3.10.12（uv）、ML-Agents `release/4.2.0` のソース、torch 2.8.0（CPU 版） |
| Python（ノード） | ROS 2 Jazzy の Python 3.12 + onnxruntime |

```bash
# ML-Agents のソースをこのリポジトリの隣に置く（rl/pyproject.toml が ../../ml-agents を参照）
git clone -b release/4.2.0 https://github.com/Unity-Technologies/ml-agents.git ../ml-agents
cd rl
uv sync
uv run mlagents-learn --help
```

---

## 5. 学習

1. 仕様を変えたら再生成します（変えていなければ不要）。

```bash
python3 tools/make_rl_nav_spec.py
```

2. Unity で学習シーンと Linux プレイヤーを作ります（メニュー `RobotSim > RL Navigation > Build Training Scene` / `Build Linux Training Player`、または CLI）。

```bash
unity command script eval 'return RobotSim.Editor.KouroboNavTrainingSceneBuilder.Build(16);' --timeout 300 --project-path "$PWD"
unity command script eval 'return RobotSim.Editor.KouroboNavTrainingSceneBuilder.BuildLinuxPlayer();' --timeout 900 --project-path "$PWD"
```

3. 学習します（16 フィールド × 4 プロセス、約 5,000 step/s、3,000 万ステップで約 1 時間 40 分）。
既存のモデルから続ける場合は `--initialize-from <前の run-id>` を付けます（カリキュラムは最初から）。

```bash
cd rl
uv run mlagents-learn config/kourobo_nav_ppo.yaml --run-id kourobo_nav_v10 --initialize-from kourobo_nav_v9
uv run tensorboard --logdir results
uv run python tools/train_stats.py kourobo_nav_v10
```

`Nav/GoalsPerEpisode`（30 s あたりの到達数）、`Nav/TimeToGoal`、`Nav/ArrivalErrorXY`、`Nav/Violation`（禁止領域への侵入・構造物への接触で終わったエピソードの割合）を見ます。
`Nav/ViolationContact`（接触の割合）、`Nav/ViolationIn/<領域>`（領域ごとの割合）で原因を分け、プレイヤーのログ（`rl/results/<run>/run_logs/Player-*.log` の `[NavViolation]` 行）で、そのときの真の姿勢・推定姿勢・ゴール・速度を確認できます。

学習中の統計は探索ノイズを含みます。決定論的な方策の性能は、学習シーンを Editor で Play して確かめます（ランダム化は最大、学習器なし）。

```bash
unity command script run --file tools/unity/RLNavPolicyCheck.cs --entry RLNavPolicyCheck.ImportModel \
  --args '["rl/results/kourobo_nav_v10/KouroboNav.onnx"]' --project-path "$PWD"
# 学習シーンを開いて Play してから
unity command script run --file tools/unity/RLNavPolicyCheck.cs --entry RLNavPolicyCheck.Run --args '[true, 6]' --project-path "$PWD"
unity command script run --file tools/unity/RLNavPolicyCheck.cs --entry RLNavPolicyCheck.Summary --project-path "$PWD"
unity command console get --tail 3000 --project-path "$PWD" | grep -c NavViolation
```
Editor で学習する場合は `--env` なしで実行し、学習シーンを Play します。

4. モデルを ROS 2 パッケージへ書き出します（`policy.onnx` と、学習に使った `nav_spec.json` を同じフォルダに置きます）。

```bash
uv run python export_policy.py --run-id kourobo_nav_v10
```

---

## 6. ROS 2 ノード（`kourobo2027_rl_nav`）

| トピック | 型 | 方向 | 内容 |
|---|---|---|---|
| `/platform_constraint` | `geometry_msgs/PoseWithCovarianceStamped` | Sub | gn10 の姿勢（IMU 予測の姿勢は既定で使わない） |
| `/rl_nav/goal` | `geometry_msgs/PoseStamped` | Sub | ゴール（`map` 座標） |
| `/rl_nav/cancel` | `std_msgs/Empty` | Sub | 停止してゴールを破棄 |
| `/cmd_vel` | `geometry_msgs/Twist` | Pub | 速度指令（25 Hz） |
| `/rl_nav/status` | `std_msgs/String`（JSON） | Pub | 状態（`moving` / `arrived` / `pose_lost` / `idle`）、推定誤差、姿勢の古さ |

- 姿勢が 0.3 s 以上届かないとゼロ速度を出します。
- 到達（推定で 30 mm・1.5° 以内に 0.4 s 留まり、推定速度 0.15 m/s 未満）後は既定（`hold_mode: stop`）でゼロ速度を出し、推定がその 2 倍から外れたら再び動きます。
  gn10 の白色雑音（約 4 mm）で 0.1 s の差分速度は 0.05 m/s 程度ゆらぐため、速度の条件は緩くしています。
- 実機の最初の試験では `speed_scale:=0.3` などで指令を絞ります。

```bash
# Jetson / 実機: onnxruntime を入れてからビルド
pip install onnxruntime        # JetPack では onnxruntime-gpu の Jetson 向け wheel でも可
cd ~/ros2_ws/src && ln -s <このリポジトリ>/ros2/kourobo2027_rl_nav .
cd ~/ros2_ws && colcon build --packages-select kourobo2027_rl_nav
ros2 launch kourobo2027_rl_nav rl_nav.launch.py model:=kourobo_nav_v10 team:=tag1_left
```

システムの Python を変えずに試す場合は、`ros2/.venv`（`uv venv --python /usr/bin/python3.12 --system-site-packages`、`uv pip install onnxruntime "numpy<2"`）を作り、その site-packages を `PYTHONPATH` に足して起動します。

```bash
cd ros2 && source /opt/ros/jazzy/setup.bash
colcon build --base-paths kourobo2027_rl_nav --symlink-install && source install/setup.bash
export PYTHONPATH=$PWD/.venv/lib/python3.12/site-packages:$PYTHONPATH
ros2 launch kourobo2027_rl_nav rl_nav.launch.py model:=kourobo_nav_v10 use_sim_time:=true
```

### C# と Python の一致テスト
方策は C# の観測で学習するため、ノードの観測が 1 値でも違うと動きが変わります。C# 側を変えたらデータを出し直し、テストします。

```bash
unity command script run --file tools/unity/RLNavParityExport.cs --entry RLNavParityExport.Export \
  --args '["ros2/kourobo2027_rl_nav/test/fixtures/nav_features_fixture.json"]' --project-path "$PWD"
python3 ros2/kourobo2027_rl_nav/test/test_nav_features.py
```

---

## 7. SimScene での評価（gn10 の出力だけを入力）

Unity Editor でこのプロジェクトを開いた状態で、評価スクリプトを実行します。
`Kourobo2027_SimScene` の Play、他ロボットの AI と強制リトライの停止、機体を `tag1_left` のスタートに置く、
gn10 とノードの起動、ゴール列の送信、真値の記録、採点、後片付け（プロセス停止と Play 終了）までを行います。

```bash
cd ros2 && source /opt/ros/jazzy/setup.bash && colcon build --base-paths kourobo2027_rl_nav --symlink-install && cd ..
tools/rl_nav_sim_eval.sh kourobo_nav_v6 30 1     # モデル名、ゴール数、乱数の種
```

結果は `Temp/rl_nav/eval_<モデル>_s<種>/` に出ます（`summary.txt`：ゴールごとの真の到達時間・最終誤差・最高速度・禁止領域との距離、`localization.json`：gn10 の誤差と遅れ）。
ゴールは `rl/tools/make_eval_goals.py` が禁止領域から 8 cm 以上離して作り、3 つに 1 つは 0.6 m 以下の短い移動です。各ゴールの制限時間は 15 s です。

手で分けて実行する場合の手順です。

```bash
unity command script run --file tools/unity/RLNavSimTools.cs --entry RLNavSimTools.PrepareScene --project-path "$PWD"   # Play 中に
ros2 launch gn10_pointcloud_localization kourobo2027_sim.launch.py
ros2 launch kourobo2027_rl_nav rl_nav.launch.py model:=kourobo_nav_v6 use_sim_time:=true
cd rl && uv run python tools/make_eval_goals.py --count 30 --seed 1 > ../Temp/rl_nav/goals.json && cd ..
unity command script run --file tools/unity/RLNavSimTools.cs --entry RLNavSimTools.RecordGroundTruth \
  --args '[200, "Temp/rl_nav/eval_gt.csv"]' --timeout 400 --project-path "$PWD"     # 別端末で並行
ros2 run kourobo2027_rl_nav goal_sequence --ros-args -p goals_file:=Temp/rl_nav/goals.json \
  -p output:=Temp/rl_nav/eval_events.csv
cd rl && uv run python tools/analyze_eval.py ../Temp/rl_nav/eval_events.csv ../Temp/rl_nav/eval_gt.csv
```

真値はこの採点にだけ使い、方策には入りません。

---

## 8. 結果（`kourobo_nav_v10`、2026-12-18）

学習は 3,000 万ステップ（v9 の重みから開始、約 1 時間 40 分）。最終モデルは `ros2/kourobo2027_rl_nav/models/kourobo_nav_v10/` です。

### SimScene ＋ gn10（実際の自己位置推定だけを入力、30 ゴール × 2 組）
`tools/rl_nav_sim_eval.sh kourobo_nav_v10 30 1` と `... 30 2`。スタート位置（`tag1_left`、ヨー 90°）から 30 ゴールを続けて送ります。

| 指標 | seed 1 | seed 2 |
|---|---|---|
| 到達（ノードの判定 / 真値で 30 mm・1.5° 以内に 0.4 s） | 30 / 30 | 30 / 30 |
| 到達時の位置誤差（真値、平均 / 最大） | 11.3 / 22.4 mm | 14.2 / 29.7 mm |
| 到達時のヨー誤差（平均） | 0.28° | 0.28° |
| 到達までの時間（平均） | 2.16 s | 2.01 s |
| 0.6 m 以上の移動の 1 m あたり時間 | 1.63 s | 1.58 s |
| 最高速度 | 1.98 m/s | 1.98 m/s |
| 禁止領域への侵入・構造物への接近（最小の隙間） | なし（44 mm） | なし（57 mm） |
| gn10 の位置誤差（平均 / p95 / 最大）、遅れ（平均） | 17 / 35 / 216 mm、42 ms | 16 / 34 / 69 mm、46 ms |

隙間は分離軸での下限値で、実際の距離はこれ以上です。gn10 は一時的に 0.2 m 近く外れることがありますが、その間も侵入はありませんでした。

### 学習シーン（全ランダム化、決定論的な方策、`RLNavPolicyCheck.cs`）
遅れ・ノイズを最大まで振った条件（自己位置の遅れ最大約 0.13 s ＋ 指令の遅れ最大 0.08 s、12 Hz まで低下、欠落・外れ値あり）で 16 台 × 約 900 s。
544 エピソード中 117 回（21%、移動の約 2%）が接触または侵入で終わりました（保管エリア 38、柵 28、中央の角材 25、山小屋 14、木枠 10、境界 2）。
実測の gn10 より厳しい条件での余裕を示す値で、実機の遅れがこの範囲の上側にある場合は `speed_scale` を下げて使ってください。

### 経緯（同じ評価での比較）
| モデル | 主な変更 | SimScene ＋ gn10（seed 1） |
|---|---|---|
| v5 | 到達条件・ゴール付近の減速を整理 | 27 / 30 到達。未到達 3 件は保管エリアにかかるゴールで、バケツを押していた |
| v6〜v8 | 保管エリアを禁止領域に、接近ペナルティ、構造物への接触でエピソード終了 | 評価せず（柵に当てて止まる癖が残り、学習中の侵入が多い） |
| v9 | ゴールの余白 5 → 8 cm | 30 / 30、平均 15.5 mm、2.44 s |
| v10 | 機体形状のレイ、止まれない速さでの接近ペナルティ、スタートゾーンからの開始 | 30 / 30、平均 11.3 mm、2.16 s、隙間 44 mm 以上 |

---

## 9. 制約と注意

- 他ロボットと、保管エリアの外に出たバケツ・ボールは避けません（観測に入っていません）。動く障害物は上位の判断（停止、経路の変更）で扱います。
- 保管エリアは禁止領域です。中の物品はアームで外から取る前提で、ゴールは保管エリアの手前に置きます。
- 敵タッグ側の登山口（ルール上は入れる）は禁止領域として扱います。
- 学習した駆動の範囲はシミュレータの `KinematicOmniDrive` を基準にしています。実機の加速度・最高速度が大きく違う場合は `NavRandomization.cs` の範囲を実測に合わせて学習し直します。
- 制御周期（0.04 s）、速度スケール、観測の定義はモデルと一体です。変える場合は `tools/make_rl_nav_spec.py` を変えて学習し直し、モデルと一緒に `nav_spec.json` を書き出します。
- 自己位置の推定が止まると（`max_pose_age` 超え）停止します。gn10 の IMU 予測姿勢は学習で扱っていないので使いません。
