# oni_nav_contoler

鬼ごっこの鬼役ロボット向けの **ROS 2 Humble ナビゲーション・制御ノード**（Node 2）です。
カメラの BBox、Livox Mid-360（LiDAR / IMU）、オドメトリからターゲットの位置を推定し、Acados の NMPC で 3 輪オムニホイール用の `cmd_vel` を 20 Hz で出力します。

シミュレータ（Gazebo）で調整したパラメータは、実機でも**同じ launch・同じ YAML** で使えます（[パラメータ構成](#パラメータ構成シミュレータと実機)）。

詳細な仕様は [doc/specification.md](doc/specification.md) を参照してください。

## 構成と動作

| モジュール | 役割 |
|-----------|------|
| 状態推定 (EKF) | IMU で予測し、オドメトリで更新 |
| ターゲット位置推定 | フェーズ A: BBox の位置と高さから推定（距離 = `K_calib / h`）。フェーズ B: BBox の視錐台内にある LiDAR 点を DBSCAN でクラスタリング |
| NMPC (Acados) | `base_link` 座標系でターゲットへ追従（SQP-RTI、N = 20、dt = 0.05 s） |
| フェイルセーフ | BBox が `target_lost_timeout_ms` 以上途切れたらロストと判定し、`/nav/target_lost` で通知 |
| 近接ハンド | 追跡中に距離が `hand_distance_m`（1 m）以下になった立ち上がりで `/hand=true`、`hand_pulse_ms`（500 ms）後に `false` |
| モーション制御 | `/system/state` に応じて、追従・探索旋回・減速停止を切り替え |
| 安全装置（速度ガード） | 最後に指令を制限する。近くに物があれば減速し、近い点へ向かう速度を削る（[安全装置](#安全装置速度ガード)） |
| システム状態 | 本番ではこのノードが `/system/state` を publish する。人物トラッカの BBox から `IDLE` / `CHASE` / `LOST` / `STOP` を決める |

`/system/state` の状態ごとの挙動:

| `SystemState` | 挙動 | `/nav/debug` の `nav_status` |
|---------------|------|------------------------------|
| `IDLE`（起動直後の既定） | 速度 0 | `IDLE` (0) |
| `CHASE` | NMPC の出力で追従。ロスト中は自動で `LOST` と同じ探索旋回に切り替え、再捕捉したら追従に戻る | `CHASE` (1) / `REACQUIRE` (3) |
| `LOST` | 並進を `decel_rate` で減速停止し、最後に見えた側へその場で 60° 旋回して 1.5 秒停止する動作を繰り返す | `REACQUIRE` (3) |
| `STOP` | `decel_rate` で減速して停止 | `STOPPED` (4) |

既定の `system_state_mode: auto` では、外部の状態ノードは不要です。

| 条件 | publish する状態 |
|------|------------------|
| 追跡前（BBox が `lost: true` かつ `h <= 0`、または未受信） | `IDLE` |
| `lost: false` かつ `h > 0`（人物トラッカが追跡中） | `CHASE` |
| 追跡中に `target_lost_timeout_ms` 以上見失った | `LOST`（再捕捉で `CHASE`） |
| 追跡を手放して BBox の高さが 0 に戻った | `IDLE` |
| `CHASE` または `LOST` のまま BBox が `bbox_timeout_ms` 以上途切れた | `STOP`（BBox が戻れば上の表で再開） |

`CHASE` でも、次の場合は `cmd_vel` が 0 になります。

- 最初の BBox を受信する前
- ターゲットが無効なとき（BBox が消えてからロストと判定されるまでの間も含む）
- オドメトリを一度も受信していない（EKF が未初期化）
- Acados なしでビルドされている

## 必要環境

- Ubuntu 22.04 / ROS 2 Humble
- CMake 3.8 以上、Eigen3
- Acados v0.3.6（`deps/acados_install` にビルド。手順は下記）
- [oni_msgs](https://github.com/kei487/oni_msgs)（別リポジトリのメッセージ定義）

## セットアップ

以下では、ワークスペースを `~/oni_ws` として説明します。

### 1. ソースを取得する

colcon ワークスペースの `src/` に置く方法（推奨）:

```bash
mkdir -p ~/oni_ws/src && cd ~/oni_ws/src
git clone git@github.com:kei487/oni_nav_contoler.git
git clone git@github.com:kei487/oni_msgs.git
```

このリポジトリ自体をワークスペースのルートにする場合は、`oni_nav_contoler/` で `vcs import < oni_nav.repos` を実行して `oni_msgs` を取得します。その場合、以下の `~/oni_ws` は `oni_nav_contoler/` に読み替えてください。

### 2. Acados をビルドする（初回のみ）

```bash
cd ~/oni_ws/src/oni_nav_contoler
mkdir -p deps && cd deps
git clone --depth 1 --branch v0.3.6 https://github.com/acados/acados.git
cd acados && git submodule update --init --recursive
mkdir -p build && cd build
cmake -DACADOS_INSTALL_DIR="$(realpath ../..)/acados_install" \
      -DACADOS_WITH_QPOASES=ON -DCMAKE_BUILD_TYPE=Release ..
make -j"$(nproc)" install
```

`deps/acados_install/lib/libacados.so` ができていれば完了です。`deps/` は `.gitignore` の対象です。

### 3. ビルドする

```bash
cd ~/oni_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to oni_nav_controller
source install/setup.bash
```

- CMake が `deps/acados_install` を自動で検出します。別の場所にある場合は `--cmake-args -DACADOS_INSTALL_DIR=/path/to/acados_install` を付けてください。
- Acados が見つからないと、`Acados not found ... NMPC disabled` という警告が出て、NMPC なしでビルドされます。この状態では追従しません。
- `install/setup.bash` を source すると、Acados のライブラリパスも `LD_LIBRARY_PATH` に追加されます。
- `c_generated_code/` の生成コードに関する `unused parameter` の警告は無視して構いません。

### 4. テストする

```bash
cd ~/oni_ws
colcon test --packages-select oni_nav_controller
colcon test-result --verbose
```

## 起動

### 実機

```bash
cd ~/oni_ws/src/oni_nav_contoler
./exec.bash                                              # 共通 YAML のみ
./exec.bash override_params_file:=$HOME/robot_nav.yaml   # 実機用の上書き YAML を重ねる
```

`exec.bash` は、ワークスペース（`$ONI_WS`、このリポジトリ自身、または `<ws>/src/oni_nav_contoler` の `<ws>`）を探して環境を読み込み、`nav_controller.launch.py` を起動します。`key:=value` の形の引数は、そのまま launch 引数として渡されます。

`ros2 launch` で直接起動することもできます。

```bash
source ~/oni_ws/install/setup.bash
ros2 launch oni_nav_controller nav_controller.launch.py override_params_file:=$HOME/robot_nav.yaml
```

起動ログに次の行が出ます。`NMPC DISABLED` になっていないか、トピック名が意図どおりかを確認してください。

```
NavControllerNode started at 20.0 Hz (NMPC enabled, cmd_vel: /cmd_vel, odom: /odom, lidar: /livox/lidar)
```

#### launch 引数（`nav_controller.launch.py`）

| 引数 | 既定値 | 説明 |
|------|--------|------|
| `sim` | `ONI_NAV_SIM`（未設定の場合は `false`） | `true` で Gazebo 用の上書き YAML とシミュレーション時刻を既定にする |
| `params_file` | `share/oni_nav_controller/config/nav_controller.yaml` | 共通パラメータ |
| `override_params_file` | （空） | ロボットやシミュレータ固有の上書き YAML。空で `sim:=true` の場合は `omni_sim_nav_test` の Gazebo 用 YAML |
| `cmd_vel_topic` | （空 = YAML の値） | 出力トピックを上書き |
| `odom_topic` | （空 = YAML の値） | オドメトリのトピックを上書き |
| `use_cmd_vel_odom` | `false` | `true` で速度指令を積分する暫定オドメトリノードも起動 |
| `use_sim_time` | `sim` の値 | シミュレーション時刻を使う |
| `publish_lidar_tf` | `true` | 実機で `base_link` → `lidar_link` を配信。URDF 等で配信済みなら `false` |
| `publish_camera_tf` | `true` | `base_link` → `camera_link` → `camera_optical_frame` を publish（`use_sim_time:=true` のときは出さない） |
| `camera_xyz` | `0 0 0.64` | `base_link` → `camera_link` の並進 [m]（空白区切り） |
| `camera_rpy` | `0 0 0` | `base_link` → `camera_link` の RPY [rad]（空白区切り。水平・前方向き） |
| `system_state` | （空） | `auto` / `idle` / `chase` / `lost` / `stop`。空なら YAML の `system_state_mode`（既定 `auto`）。指定するとそのモードをこのノードが publish し、外部購読は使わない |
| `use_external_system_state` | （空） | `true` で `/system/state` を購読し、自分では publish しない（シミュレータとモック）。空なら YAML。`system_state` を指定したときは無視 |
| `respawn` | `false` | ノードが終了したら 2 s 後に再起動する |
| `log_level` | `info` | ログレベル |

#### 実機での立ち上げ手順

1. センサが届いているか確認します。
   ```bash
   ros2 topic hz /livox/lidar  # /livox/imu、/odom、/perception/bbox も個別に確認
   ros2 topic echo /livox/lidar --field header --once  # frame_id が lidar_link か確認
   ```
2. ナビを停止状態で起動し、別端末で [TF](#tf) を一つずつ確認します。
   ```bash
   ros2 launch oni_nav_controller nav_controller.launch.py system_state:=idle
   ```
   ```bash
   ros2 run tf2_ros tf2_echo base_link camera_link
   ros2 run tf2_ros tf2_echo base_link camera_optical_frame
   ros2 run tf2_ros tf2_echo base_link lidar_link
   ```
3. [実機カメラの校正](#実機カメラの校正)を行います。`idle` は出力が常に 0 なので、推定値だけを確認できます。ターゲットを前方や左右に置き、`ros2 topic echo /nav/debug` の `p_target` が実際の位置と合っているかを見てください。`p_target` は `base_link` 座標 [m] で、x が前方、**y が左を正**とします。距離がずれる場合は `K_calib` を校正します。
4. 校正後は停止状態のナビを終了して起動し直します。引数なしの `auto` では、人物トラッカが対象を追跡する（`/perception/bbox` の `lost: false`）まで `IDLE` のまま動きません。登録されたら `CHASE` になり追従します。車輪を浮かせて向きを見るときは `system_state:=chase` で状態を固定できます。
5. 周囲の安全を確保して実走します。見失うと `LOST` でその場旋回と停止を繰り返し、再捕捉で追従に戻ります。

`system_state:=chase` は、対象が写っていなくてもロスト判定のあと探索旋回に入ります。すぐに止められる状態で実行してください。引数なしの `auto` は、一度追跡してから見失うまで旋回しません。

### ドライバ完成までの暫定オドメトリ

ドライバが `/odom` を配信するまでは、`use_cmd_vel_odom:=true` を指定してナビと暫定ノードを一緒に起動できます。

```bash
source ~/oni_ws/install/setup.bash
ros2 launch oni_nav_controller nav_controller.launch.py use_cmd_vel_odom:=true
```

ナビと同じ速度指令・オドメトリのトピック、機体フレーム、時刻を使います。ドライバがオドメトリを配信するようになったら、`use_cmd_vel_odom` を省いて起動してください。

`/cmd_vel`（`geometry_msgs/msg/Twist`）の `linear.x`、`linear.y`、`angular.z` を積分し、起動時の原点からの姿勢と機体座標系の速度を `/odom`（`nav_msgs/msg/Odometry`）に既定で 20 Hz で配信します。最後の指令から 0.5 秒で積分を止め、姿勢を保持してゼロ速度を配信します。例えば `linear.x = 1.0 m/s` の指令を一度だけ受信した場合、既定の設定で前進距離は 0.5 m です。速度指令からの推定なので、滑りや空転、車体の停止による実際の動きとの差が積み重なります。配信対象は Odometry メッセージのみです。

単独で動作確認するときは `ros2 run oni_nav_controller cmd_vel_odom_node` で起動できます。単独起動では `--ros-args -p` で `cmd_vel_topic`、`odom_topic`、`publish_rate_hz`、`cmd_vel_timeout`（秒）、`odom_frame_id`、`base_frame_id` を変更できます。

### モック（ハードウェアなし）

```bash
./exec.bash mock chase     # MODE: chase | idle | lost | stop
```

`mock_nav_inputs.py` が、偽の `/perception/bbox`・`/odom`・`/livox/imu`・`/system/state` を publish します。実センサとぶつかるので、**実機では実行しないでください**。

### シミュレータ（Gazebo）

両方の端末でワークスペースの環境を読み込み、ナビと Gazebo をそれぞれ起動できます。

```bash
# 端末 1
ros2 launch oni_nav_controller nav_controller.launch.py sim:=true

# 端末 2
ros2 launch omni_sim_nav_test nav_sim_test.launch.py launch_nav_controller:=false
```

`sim:=true` で、Gazebo の時刻と `omni_sim_nav_test/config/nav_controller_sim.yaml` が適用されます。端末 1 で `export ONI_NAV_SIM=true` を実行すれば、起動時の `sim:=true` は省略できます。まとめて起動する場合は次のコマンドを使います。

```bash
ros2 launch omni_sim_nav_test nav_sim_test.launch.py        # Gazebo GUI + 逃げる赤い円柱
ros2 launch omni_sim_nav_test nav_headless_test.launch.py   # Gazebo なしのシナリオ試験
```

詳しい手順は `omni_sim_nav_test/doc/TESTING.md` を参照してください。

## パラメータ構成（シミュレータと実機）

パラメータは次の順に読み込まれ、後のものが優先されます。

1. `params_file`: 共通 YAML（`oni_nav_controller/config/nav_controller.yaml`）
2. `override_params_file`: 環境ごとの上書き YAML
3. launch 引数の `cmd_vel_topic` / `odom_topic` / `use_sim_time`

```
config/nav_controller.yaml（共通。シミュで調整済み）
 ├─ + omni_sim_nav_test/config/nav_controller_sim.yaml       → Gazebo
 ├─ + omni_sim_nav_test/config/nav_controller_headless.yaml  → headless 試験
 └─ + 実機用の上書き YAML（例: ~/robot_nav.yaml）            → 実機
```

- **挙動の調整値は共通 YAML に置きます**（探索旋回、ロスト判定、減速、EKF ノイズ、クラスタリングなど）。最後の有効な BBox が画面右なら右、左なら左に `omega_max` で旋回します。画面中央や有効な BBox の履歴がない場合は左です。オドメトリのヨー角で 60° に達したら速度指令を `reacquire_pause_duration_s`（既定 1.5 秒）だけゼロにします。オドメトリを利用できない間は、速度ガード適用後の角速度指令から旋回角を推定します。
- **上書き YAML には、ハードウェアで決まる値だけを書きます**（トピック名、フレーム名、カメラ、`K_calib` など）。シミュ用の上書き YAML は、Gazebo のカメラ（1920×1080、HFOV 120°）と高さ 1.0 m の円柱に合わせた値なので、実機には流用できません。
- 型が double のパラメータは、YAML でも `300.0` のように小数で書いてください。整数で書くと型エラーになり、ノードが起動しません。

### 実機用の上書き YAML の例

1280×720 で焦点距離が水平・垂直とも 900 px、実測した `K_calib` が 1500 の場合の**計算例**です。以下の数値は実機の測定結果に置き換えてください。

```yaml
# ~/robot_nav.yaml
nav_controller_node:
  ros__parameters:
    camera_h_fov: 1.2363
    camera_v_fov: 0.7610
    K_calib: 1500.0
    h_thresh: 480.0
    h_hysteresis: 20.0
```

### 実機カメラの校正

`system_state:=idle` で車体を静止させ、トラッカに対象を登録します。各コマンドは別端末で実行します。

```bash
ros2 topic echo /image_raw --once --no-arr
ros2 topic echo /perception/bbox
ros2 topic echo /nav/debug
```

1. **画像サイズ** — 実際の `/image_raw` が幅 1280、高さ 720 か確認します。違う場合は tracker の `video.width`・`video.height` とナビの `image_width`・`image_height` を実画像にそろえます。検出モデルの入力サイズは使いません。
2. **取り付け位置と角度** — `base_link` 原点からレンズ中心までを前・左・上が正の順で測り、`camera_xyz` [m] に指定します。水平前向きを基準に取り付け角を `camera_rpy` [rad] に指定します。光学座標への回転は launch が加えます。フェーズ A はカメラ TF を使わず画像中央を車体正面とみなすため、まず正面の人が `u ≈ 640` になるよう取り付けを合わせます。
3. **画角** — 同じ解像度・ズームでチェッカーボードを正面・斜め・画面端などで撮影し、OpenCV の `calibrateCamera` で焦点距離 `fx, fy` [px] を求めます。`camera_h_fov = 2 atan(640 / fx)`、`camera_v_fov = 2 atan(360 / fy)` をラジアンで設定します。主点は画像中央と仮定しています。
4. **距離係数** — 全身が入る複数の距離（例 3、4、5 m）で正面に立ち、`base_link` から足元までの水平距離 `d` [m] を測ります。`lost: false` のフレームで `h` [px] を数秒ずつ記録し、各距離の `d × hの中央値` を求め、その中央値を `K_calib` にします。例として 3 m で 500 px なら 1500 です。既定の 200 は未校正です。
5. **LiDAR への切り替え** — 点群が安定する距離での BBox 高さを進入値とし、静止時の高さの揺れを見て `h_hysteresis` を決めます。`h_thresh = 進入値 − h_hysteresis` です。例では 500 px 以上でクラスタが安定すると B に入り、460 px 未満またはクラスタ消失で A に戻ります。
6. **検証** — 校正値を保存し、下記のように再起動します。取り付け値も実測値に置き換えます。測定に使わなかった位置で `/nav/debug` の `phase`（0 は A、1 は B）と `p_target` を見ます。正面で y ≈ 0、左で y > 0、右で y < 0 になること、前後に移動して A と B の切り替えで推定距離が急変しないことを確認します。

```bash
ros2 launch oni_nav_controller nav_controller.launch.py system_state:=idle \
  override_params_file:=$HOME/robot_nav.yaml \
  camera_xyz:="0 0 0.64" camera_rpy:="0 0 0"
```

走行時も上書き YAML と取り付け値は同じものを指定し、`system_state:=idle` を外します。引数なしで使う場合は校正値を共通 YAML に、取り付け値を launch の既定値に反映します。

### 実機に合わせて決める値

| パラメータ | 決め方 |
|-----------|--------|
| `cmd_vel_topic` / `odom_topic` | 足回りのコントローラに合わせます。`cmd_vel` は `geometry_msgs/Twist` で、x 前方・y 左・反時計回りを正とします |
| `lidar_topic` / `imu_topic` | livox_ros_driver2 の出力に合わせます。点群は PointCloud2 で出力する設定（`xfer_format: 0` または `2`）にしてください |
| `lidar_self_filter_radius` / `lidar_self_filter_min_z` / `lidar_self_filter_max_z` | `base_frame` 原点を中心とする円柱の自己除外範囲 [m]。共通 YAML は半径 0.35、z は 0.0〜0.55。Gazebo・headless 用 YAML では半径 0.0 で円柱を無効にします |
| `lidar_self_filter_prisms` / `lidar_self_filter_boxes` | `base_frame` 基準の四角柱・直方体の自己除外範囲 [m] |
| `base_frame` / `camera_frame` | TF 上のフレーム名 |
| `image_width` / `image_height` / `camera_h_fov` / `camera_v_fov` | BBox を検出している画像の解像度と画角 [rad] |
| `K_calib` | フェーズ A の距離 = `K_calib / h`（h は BBox の高さ [px]）。理論値は `K_calib = f_y × ターゲットの高さ [m]`、`f_y = (image_height / 2) / tan(camera_v_fov / 2)` です。実測で合わせる場合は、距離 d [m] で測った BBox の高さ h [px] から `K_calib = h × d` とします |
| `h_thresh` / `h_hysteresis` | フェーズ B に切り替えたい距離 d_B から `h_thresh ≈ K_calib / d_B` とします。`h ≥ h_thresh + h_hysteresis` かつ LiDAR クラスタが `lidar_stable_frames` 回続けて得られたらフェーズ B へ、`h < h_thresh − h_hysteresis` またはクラスタが得られなくなったらフェーズ A に戻ります |
| `dbscan_eps` / `dbscan_min_pts` / `leg_cluster_*` | フェーズ B で人（脚）として採用するクラスタの条件 |

- ターゲットが画像の上下にはみ出す距離では BBox の高さが頭打ちになり、距離を実際より遠く見積もります。

### LiDAR 自己除外の調整

座標は `base_frame`（既定は `base_link`）基準のメートルです。円柱、四角柱、直方体のいずれかに入る点を、人物位置推定と障害物回避の両方の入力から除外します。

- `lidar_self_filter_prisms` は四角柱ごとに `[x1, y1, x2, y2, x3, y3, x4, y4, height]` を並べます。底面の4頂点は外周順に並べ、高さは `z=0` からの正の値を指定します。
- `lidar_self_filter_boxes` は直方体ごとに `[x1, y1, z1, x2, y2, z2]` を並べます。軸に平行な直方体の対角にある2点を指定します。
- 複数の形状を指定するときは、同じ配列の末尾に次の形状の座標を並べます。ROS 2 の浮動小数点配列として扱えるよう、整数値も `0.0` のように記述してください。

円柱の設定と四角柱・直方体の記入例は [nav_controller.yaml](oni_nav_controller/config/nav_controller.yaml) にあります。起動中の調整には `ros2 param set` を使えます。

```bash
ros2 param set /nav_controller_node lidar_self_filter_prisms '[-0.30, -0.25, 0.25, -0.25, 0.25, 0.25, -0.30, 0.25, 0.30]'
ros2 param set /nav_controller_node lidar_self_filter_boxes '[-0.15, 0.35, 0.72, -0.07, 0.50, 0.80]'
# 直方体の設定をすべて解除（Humble で空の浮動小数点配列を渡す）
ros2 service call /nav_controller_node/set_parameters rcl_interfaces/srv/SetParameters \
  '{parameters: [{name: lidar_self_filter_boxes, value: {type: 8, double_array_value: []}}]}'
```

LiDAR ドライバーを起動し、ナビゲーションを `IDLE` で起動すると、カメラ・IMU・オドメトリの入力なしで調整できます。実機の launch は既定で `base_link` → `lidar_link` の静的 TF を配信します。点群の `frame_id` が異なる場合は、そのフレームから `base_frame` への TF を用意してください。

```bash
ros2 launch oni_nav_controller nav_controller.launch.py sim:=false system_state:=idle publish_camera_tf:=false
```

RViz では Fixed Frame を `base_frame`（既定は `base_link`）に設定し、`PointCloud2` 表示に `/nav/lidar_obstacles` を追加して Reliability Policy を `Best Effort` にします。トピックには LiDAR の受信ごとに、自己除外後の XYZ 座標が入力と同じタイムスタンプで配信されます。この点群が NMPC の障害物選別に使われます。パラメータの変更は次に受信する点群に反映されます。出力トピック名は起動時に `lidar_obstacles_topic` で指定できます。調整した値は `nav_controller.yaml` に保存します。

除外範囲を重ねるには、同じ RViz に `MarkerArray` 表示を追加し、Topic を `/nav/lidar_self_filter_markers`、Reliability Policy を `Reliable`、Durability Policy を `Transient Local` に設定します。円柱は青、四角柱はオレンジの輪郭、直方体は緑で表示されます。表示は起動時の設定を読み込み、パラメータを変更すると LiDAR の入力を待たずに更新されます。円柱の半径を `0.0` にするか、四角柱・直方体の配列から形状を削除すると、該当の表示も消えます。

### NMPC の上限・重み・障害物

起動時に YAML から反映されるもの:

| パラメータ | 既定 | 意味 |
|-----------|------|------|
| `v_max` | 1.0 | 合成速度 \(\sqrt{v_x^2+v_y^2}\) の上限 [m/s] |
| `omega_max` / `a_max` / `alpha_max` | 2.0 / 2.0 / 4.0 | 角速度・並進加速度（軸ごと）・角加速度の上限 |
| `d_safe` | 0.4 | ロボット中心から障害物点までの安全距離 [m]（機体半径を含む） |
| `obstacle_weight` | 50.0 | 障害物バリアの重み（0 で無効） |
| `heading_weight` | 120.0（共通 YAML） | カメラをターゲット方向へ向けるコストの重み（0 で向き自由） |
| `obstacle_min/max_height` / `obstacle_min/max_range` | 0.05–1.5 / 0.2–3.0 | 障害物として拾う LiDAR 点の帯域 [m] |
| `target_exclude_radius` | 0.5 | ターゲット近傍の点を障害物から除外 [m] |
| `bbox_timeout_ms` / `lidar_timeout_ms` | 500 | BBox / LiDAR がこの時間届かないと停止 / 障害物無効 |

生成コードに固定（YAML を変えても無視され、起動時に WARN）:

| 項目 | 値 |
|------|-----|
| ホライゾン / 刻み | N = 20 / dt = 0.05 s |
| 位置・入力重み | Q = 10、R = 0.1、S = 1.0 |
| 障害物スロット数 | 16（予測軌道に近い点を間引いて選択） |

障害物コストは各ステージの位置の関数です。前回解を 1 ステージずらしてウォームスタートし、QP 失敗時は減速します。

NMPC の障害物はコスト（ソフト制約）なので、壁の近くを全速で通る経路を選ぶことがあります。ターゲットの周り（`target_exclude_radius`）の点は障害物から外します。そのため、NMPC だけでは壁や追跡中の人に当たることを防げません。2026-12-20 の実機試験では、壁と追跡中の人の両方に当たりました。これを止めるのが次の安全装置です。

### 安全装置（速度ガード）

NMPC とモーション制御の後に、指令（`cmd_vel`）を必ず通す制限です。どの状態（追従・探索旋回・減速）でも効きます。
LiDAR の自己除外後の点を **すべて** 使います（追跡中の人の点も含めます）。
削るのは「近い点へ向かう速度」だけです。点に沿って動く速度と、点から離れる速度は残します。

| 働き | 内容 | パラメータ（既定） |
|------|------|-------------------|
| 減速 | 中心から `guard_slow_radius` 以内に物があると、並進を `guard_slow_speed`、旋回を `guard_slow_omega` までに抑える。物が離れても `guard_slow_hold_s` の間は続ける | 0.6 m、0.3 m/s、0.3 rad/s、0.5 s |
| 近づく速度の制限 | `guard_stop_radius` 以内の点へは近づかない（その向きの速度を 0）。その外では、`guard_latency_s` 遅れて `guard_brake_decel` で減速しても `guard_stop_radius` で止まれる速さまでに制限する | 0.6 m、0.15 s、1.5 m/s² |
| ノイズ除け | 10° ごとの方向で、近い順に `guard_min_points − 1` 点を捨てる（機体の近くに 1 点だけ出るノイズで減速しない） | 2 |
| 使う点 | 高さ `guard_min_height`〜`guard_max_height`、中心から `guard_min_range` より外 | 0.05〜1.5 m、0.13 m |

- 距離はすべて、`base_frame` 原点（機体中心）からの水平距離です。機体の外側は中心から約 0.33 m です。
- 削る前の指令を `/nav/cmd_vel_raw`（`cmd_vel_raw_topic`）に出します。bag に記録すると、安全装置がどこで効いたかを後から比べられます。
- 指令を削ると INFO ログ `Velocity guard: obstacle 0.42 m at +75 deg, cmd (…) -> (…)` を出します（1 秒に 1 回まで）。
- 削った指令はモーション制御にも返します。見失ったときの減速は、実際に送った速度から始まります。
- `guard_enabled: false` で無効になります。無効にすると起動時に WARN を出します。
- 値が不正（負の距離、`guard_min_points < 1` など）だと、ノードは起動しません。
- 2026-12-20 の試験の記録（壁 2 回と人 1 回の接触）を再生すると、どの接触でも 1 秒以上前から 0.3 m/s に落としています。再生は開ループなので、安全装置で遅くなった後の動きまでは再現していません。

再生成（CasADi 3.6.6・`t_renderer`・`future_fstrings` が必要）:

```bash
cd ~/oni_ws
source scripts/setup_oni_env.bash
# 初回だけ: deps/acados_venv（--without-pip --system-site-packages）に
# casadi・future-fstrings・editable な acados_template を入れ、
# deps/acados/bin/t_renderer を置く
export ACADOS_SOURCE_DIR=~/oni_ws/src/oni_nav_contoler/deps/acados
cd /tmp
~/oni_ws/src/oni_nav_contoler/deps/acados_venv/bin/python \
  ~/oni_ws/src/oni_nav_contoler/oni_nav_controller/scripts/generate_nmpc_solver.py
cd ~/oni_ws && colcon build --symlink-install --packages-select oni_nav_controller \
  --allow-overriding oni_nav_controller
```

## トピック

| 方向 | パラメータ | 既定のトピック | 型 | QoS |
|------|-----------|---------------|-----|-----|
| 入力 | `bbox_topic` | `/perception/bbox` | `oni_msgs/BBox` | SensorData（BEST_EFFORT） |
| 入力 | `imu_topic` | `/livox/imu` | `sensor_msgs/Imu` | SensorData |
| 入力 | `lidar_topic` | `/livox/lidar` | `sensor_msgs/PointCloud2` | SensorData |
| 入力 | `odom_topic` | `/odom` | `nav_msgs/Odometry` | SensorData |
| 出力（既定） | `system_state_topic` | `/system/state` | `oni_msgs/SystemState` | RELIABLE, depth 10。`use_external_system_state: true` のときは入力 |
| 出力 | `cmd_vel_topic` | `/cmd_vel` | `geometry_msgs/Twist` | RELIABLE, depth 10 |
| 出力 | `cmd_vel_raw_topic` | `/nav/cmd_vel_raw` | `geometry_msgs/Twist` | RELIABLE, depth 10。安全装置で削る前の指令（記録用） |
| 出力 | `target_lost_topic` | `/nav/target_lost` | `std_msgs/Bool` | RELIABLE, depth 10 |
| 出力 | `hand_topic` | `/hand` | `std_msgs/Bool` | RELIABLE, depth 10 |
| 出力 | `debug_topic` | `/nav/debug` | `oni_msgs/NavDebug` | RELIABLE, depth 10 |
| 出力 | `lidar_obstacles_topic` | `/nav/lidar_obstacles` | `sensor_msgs/PointCloud2` | SensorData |
| 出力 | `lidar_self_filter_markers_topic` | `/nav/lidar_self_filter_markers` | `visualization_msgs/MarkerArray` | RELIABLE、TRANSIENT_LOCAL、depth 1 |

- SensorData（BEST_EFFORT）の購読は、RELIABLE と BEST_EFFORT のどちらの publisher からも受信できます。
- RELIABLE で publish している `cmd_vel` は、どちらの QoS の subscriber にも届きます。
- Node 1 は、ターゲットを検出できないときも `lost: true` の BBox を **毎フレーム** publish し続けてください。`bbox_timeout_ms` 以上途切れると検出器故障とみなし、探索旋回も止めます。

## TF

| TF | 用途 | 無い場合 |
|----|------|----------|
| `base_frame` → `camera_frame` | フェーズ B の視錐台の計算 | フェーズ B を使わない（`Camera TF lookup failed` の WARN） |
| `base_frame` → 点群の `frame_id`（本機は `lidar_link`） | 点群を `base_link` に変換 | 点群を使わない。フェーズ B も障害物も無効（`LiDAR TF lookup failed` の WARN） |

実機では `nav_controller.launch.py` が次の static TF を出します（`use_sim_time:=true` のシミュでは出しません。Gazebo の URDF と衝突しないため）。

```
base_link → camera_link → camera_optical_frame
base_link → lidar_link
```

- `camera_optical_frame` は `oni_person_tracker` の `image.frame_id` および本ノードの `camera_frame` 既定と一致します。
- `camera_link` → `camera_optical_frame` は REP-103 の光学回転（roll/yaw = −π/2）です。`camera_link` 自体は水平のままです。
- `base_link` → `camera_link` の既定は並進 `(0, 0, 0.64)`・回転なしです。取付が分かったら `camera_xyz` / `camera_rpy` で合わせてください。

`base_link` → `lidar_link` は並進 (0.3, 0, 0.2) m、回転なしです。MID-360 の点群の `frame_id` を `lidar_link` に合わせてください。IMU は TF で変換せず、そのまま `base_link` の値として扱います。

## 動作確認とトラブルシュート

```bash
ros2 topic echo /nav/debug        # phase（0 = A, 1 = B）、nav_status、p_target（base_link [m]）、x_est
ros2 topic hz /cmd_vel            # 20 Hz
ros2 topic echo /nav/target_lost
ros2 param get /nav_controller_node omega_max
```

| 症状 | 確認すること |
|------|-------------|
| ロボットが動かない | `/system/state` が `CHASE` か。`auto` では BBox が `lost: false` かつ `h > 0` になるまで `IDLE`。オドメトリが届いているか。起動ログが `NMPC enabled` か。`cmd_vel` のトピック名が足回りと一致しているか |
| 起動直後に `error while loading shared libraries` で落ちる | `install/setup.bash` を source したか。`deps/acados_install` が存在するか（別の場所なら `ACADOS_INSTALL_DIR` を設定） |
| ターゲットと左右逆に動く | カメラ画像が左右反転していないか。`p_target` の y が、ターゲットが左にいるとき正になっているか |
| 距離がずれる | `K_calib` の校正（[実機に合わせて決める値](#実機に合わせて決める値)） |
| フェーズ B に入らない | カメラの TF（WARN）、`h_thresh`、`leg_cluster_*` |
| 起動時に `InvalidParameterTypeException` が出る | double のパラメータを整数で書いていないか |

## 既知の制限

- LiDAR の TF は点群のタイムスタンプで検索し、最大 0.1 s 待ちます。
- 実機での NMPC の重みと EKF ノイズは未調整です。
- 安全装置は、`guard_stop_radius`（0.6 m）以内に両側から物がある所では前に進めません。幅が約 1.2 m より狭い通路やドアは通れません。
- 安全装置は LiDAR が見える物にしか効きません。LiDAR が `lidar_timeout_ms` 以上途切れたときと、TF が取れないときは、点が 0 として扱われ、制限がかかりません。
- MID-360（高さ 0.2 m、下向きは 7° まで）は機体のすぐ近くの低い所を見られません。機体の近くにある高さ約 0.15 m より低い物には効きません。

## パッケージ構成

```
oni_nav_contoler/
├── exec.bash                        # 起動スクリプト（実機 / モック）
├── oni_nav.repos                    # vcs import 用（oni_msgs）
├── doc/
│   ├── specification.md             # 仕様書
│   ├── requirement.txt              # 要件定義（原文）
│   └── plan.md                      # 開発計画
├── deps/                            # Acados（.gitignore 対象）
└── oni_nav_controller/
    ├── config/nav_controller.yaml   # 共通パラメータ（シミュで調整済み）
    ├── launch/
    │   ├── nav_controller.launch.py # 実機用。シミュもこれを include する
    │   └── mock_nav_test.launch.py  # モックセンサ付き
    ├── env-hooks/                   # Acados のライブラリパスを setup.bash に登録
    ├── scripts/
    │   ├── generate_nmpc_solver.py  # NMPC のコード生成
    │   └── mock_nav_inputs.py       # モック入力
    ├── c_generated_code/            # Acados の生成コード
    ├── include/ src/ test/
    └── CMakeLists.txt
```

## ドキュメント

| ファイル | 内容 |
|----------|------|
| [doc/specification.md](doc/specification.md) | システム仕様書（インターフェース・アルゴリズム・実装） |
| [doc/requirement.txt](doc/requirement.txt) | 要件定義書 |
| [doc/plan.md](doc/plan.md) | 開発フェーズの計画 |

## ライセンス

MIT License（[LICENSE](LICENSE)）
