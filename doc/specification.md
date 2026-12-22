# oni_nav_controller 仕様書

| 項目 | 内容 |
|------|------|
| ドキュメント版 | 1.5 |
| 対象ノード | Node 2: Navigation & Control Node |
| ROS ディストリビューション | Humble |
| 制御周期 | 20 Hz（50 ms） |
| ロボット | 3 輪オムニ |

本書は [requirement.txt](requirement.txt) の要件をベースに、現行実装（`oni_nav_controller`）の仕様を記述する。

---

## 1. システム概要

### 1.1 目的

鬼ごっこ鬼役ロボットに対し、以下を一つのノードで提供する。

1. 自己位置・速度の推定（オムニホイールのスリップ補償）
2. 追従対象（人間）のロボット座標系における相対目的地座標の算出
3. NMPC によるリアルタイム速度指令（`cmd_vel`）の生成

### 1.2 システムコンテキスト

```
 Node 1 (Perception)  ── BBox ──────────────┐
 Mid360               ── IMU, PointCloud2 ──┼──► Node 2 (oni_nav_controller) ──► cmd_vel
 Node 3 (Odometry)    ── Odometry ──────────┘         │
                                                      ├──► /system/state
                                                      ├──► /nav/target_lost
                                                      ├──► /hand
                                                      └──► /nav/debug
```

`/system/state` は Node 2 が publish する（3.3）。シミュレータとモックは `use_external_system_state: true` で、従来どおり外部 publisher を購読する。

### 1.3 内部モジュール構成

| モジュール | クラス | 役割 |
|-----------|--------|------|
| 統合ノード | `NavControllerNode` | 入出力・20 Hz 制御ループ |
| 状態推定器 | `StateEstimator` | EKF（IMU + オドメトリ） |
| ターゲット座標特定 | `TargetLocalizer` | フェーズ A/B、視錐台、DBSCAN |
| フェーズ遷移 | `PhaseFsm` | A↔B ヒステリシス |
| フェイルセーフ | `Failsafe` | ロスト検出、デッドレコニング |
| 障害物モデル | `ObstacleModel` | LiDAR 点群から最近傍距離 |
| NMPC ソルバー | `NmpcSolver` | Acados C API ラッパー |
| モーション制御 | `MotionController` | 減速・再探索・システム状態に応じた速度整形 |
| 安全装置（速度ガード） | `VelocityGuard` | 最終指令の制限。近くの LiDAR 点へ向かう速度を削り、近くに物があれば減速（7.5） |
| システム状態 | `SystemStateMachine` | `/system/state` の決定と publish |

---

## 2. 外部インターフェース

### 2.1 入力トピック

| トピック（デフォルト） | メッセージ型 | 送信元 | 内容 |
|------------------------|--------------|--------|------|
| `/perception/bbox` | `oni_msgs/BBox` | Node 1 | ターゲット BBox |
| `/livox/imu` | `sensor_msgs/Imu` | Mid360 | 加速度・角速度 |
| `/livox/lidar` | `sensor_msgs/PointCloud2` | Mid360 | LiDAR 点群 |
| `/odom` | `nav_msgs/Odometry` | Node 3 | 位置・速度 |
| `/system/state` | `oni_msgs/SystemState` | 本ノード（`use_external_system_state: true` のときのみ外部） | FSM 状態 |

#### `oni_msgs/BBox`

| フィールド | 型 | 説明 |
|-----------|-----|------|
| `stamp` | `builtin_interfaces/Time` | タイムスタンプ |
| `u` | `float64` | BBox 水平中心 [px] |
| `h` | `float64` | BBox 高さ [px] |
| `area_ratio` | `float64` | 画面占有率 (0.0–1.0) |
| `lost` | `bool` | ターゲットロストフラグ |

#### `oni_msgs/SystemState`

| 定数 | 値 | 説明 |
|------|-----|------|
| `IDLE` | 0 | 待機 |
| `CHASE` | 1 | 追従 |
| `LOST` | 2 | ロスト（再探索） |
| `STOP` | 3 | 停止 |

### 2.2 出力トピック

| トピック（デフォルト） | メッセージ型 | 説明 |
|------------------------|--------------|------|
| `/cmd_vel` | `geometry_msgs/Twist` | `linear.x`, `linear.y`, `angular.z`。安全装置（7.5）を通した後の値 |
| `/nav/cmd_vel_raw` | `geometry_msgs/Twist` | 安全装置で削る前の指令（記録・比較用）。毎周期 `/cmd_vel` と同時に出す |
| `/nav/target_lost` | `std_msgs/Bool` | `true`: ターゲット完全ロスト通知 |
| `/hand` | `std_msgs/Bool` | 接近時の短い True パルス（後述） |
| `/nav/debug` | `oni_msgs/NavDebug` | デバッグ・可視化用 |
| `/nav/lidar_obstacles` | `sensor_msgs/PointCloud2` | LiDAR 受信時に配信する自己除外後の XYZ 点群（`base_frame`、入力と同じタイムスタンプ） |
| `/nav/lidar_self_filter_markers` | `visualization_msgs/MarkerArray` | `base_frame` 基準の自己除外範囲。起動時と自己除外パラメータ変更時に配信 |

#### `oni_msgs/NavDebug`

| フィールド | 説明 |
|-----------|------|
| `phase` | `PHASE_A` (0) / `PHASE_B` (1) |
| `nav_status` | `NAV_IDLE` / `NAV_CHASE` / `NAV_DECEL` / `NAV_REACQUIRE` / `NAV_STOPPED` |
| `p_target[2]` | 目的地座標 [x, y]（base_link） |
| `x_est[6]` | EKF 状態 [x, y, θ, vx, vy, ω] |
| `cost` | NMPC 最終コスト |

### 2.3 TF

| フレーム（デフォルト） | 用途 |
|------------------------|------|
| `base_link` | ロボット基準。点群・制御の基準座標系 |
| `camera_optical_frame` | BBox 視錐台投影 |
| LiDAR フレーム（点群 `header.frame_id`） | `base_link` へ変換して使用 |

パラメータ `base_frame`, `camera_frame` で変更可能。

---

## 3. 制御ループ

### 3.1 周期

- タイマー周期: `control_rate_hz`（デフォルト 20 Hz）
- LiDAR の受信処理で TF 変換と自己除外を行って点群をパブリッシュする。制御ループはタイムアウト内の最新の処理済み点群を使う。
- 各周期で以下を順に実行:
  1. EKF `predict`（IMU）/ `update`（オドメトリ）
  2. ターゲット座標更新（BBox + LiDAR + TF）
  3. フェイルセーフ判定・`/nav/target_lost` 更新
  4. NMPC 求解（`CHASE` かつターゲット有効時）
  5. `MotionController` による速度整形
  6. `VelocityGuard` による制限（7.5）。指令を削ったら、その値を `MotionController` の直前指令に戻す
  7. `/nav/cmd_vel_raw`（削る前）、`/cmd_vel`（削った後）、`/nav/debug` パブリッシュ

### 3.2 システム状態と出力の対応

| `SystemState` | 挙動 |
|---------------|------|
| `IDLE` | 速度ゼロ（起動直後の既定） |
| `CHASE` | NMPC 出力を使用（ターゲット有効時）。ターゲット完全ロスト中（7.1）は `LOST` と同じ再探索旋回に切り替え、再捕捉で追従に戻る |
| `LOST` | 並進を `decel_rate` で減速停止し、最後に見えた側へその場で 60° 旋回して 1.5 秒停止する動作を繰り返す |
| `STOP` | 段階的減速して停止 |

ターゲット完全ロスト中は NMPC を停止し、`nav_status` は `REACQUIRE` となる。`system_state_mode` で `CHASE` を固定しているとき、および外部 publisher が `CHASE` のままのときは、状態遷移を待たずに旋回探索を始める。`auto` では同じタイミングで `/system/state` も `LOST` になる。

### 3.3 システム状態の決定

パラメータ `system_state_mode`（既定 `auto`）のとき、制御周期ごとに `SystemStateMachine` が状態を決め、`system_state_topic`（既定 `/system/state`）へ publish する。購読はしない。

| 現在 | 遷移条件 | 次 |
|------|----------|----|
| `IDLE` | 新鮮な BBox が `lost == false` かつ `h > 0` | `CHASE` |
| `CHASE` | BBox が `bbox_timeout_ms` 以上途切れる | `STOP` |
| `CHASE` | 新鮮な BBox の `h <= 0` | `IDLE` |
| `CHASE` | `lost` が `target_lost_timeout_ms` 以上継続 | `LOST` |
| `CHASE` | 上記以外（見失い直後の 300 ms を含む） | `CHASE` |
| `LOST` | 再び `lost == false` かつ `h > 0` | `CHASE` |
| `LOST` | 新鮮な BBox の `h <= 0` | `IDLE` |
| `LOST` | BBox が途切れる | `STOP` |
| `STOP` | 追跡 BBox が戻る | `CHASE` |
| `STOP` | `h <= 0` の BBox が戻る | `IDLE` |
| `STOP` | 見失い中の BBox（`h > 0`）が戻る | `LOST` |

`oni_person_tracker` は追跡前と登録中に `lost: true` かつ `h == 0` を出す。この間は `IDLE` で速度 0 のままになる。追跡中に見失うと直前の BBox 高さを残すので、タイムアウト後に `LOST` の探索旋回へ入る。

`system_state_mode` が `idle` / `chase` / `lost` / `stop` のときはその値を固定して publish する。`use_external_system_state: true` のときは publish せず、外部の `/system/state` を購読する（Gazebo の `system_state_pub` と `mock_nav_inputs.py`）。

---

## 4. 状態推定器（EKF）

### 4.1 状態ベクトル

\[
\mathbf{x}_t = [x,\ y,\ \theta,\ v_x,\ v_y,\ \omega]^T
\]

- \((x, y, \theta)\): ワールド（オドメトリ）座標系の位置・姿勢
- \((v_x, v_y, \omega)\): ロボット座標系の並進・角速度

### 4.2 入出力

| 処理 | 入力 | 内容 |
|------|------|------|
| `predict(dt, imu)` | IMU | 加速度 \((a_x, a_y)\)、角速度 \(\omega\) |
| `update_odom(vel, x, y, yaw)` | オドメトリ | 速度観測、位置・姿勢の補正 |

### 4.3 パラメータ

`ekf_process_noise_*`, `ekf_meas_noise_*`（`nav_controller.yaml` 参照）

---

## 5. ターゲット座標特定

### 5.1 フェーズ A（遠中距離）

**条件**: BBox 高さ \(h < h_{thresh}\)（ヒステリシス付き）

**算出**:

1. 方位角: \(\phi = \mathrm{atan2}(c_x - u,\ f_x)\)（`base_link` の左を正。画像の \(u\) は右向きに増える）
2. 擬似距離: \(d_{pseudo} = K_{calib} / h\)
3. 目的地: \(\mathbf{p}_{target} = [d_{pseudo}\cos\phi,\ d_{pseudo}\sin\phi]^T\)

### 5.2 フェーズ B（近距離）

**条件**: \(h \ge h_{thresh} + h_{hysteresis}\) かつ視錐台内 LiDAR が `lidar_stable_frames` 以上連続検出

**算出**:

1. BBox から視錐台を構成し、LiDAR 点群をフィルタ
2. DBSCAN でクラスタリング
3. 脚部サイズ条件を満たす最近クラスタの重心を候補とする
4. 候補の方位 \(\mathrm{atan2}(y,x)\) が BBox 方位から `phase_b_max_bearing_error`（既定 30°）以内なら採用。そうでなければフェーズ A にフォールバック（誤クラスタ／遅れた重心の対策）

### 5.3 ヒステリシス

| 遷移 | 条件 |
|------|------|
| A → B | \(h \ge h_{thresh} + h_{hysteresis}\) かつ LiDAR 安定（方位一致のクラスタ） |
| B → A | \(h < h_{thresh} - h_{hysteresis}\) または LiDAR 無効 |

### 5.4 LiDAR オクルージョン時

近距離フェーズでクラスタ消失時:

- `use_dead_reckon_on_occlusion: true` → 直前速度でデッドレコニング
- `false` → フェーズ A（BBox のみ）へフォールバック

クラスタはあるが BBox 方位と不一致のときはデッドレコニングせず、常にフェーズ A を使う。

---

## 6. NMPC（Acados）

### 6.1 モデル

**状態**（6 次元）: \([x, y, \theta, v_x, v_y, \omega]^T\)

**制御**（3 次元）: \([a_x, a_y, \alpha]^T\)

\(\mathbf{p}_{target}\) と障害物点は `base_link` 座標なので、NMPC も `base_link` 上で解く。初期状態は位置・姿勢を 0 とし、速度 \([v_x, v_y, \omega]\) だけ EKF の推定値を使う。

\[
\dot{\mathbf{x}} = \begin{bmatrix}
v_x\cos\theta - v_y\sin\theta \\
v_x\sin\theta + v_y\cos\theta \\
\omega \\
a_x \\
a_y \\
\alpha
\end{bmatrix}
\]

### 6.2 コスト関数（ステージ）

\[
J = \sum_{k} \Bigl(
  Q\|\mathbf{p}_k - \mathbf{p}_{target}\|^2
  + R\|\mathbf{u}_k\|^2
  + S\|\Delta\mathbf{u}_k\|^2
  + I_{obs}(\mathbf{p}_k)
  + I_{heading}(\mathbf{x}_k)
\Bigr)
\]

- \(I_{obs}\): 最大 16 個の障害物点について \(w_{obs}\max(0, d_{safe}-d)^2/(d^2+0.01)\)。\(d\) はステージ位置からの平面距離。未使用スロットは遠方に固定
- \(I_{heading}\): \(w_{heading}(1-\cos\phi)\,d^2/(d^2+\varepsilon_{fade})\)。\(\phi\) は機体前方とターゲット方向のなす角。近距離ではフェードアウト
- 外部パラメータ（ステージ毎）: \([p_{tx}, p_{ty}, u_{prev}(3), d_{safe}, w_{obs}, w_{heading}, o_0\ldots o_{15}]\)（計 40）
- Q / R / S とスロット数は生成時に固定。\(d_{safe}\)、\(w_{obs}\)、\(w_{heading}\)、速度・加速度上限は起動時に YAML から設定

### 6.3 制約

| 変数 | 制約 |
|------|------|
| \(\sqrt{v_x^2+v_y^2}\) | \(\le v_{max}\)（非線形制約。RTI の線形化のあと指令側でもクリップ） |
| \(\omega\) | \(\pm \omega_{max}\) |
| \(a_x, a_y\) | \(\pm a_{max}\) |
| \(\alpha\) | \(\pm \alpha_{max}\) |

Hessian は EXACT。障害物コストが非凸なので正則化は MIRROR。前回解を 1 ステージずらしてウォームスタートする。

### 6.4 ソルバー設定

| 項目 | 値 |
|------|-----|
| ソルバー | Acados SQP-RTI |
| ホライゾン N | 20 |
| \(\Delta t\) | 0.05 s |
| 生成コード | `oni_nav_controller/c_generated_code/` |

### 6.5 出力

予測軌道のステージ 1 の速度 \([v_x, v_y, \omega]\) を `cmd_vel` 候補として使用。

---

## 7. フェイルセーフ

### 7.1 ターゲット完全ロスト

**条件**: BBox が `lost == true`（または `h <= 0`）の状態が `target_lost_timeout_ms`（300 ms）以上継続

直前 BBox の視錐台内に LiDAR 点群があるかどうかは条件に含めない。壁や遮蔽物が視錐台に入り続けるとロストが成立せず、再探索に入れなかったため。

**動作**:

- NMPC を停止し、並進を `decel_rate` で減速停止する。最後の有効な BBox が画面右なら右、左なら左に `omega_max` を指令する。画面中央や有効な BBox の履歴がない場合は左とする。オドメトリのヨー角で 60° に達したら、`reacquire_pause_duration_s`（既定 1.5 秒）の間は並進と旋回の指令をゼロにする。再捕捉まで同じ方向で繰り返す。
- オドメトリが未受信、無効、または 500 ms を超えて途切れた間は、速度ガード適用後の角速度指令から旋回角を推定する。
- `/nav/target_lost` に `true` を publish
- 再捕捉時に `false` を publish

BBox が `lost: true` になってからロストと判定されるまでの間、および NMPC が指令を出せない周期は、`MotionController` が `decel_rate` で減速する（急停止しない）。

### 7.2 検出器停止（BBox 無通信）

**条件**: `bbox_timeout_ms`（既定 500 ms）以上、BBox トピックにメッセージが届かない。

Node 1 は毎フレーム publish する前提（見えないときは `lost: true`）。無通信は検出器故障とみなし、`emergency_stop` として並進・旋回とも減速停止する。`LOST` の探索旋回より優先する。

LiDAR が `lidar_timeout_ms` 以上途切れた場合は障害物回避とフェーズ B を無効化し、BBox が生きていれば追従は続ける。

### 7.3 接近ハンド信号

**条件**: `CHASE` 中かつターゲット有効で、距離 \(\sqrt{x^2+y^2}\) が初めて `hand_distance_m`（1.0 m）以下になったとき（立ち上がり）

**動作**:

- `hand_topic`（既定 `/hand`）に `true` を publish
- `hand_pulse_ms`（500 ms）後に `false` を publish
- 距離が `1.1 × hand_distance_m` を超える（またはターゲット無効）まで再アームしない

### 7.4 起動時

初回 BBox 受信前はターゲット処理を行わず、誤ロスト通知を出さない。起動時に `/hand=false` を一度 publish する。

### 7.5 安全装置（速度ガード）

**目的**: NMPC の障害物はソフト制約で、ターゲット周り（`target_exclude_radius`）の点を外し、ターゲット推定が誤ることもある。そのため NMPC だけでは接触を防げない（2026-12-20 の実機試験で、1.0 m/s のまま壁に 2 回、追跡中の人に 1 回当たった）。`MotionController` の出力を、すべての状態で最後に制限する。

**入力**: タイムアウト内の自己除外後の LiDAR 点（`base_frame`）。ターゲットの点も含む。高さ `guard_min_height`〜`guard_max_height`、水平距離 `guard_min_range`〜2.0 m の点を使う。

**ノイズ除け**: 点を機体の周りの 10° ごとの方向に分け、各方向で近い順に `guard_min_points − 1` 点を捨てる。残りの点をすべて障害物とする。

**減速**: 一番近い障害物が `guard_slow_radius` より近いと、並進の合成速度を `guard_slow_speed`、角速度を `guard_slow_omega` までに抑える。最後にそうなってから `guard_slow_hold_s` の間は続ける。

**近づく速度の制限**: 距離 \(d\)、方向 \(\mathbf{n}\)（単位ベクトル）の障害物ごとに

\[
\mathbf{n}\cdot\mathbf{v} \le v_\text{allow}(d),\quad
v_\text{allow}(d) = a\left(-t + \sqrt{t^2 + 2\max(0,\ d - d_\text{stop})/a}\right)
\]

とする（\(a\) = `guard_brake_decel`、\(t\) = `guard_latency_s`、\(d_\text{stop}\) = `guard_stop_radius`）。\(v_\text{allow}\) は、\(t\) 遅れて \(a\) で減速しても \(d_\text{stop}\) で止まれる速さで、\(d \le d_\text{stop}\) では 0。

超えた分を、超過の一番大きい障害物の方向から順に引く（最大 10 回）。引くたびに速さは小さくなるので、減速の上限は保たれる。それでも 1 mm/s より大きい超過が残るとき（両側に障害物がある狭い所）は、並進を 0 にする。旋回は減速の上限だけで制限する。

**出力**: 削る前の指令を `/nav/cmd_vel_raw` に、削った後を `/cmd_vel` に出す。削ったときは、その値を `MotionController` の直前指令にする（見失ったときの減速は実際に送った速度から始まる）。削った周期は INFO ログ（1 秒に 1 回まで）に、一番近い障害物の距離・方位と、削る前後の指令を出す。

**制限**: 両側の `guard_stop_radius` 以内に障害物がある所（幅約 1.2 m 未満）は前に進めない。LiDAR が途切れたときや TF が取れないときは点が 0 になり、減速の保持（`guard_slow_hold_s`）以外は効かない。

---

## 8. パラメータ一覧

設定ファイル: 共通の `oni_nav_controller/config/nav_controller.yaml` に、launch 引数 `override_params_file` で指定した環境ごとの YAML を重ねる（後のものが優先。README の「パラメータ構成」を参照）。

| カテゴリ | パラメータ | デフォルト | 説明 |
|----------|-----------|-----------|------|
| 制御 | `control_rate_hz` | 20.0 | 制御ループ [Hz] |
| 状態 | `system_state_mode` | `auto` | `auto` または `idle` / `chase` / `lost` / `stop`（3.3） |
| 状態 | `use_external_system_state` | false | true のとき `/system/state` を購読し、publish しない |
| ターゲット | `h_thresh` | 120.0 | 近距離閾値 [px] |
| ターゲット | `h_hysteresis` | 15.0 | ヒステリシス [px] |
| ターゲット | `K_calib` | 200.0 | 距離推定 \(K/h\)。\(K = f_y \times\) ターゲット高さ。実機で要校正 |
| NMPC | `horizon_N` | 20（生成固定） | 予測ホライゾン。YAML と不一致なら WARN |
| NMPC | `dt` | 0.05（生成固定） | 離散化時間 [s] |
| NMPC | `v_max` | 1.0 | 合成速度上限 [m/s]（起動時に反映） |
| NMPC・再探索 | `omega_max` | 2.0 | 角速度上限と再探索時の旋回速度 [rad/s] |
| NMPC | `a_max` / `alpha_max` | 2.0 / 4.0 | 並進加速度・角加速度上限（起動時に反映） |
| NMPC | `d_safe` | 0.4 | 障害物安全距離 [m] |
| NMPC | `obstacle_weight` | 50.0 | 障害物バリア重み（0 で無効） |
| NMPC | `heading_weight` | 120.0（共通 YAML） | 向き合わせコストの重み |
| ターゲット | `phase_b_max_bearing_error` | 0.524 | Phase B と BBox の最大方位差 [rad] |
| フェイルセーフ | `target_lost_timeout_ms` | 300.0 | ロスト判定 [ms] |
| フェイルセーフ | `bbox_timeout_ms` | 500.0 | BBox 無通信で緊急停止 [ms] |
| フェイルセーフ | `lidar_timeout_ms` | 500.0 | LiDAR 無通信で障害物/フェーズ B 無効 [ms] |
| フェイルセーフ | `reacquire_pause_duration_s` | 1.5 | 旋回間の停止時間 [s] |
| フェイルセーフ | `decel_rate` | 2.0 | 減速度 [m/s²] |
| 安全装置 | `guard_enabled` | true | false で無効（起動時に WARN） |
| 安全装置 | `guard_slow_radius` / `guard_slow_speed` / `guard_slow_omega` | 0.6 / 0.3 / 0.3 | この距離 [m] 以内に障害物があると、並進 [m/s]・角速度 [rad/s] をこの値までに抑える |
| 安全装置 | `guard_slow_hold_s` | 0.5 | 減速を続ける時間 [s] |
| 安全装置 | `guard_stop_radius` | 0.6 | この距離 [m] 以内の障害物へ向かう速度を 0 にする |
| 安全装置 | `guard_brake_decel` / `guard_latency_s` | 1.5 / 0.15 | 近づく速度の上限の計算に使う減速度 [m/s²] と遅れ [s] |
| 安全装置 | `guard_min_points` | 2 | 10° ごとの方向で、近い順に（この値 − 1）点をノイズとして捨てる |
| 安全装置 | `guard_min_height` / `guard_max_height` / `guard_min_range` | 0.05 / 1.5 / 0.13 | 使う点の高さと、最小の水平距離 [m] |
| トピック | `cmd_vel_raw_topic` | `/nav/cmd_vel_raw` | 安全装置で削る前の指令。`cmd_vel_topic` と同じ名前にはできない |
| ハンド | `hand_distance_m` | 1.0 | `/hand` パルス開始距離 [m] |
| ハンド | `hand_pulse_ms` | 500.0 | `/hand=true` の持続時間 [ms] |

トピック名はすべて YAML で変更可能。

生成固定は `horizon_N`、`dt`、Q / R / S、障害物スロット数。それ以外の NMPC 上限と重みは起動時に反映される。

---

## 9. ビルド・依存関係

### 9.1 ROS パッケージ

| パッケージ | リポジトリ | 説明 |
|-----------|-----------|------|
| `oni_msgs` | [oni_msgs](https://github.com/kei487/oni_msgs)（別リポジトリ） | カスタムメッセージ |
| `oni_nav_controller` | 本リポジトリ | メインノード・ライブラリ |

ワークスペース取得:

```bash
cd oni_nav_contoler
vcs import < oni_nav.repos
```

### 9.2 外部ライブラリ

- Eigen3
- Acados（`deps/acados_install`）
- tf2_ros

### 9.3 Acados セットアップ

```bash
mkdir -p deps && cd deps
git clone --depth 1 --branch v0.3.6 https://github.com/acados/acados.git
cd acados && git submodule update --init --recursive
mkdir -p build && cd build
cmake -DACADOS_INSTALL_DIR="$(realpath ../..)/acados_install" -DACADOS_WITH_QPOASES=ON -DCMAKE_BUILD_TYPE=Release ..
make -j$(nproc) install
```

`install/setup.bash` を source すると、環境フック（`env-hooks/oni_nav_controller_acados.sh.in`）が Acados のライブラリディレクトリを `LD_LIBRARY_PATH` に追加する。`libacados.so` は依存ライブラリ（hpipm, blasfeo, qpOASES_e）への RPATH を持たないため必要。

NMPC コード再生成（リポジトリルートで実行。出力先は常に `oni_nav_controller/c_generated_code/`）:

```bash
pip3 install -e deps/acados/interfaces/acados_template
export ACADOS_SOURCE_DIR=$PWD/deps/acados
export LD_LIBRARY_PATH=$PWD/deps/acados_install/lib:$LD_LIBRARY_PATH
python3 oni_nav_controller/scripts/generate_nmpc_solver.py
colcon build --packages-select oni_nav_controller
```

---

## 10. 起動・テスト

### 10.1 起動

```bash
./exec.bash                                         # 本番（auto: 本ノードが /system/state を出す）
./exec.bash override_params_file:=<robot>.yaml      # 実機固有の値を重ねる
./exec.bash system_state:=idle                      # 状態を IDLE に固定（推定確認）
./exec.bash system_state:=chase                     # 状態を CHASE に固定（ロボットが動く）
./exec.bash mock chase                              # モック付き（実機では使わない）
```

`exec.bash` は `oni_nav_controller/launch/nav_controller.launch.py` を起動する。シミュレータ（`omni_sim_nav_test`）も同じ launch を `override_params_file` と `use_sim_time:=true` で起動する。

### 10.2 単体テスト

| テスト | 内容 |
|--------|------|
| `test_state_estimator` | EKF |
| `test_phase_fsm` | フェーズ遷移 |
| `test_target_localizer` | 座標算出・ロスト |
| `test_obstacle_model` | 障害物距離 |
| `test_motion_controller` | 減速・状態連携 |
| `test_system_state_machine` | `/system/state` の自動遷移 |
| `test_nmpc_solver` | NMPC 求解 |

### 10.3 動作確認コマンド

```bash
ros2 topic echo /nav/debug --once
ros2 topic hz /cmd_vel
ros2 topic echo /nav/target_lost
```

---

## 11. ファイル構成（実装）

```
oni_nav_contoler/             # ワークスペースルート
├── exec.bash
├── oni_nav.repos
├── doc/
│   ├── specification.md    # 本書
│   ├── requirement.txt
│   └── plan.md
├── oni_msgs/               # 別リポジトリ（vcs import）
│   └── msg/                  # BBox, SystemState, NavDebug
└── oni_nav_controller/
    ├── include/oni_nav_controller/
    │   ├── nav_controller_node.hpp
    │   ├── state_estimator.hpp
    │   ├── target_localizer.hpp
    │   ├── phase_fsm.hpp
    │   ├── failsafe.hpp
    │   ├── obstacle_model.hpp
    │   ├── nmpc_solver.hpp
    │   ├── motion_controller.hpp
    │   ├── system_state_machine.hpp
    │   ├── velocity_guard.hpp
    │   └── types.hpp
    ├── src/
    ├── c_generated_code/       # Acados 生成物
    ├── config/                 # 共通パラメータ nav_controller.yaml
    ├── env-hooks/              # Acados の LD_LIBRARY_PATH を setup.bash に登録
    ├── launch/                 # nav_controller.launch.py（実機・シミュ共通）, mock_nav_test.launch.py
    ├── scripts/
    └── test/
```

---

## 12. 既知の制限・今後の改善（Phase 5）

- 実機での NMPC 重み・EKF ノイズのチューニングが未完了
- 20 Hz 下での求解時間プロファイリングは環境依存
- カメラ向きは `heading_weight` による機体方位コストで実現（画像空間コストは未実装）
- `deps/` はリポジトリ外管理（`.gitignore`）。クローン後は Acados のビルドが必要
- IMU は TF 変換せず `base_link` の値として扱う
- 安全装置（7.5）は幅約 1.2 m 未満の通路を通さない。LiDAR が見えない所（機体のすぐ近くの高さ約 0.15 m 未満）や、LiDAR が途切れたときには効かない
- NMPC はターゲットの位置そのものへ向かう（手前で止まる距離がない）。人に近づきすぎないのは安全装置による

---

## 改訂履歴

| 版 | 日付 | 内容 |
|----|------|------|
| 1.0 | 2026-07-03 | 初版（Phase 0–4 実装反映） |
| 1.1 | 2026-12-15 | シミュ検証の反映: NMPC を `base_link` 上で解く（6.1）、フェーズ A 方位角の符号を修正（5.1）、ロスト判定と再探索を実装に合わせて更新（3.2 / 7.1）、パラメータの重ね合わせと生成値の注記（8 / 9.3 / 10.1）、既知の制限を追記（12） |
| 1.2 | 2026-12-15 | 障害物コストをステージ状態の関数に（16 点）、実行時の速度・重み設定、向き合わせ、合成速度制約、BBox/LiDAR 鮮度、CHASE 減速（6 / 7 / 8 / 12） |
| 1.3 | 2026-12-15 | Phase B の BBox 方位整合チェック（5.2）、接近時 `/hand` パルス（7.3） |
| 1.4 | 2026-12-15 | `/system/state` を本ノードが publish する（3.3）。外部 publisher は `use_external_system_state` |
| 1.5 | 2026-12-20 | 安全装置（速度ガード）を追加（1.3 / 2.2 / 3.1 / 7.5 / 8 / 11 / 12）。実機試験で NMPC のまま壁と追跡中の人に当たったため。削る前の指令を `/nav/cmd_vel_raw` に出す |
