# TurtleBot3 Burger for OpenJUIZ

TurtleBot3 Burger の速度指令、停止、車輪エンコーダー、LDS-01 LiDAR、OpenCR の IMU を扱う OpenJUIZ の Python コンポーネントです。実機との通信には [TurtleBot3-NoROS-Library][noros] を使います。ROS 2 は不要です。

## 実機での準備と起動

TurtleBot3 Burger の Raspberry Pi 上で Python 3.10 以降を使用します。

1. OpenCR 1.0 に下記リビジョンの `openCR_code/python_Serial.ino` を書き込みます。書き込み方法は [NoROS ライブラリのセットアップ手順][setup] を参照してください。
2. OpenCR を Raspberry Pi に USB 接続し、`/dev/ttyACM0` への読み書き権限を確認します。必要に応じて `sudo usermod -aG dialout "$USER"` を実行し、ログインし直します。NoROS ライブラリは `/dev/ttyACM0` を 115200 baud で開きます。シリアルモニターなど、同じポートを使うプログラムは終了してください。
3. このリポジトリのルートで仮想環境を作り、NoROS ライブラリを取得します。

   ```sh
   python3 -m venv .venv
   . .venv/bin/activate
   python -m pip install -r requirements.txt

   git clone https://github.com/jpperezm/TurtleBot3-NoROS-Library.git ../TurtleBot3-NoROS-Library
   git -C ../TurtleBot3-NoROS-Library checkout --detach b6c89774fa05ffcc89c67599f64123f8578ef926
   ```

手動で起動する場合は、同じターミナルで次を実行します。

```sh
export PYTHONPATH="$(realpath ../TurtleBot3-NoROS-Library/turtlebot_python_wrapper/src/lib)${PYTHONPATH:+:$PYTHONPATH}"
juiz -f turtlebot3.conf -d
```

起動時に左右の車輪に停止指令を送り、その時点のエンコーダー位置を基準にします。HTTP ブローカーは Raspberry Pi 上の `127.0.0.1:18000` で待ち受けます。

## Raspberry Pi の電源投入時に自動起動する

systemd を使う Raspberry Pi OS で、`/home/<ユーザー名>/turtlebot3` にこのリポジトリと `.venv` を置き、NoROS ライブラリは隣の `/home/<ユーザー名>/TurtleBot3-NoROS-Library` に配置します。別の場所に配置した場合は、インストール前に [サービス定義](systemd/turtlebot3@.service) の `WorkingDirectory`、`Environment=PYTHONPATH=…`、`ExecStart` のパスを合わせてください。

手動で起動した `juiz` があれば Ctrl+C で終了します。Pi の一般ユーザーとしてリポジトリのルートで次を実行すると、そのユーザーでサービスが起動し、次回の電源投入時からログイン前に起動します。

```sh
service="turtlebot3@$(id -un).service"
sudo install -m 0644 systemd/turtlebot3@.service /etc/systemd/system/turtlebot3@.service
sudo systemctl daemon-reload
sudo systemctl enable --now "$service"
```

起動時に `/dev/ttyACM0` がまだ利用できない場合や、`juiz` が終了した場合は 5 秒後に再試行します。次回の電源投入後は、起動状態と今回のブートのログを確認できます。

```sh
service="turtlebot3@$(id -un).service"
systemctl is-enabled "$service"
systemctl status "$service"
sudo journalctl -u "$service" -b
```

サービスを停止するには `sudo systemctl stop "$service"` を実行します。次回からの自動起動も解除するには `sudo systemctl disable --now "$service"` を実行します。

## 操作

同じ Raspberry Pi 上の別ターミナルで `. .venv/bin/activate` を実行してから操作します。初回は車輪を浮かせて回転方向を確認してください。

```sh
base=http://127.0.0.1:18000/container_process

juiz container-process call "$base/read_encoders::read_encoders:burger" '{}' -p
juiz container-process call "$base/read_imu::read_imu:burger" '{}' -p
juiz container-process call "$base/read_lidar::read_lidar:burger" '{}' -p
juiz container-process call "$base/set_velocity::set_velocity:burger" '{"linear_x": 0.05, "angular_z": 0.0}' -p
juiz container-process call "$base/stop::stop:burger" '{}' -p
```

| 操作 | 入力と戻り値 |
| --- | --- |
| `set_velocity(linear_x, angular_z)` | `linear_x` は前進が正の m/s、`angular_z` は左旋回が正の rad/s。省略値はそれぞれ `0.0`。書き込みが完了すると `true` を返します。 |
| `stop()` | 左右の車輪にゼロ速度を送ります。書き込みが完了すると `true` を返します。 |
| `read_encoders()` | 起動時からの各車輪の回転角をラジアンで返します。例 `{"left_rad": 1.25, "right_rad": -2.5}`。応答の読み取りに失敗した場合は、起動し直して基準位置を設定します。 |
| `read_imu()` | `acceleration_raw` は加速度センサーの生カウント（X、Y、Z）、`angular_velocity_rad_s` は角速度（X、Y、Z、rad/s）、`rpy_rad` は姿勢（ロール、ピッチ、ヨー、rad）です。 |
| `read_lidar()` | `angle_min_deg`（0°）と `angle_increment_deg`（1°）とともに、`ranges_m` に 1 回転分の距離 360 点をメートルで返します。0° から反時計回りの順です。 |

LDS-01 は USB2LDS アダプターで接続します。最初の `read_lidar()` で `/dev/ttyUSB0`（230400 baud）を開いて計測を開始するので、このポートへの読み書き権限が必要です。1 回転分のデータがまだ揃っていない場合や、最後のスキャンから 1 秒以上経過した場合は `ranges_m` 全体が `null` になります。取得できるまで間隔を空けて呼び直してください。スキャン内の有効範囲（0.12〜3.50 m）外の点も `null` です。角度の並びと距離範囲は [ROBOTIS の LDS-01 ドライバー][lds-driver] に合わせています。

IMU と車輪エンコーダーは同じ OpenCR ポートを共有します。どちらかの読み取りに失敗すると、以後のセンサー読取を止めます。両方の読み取りを再開するにはサーバーを再起動してください。

`turtlebot3.conf` の `burger` コンテナで `max_linear_x`（初期値 0.10 m/s、設定上限 0.22 m/s）、`max_angular_z`（初期値 1.0 rad/s、設定上限 2.84 rad/s）、`command_timeout`（初期値 0.5 秒）を設定できます。並進・旋回指令をそれぞれ上限内に収めた後、車輪速度が ±6.67 rad/s に収まるよう、必要に応じて左右を同じ比率で縮小します。

走行を続けるには、タイムアウトより短い間隔で `set_velocity` を送り直します。期限を過ぎると、コンポーネントが左右にゼロ速度を送ります。停止指令は進行中のシリアル操作が終わり次第送られます。動作を終えるときは `stop()` を呼びます。サーバーも終了する場合は、手動起動なら Ctrl+C、自動起動なら `systemctl stop` を使います。NoROS の OpenCR ファームウェアには指令タイムアウトがないため、USB 切断や強制終了時は実機の電源で停止してください。

## 実機なしのテスト

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
```

テストは NoROS ライブラリのデバイス API と LDS-01 のシリアルデータを模擬します。速度変換・制限、停止と指令タイムアウト、エンコーダーと IMU の読み取り、LDS-01 のスキャン組み立て、終了処理を検証します。OpenCR や NoROS ライブラリのチェックアウトは不要です。

[noros]: https://github.com/jpperezm/TurtleBot3-NoROS-Library/tree/b6c89774fa05ffcc89c67599f64123f8578ef926
[setup]: https://github.com/jpperezm/TurtleBot3-NoROS-Library/blob/b6c89774fa05ffcc89c67599f64123f8578ef926/docs/setup.md#1-flash-the-opencr-10-board
[lds-driver]: https://github.com/ROBOTIS-GIT/hls_lfcd_lds_driver/blob/f3fcaa6c934195a953fabad54c92fa2d1f2aa3e5/src/hlds_laser_publisher.cpp
