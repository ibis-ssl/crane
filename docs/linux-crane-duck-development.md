# Ubuntu 24.04 で Crane と Duck をソースから開発する

**おすすめは、Crane をホストの ROS 2 で動かし、Duck は手元のソースからビルドした Docker イメージで動かす構成です。** シミュレーター、Game Controller、CM4 シミュレーターは Crane の既存 Compose を使います。FA780 や Docker Desktop は不要です。

```text
シミュレーター
  → Vision UDP 224.5.23.2:10020
  → Duck（手元のソースからビルド）
  → Tracker UDP 224.5.23.2:11010
  → Crane（手元のソースを colcon でビルド）
```

## 1. Crane をビルドする

Ubuntu 24.04 に [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)、Git の SSH 認証、`vcs`・`rosdep`・`colcon`、[Docker Engine と Compose V2](https://docs.docker.com/engine/install/ubuntu/) を用意します。初回だけ `rosdep` を初期化・更新してください。[Crane の環境構築手順](setup.md)

```bash
mkdir -p ~/ibis_ws/src
git clone -b develop git@github.com:ibis-ssl/crane.git ~/ibis_ws/src/crane
cd ~/ibis_ws
source /opt/ros/jazzy/setup.bash
vcs import src < src/crane/dependency_jazzy.repos
rosdep install -riy --from-paths src
colcon build --symlink-install
```

日常の修正では、毎回環境を作り直さず、対象だけをビルド・テストします。たとえば `colcon build --symlink-install --packages-up-to crane_physics` の後、`source install/local_setup.bash`、`colcon test --packages-select crane_physics`、`colcon test-result --verbose` の順です。[Crane の開発・テスト手順](tools.md)

## 2. Duck をビルドする

Duck は ROS ワークスペースの外に置きます。試したい変更はローカルでコミットし、作業ツリーをクリーンな状態にしてから、そのコミットをタグに使います。**ビルドだけでは公開されません。** イメージを作るだけならホストに .NET は不要です。[Duck のソースビルド手順](https://github.com/ibis-ssl/Duck/blob/main/Tracker/Tracker.RuntimeHost/README.md)

```bash
git clone -b main https://github.com/ibis-ssl/Duck.git ~/Duck
cd ~/Duck
git submodule update --init -- \
  SslProto/src/external/ssl-game-controller \
  SslProto/src/external/ssl-simulation-protocol

# 初回は main。修正後は試したいローカルコミットで実行。
revision=$(git rev-parse HEAD)
docker build -f Tracker/Tracker.RuntimeHost/Dockerfile.source \
  --build-arg DUCK_REVISION="$revision" -t "duck-tracker:$revision" .
```

Duck の単体テストだけなら、[.NET 10 SDK](https://learn.microsoft.com/en-us/dotnet/core/install/linux-ubuntu-install#ubuntu-2404) を入れ、リポジトリ直下で `dotnet test Tracker/Tracker.Tests/Tracker.Tests.csproj` を実行します。[Duck の開発手順](https://github.com/ibis-ssl/Duck#開発とテスト)

## 3. 両方の変更を同じシミュレーションで試す

1. `~/ibis_ws/src/crane` で `./scripts/docker-dev.sh sim down` を実行し、以前の試走を止めます。
2. [`docker/dev/docker-compose.yaml`](https://github.com/ibis-ssl/crane/blob/develop/docker/dev/docker-compose.yaml) の `services:` 直下で `*erforce-tracking` を無効にし、**`<<: *duck-only` だけ**を有効にします。まずは自動審判なしの構成で、Duck → Crane の通信を確認します。
3. Crane リポジトリの直下で、手順 2 と同じ Duck のコミットを指定します。

```bash
unset DUCK_TRACKER_IMAGE
export DUCK_TRACKER_REVISION="$(git -C ~/Duck rev-parse HEAD)"
./scripts/docker-dev.sh sim up -d
docker inspect crane-duck-tracker --format '{{.Config.Image}}'
```

表示が `duck-tracker:<手元のコミットID>` なら、公開イメージではなくローカルビルドが選ばれています。起動スクリプトはシミュレーションのマルチキャストをホスト内に隔離します。Compose を直接起動してこの手順を飛ばさないでください。[Crane の通信・トラッカー切替手順](network.md#トラッカーの選択と録画)

1. 別のターミナルで、ビルドした Crane を起動します。

```bash
cd ~/ibis_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ros2 launch crane_bringup crane.launch.xml sim:=true planner:=visibility_graph record:=false
```

1. `ros2 topic echo /world_model` で `delay_checkpoints` の `tracker_udp_received` と `tracker_parsed` が更新されることを確認します。**フィールドに座標が出るだけでは合格にしません。** Vision の代替表示でも座標が出るためです。終了は Crane を Ctrl+C で止め、Crane リポジトリで `./scripts/docker-dev.sh sim down`。試走中は **11010 への追跡結果の送信元を Duck 1つ**にします。

## 4. 実機に切り替える

先に Crane を Ctrl+C で止め、Crane リポジトリ直下で `./scripts/docker-dev.sh sim down` を実行します。別に起動したシミュレーター、ローカルの Game Controller、トラッカーがあれば停止します。**`sim:=false` だけではシミュレーション用のネットワーク隔離は解除されません。**

| 信号 | シミュレーション | 実機構成 |
|---|---|---|
| Vision → Duck / Crane | `224.5.23.2:10020` | `224.5.23.2:10006` |
| Referee → Crane | `224.5.23.1:11003` | `224.5.23.1:10003` |
| Tracker → Crane | `224.5.23.2:11010` | `224.5.23.2:11010` |

実機のアドレス・ポート・インターフェースは会場側と照合してください。Drone など別用途ではなく、Crane のロボットサッカー用の構成です。

### 専用 LAN で手元の Duck を使う

`*duck-only` のまま、`224.5.23.2:11010` に配信している別の Tracker がないことを確認します。以下は **Duck だけ**を起動するため、ローカルの Game Controller は起動しません。

```bash
cd ~/ibis_ws/src/crane
unset DUCK_TRACKER_IMAGE
export DUCK_TRACKER_REVISION="$(git -C ~/Duck rev-parse HEAD)"
DUCK_REAL_EXCLUSIVE=1 ./scripts/docker-dev.sh real up -d duck-tracker
docker inspect crane-duck-tracker --format '{{.Config.Image}}'
```

`DUCK_REAL_EXCLUSIVE=1` は、利用者が送信元の重複がないことを確認したという宣言です。既存の送信元を自動検出したり通信を隔離したりはしません。

起動時にシミュレーション用の遮断を解除します。ただし `224.0.0.0/4` がループバック（`lo`）に向いている場合は中断します。`ip route show 224.0.0.0/4` で確認し、ROS 2 の通信などへの影響を確認してから、[ネットワーク手順](network.md#実機へ切り替える)とスクリプトの案内に従って解除・再起動します。経路やファイアウォールを一括で消さないでください。

### 会場の Tracker を使う場合

既存の Tracker が配信する共有 LAN では、ローカルの Duck を起動しません。Compose を起動しない場合でも、Crane リポジトリで `sudo ./scripts/restore-real-network.sh` を実行し、シミュレーション時の隔離が残っていないことを確認します。既存の Tracker を唯一の送信元にします。

### Crane を実機モードで起動する

[試合チェック](match.md)に従い、フィールドを確保し、担当者と停止手順・チーム色・サイド・機体番号を確認します。会場側を `HALT` にしてから、ビルド済みの ROS ワークスペースで起動します。

```bash
cd ~/ibis_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ros2 launch crane_bringup crane.launch.xml sim:=false planner:=visibility_graph record:=false
```

`/world_model` の Tracker 受信・解析時刻と、`/diagnostics_agg` の通信状態を確認します。Vision・Referee・Tracker の更新と機体フィードバックを照合し、受信が揃わない状態では走行を始めません。

### シミュレーションに戻す

1. `HALT` に戻して Crane を止めます。ローカル Duck を使った場合は Crane リポジトリで `./scripts/docker-dev.sh real down` を実行します。
2. 実機 LAN から切り離してから、使用する Compose のアンカーを 1 つだけ有効にします。Duck を継続するなら `*duck-only`、従来の構成に戻すなら `*erforce-tracking` です。
3. `./scripts/docker-dev.sh sim up -d` で隔離を再適用し、Crane を `sim:=true` で起動します。Duck のローカル版を使う場合は、手順 3 と同じ版指定を行います。

## CI の使い分け

[Duck の Linux 短縮試合](https://github.com/ibis-ssl/Duck/blob/main/Tracker/Design/Testing/aspire-apphost-match.md#github-actions-で短縮試合を実行する)は `mode=match`、`require_full_match=true`、`record_crane=false` で実行すると、得点・完走判定・再生用データを回収できます。ただし、この経路は **Duck の追跡結果を UDP 送信しません**。Crane が手元の Duck の出力を使ったかは、上の結合手順で確認してください。
