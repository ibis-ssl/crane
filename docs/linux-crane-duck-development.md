# Ubuntu 24.04 で Crane と Duck をソースから開発する

**Crane と Duck は Linux ホストで直接動かします。** Docker は、Crane が用意するシミュレーター、Game Controller、Vision Client などの周辺サービスに使います。Duck の Compose や Docker イメージは不要です。

![Crane の Compose は周辺サービスだけを起動し、ホストの Duck と Crane を UDP でつなぐ](linux-crane-duck-development.dio.svg)

[構成図を開く（編集可能な draw.io SVG）](linux-crane-duck-development.dio.svg)

## 1. Crane をビルドする

Ubuntu 24.04 に [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)、Git の SSH 認証、`vcs`・`rosdep`・`colcon` を用意します。初回は `rosdep` を初期化・更新します。[Crane の環境構築手順](setup.md)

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

## 2. Duck の依存関係を準備する

[.NET 10 SDK](https://learn.microsoft.com/en-us/dotnet/core/install/linux-ubuntu-install#ubuntu-2404) を Linux ホストに入れます。Duck は Crane の ROS ワークスペースとは別に置きます。

```bash
git clone -b main https://github.com/ibis-ssl/Duck.git ~/Duck
cd ~/Duck
git submodule update --init -- \
  SslProto/src/external/ssl-game-controller \
  SslProto/src/external/ssl-simulation-protocol
dotnet build Tracker/Tracker.RuntimeHost -c Release
```

Duck の単体テストは、試走とは別に `dotnet test Tracker/Tracker.Tests/Tracker.Tests.csproj -c Release` で実行できます。

## 3. Crane と Duck をつないで試す

### ターミナル1：周辺サービスだけ起動する

シミュレーションを使うホストには [Docker Engine と Compose V2](https://docs.docker.com/engine/install/ubuntu/) が必要です。

```bash
cd ~/ibis_ws/src/crane
./scripts/docker-dev.sh sim --manual-tracker up -d
./scripts/docker-dev.sh sim ps
```

`--manual-tracker` は、通常の `sim up` から `duck-tracker` と `autoref-erforce` だけを除きます。Vision Client は [localhost:8082](http://localhost:8082) で開けます。Compose ファイルの編集は不要です。Game Controller、SSL ログ記録、Vision Client は、ホストの Duck の追跡結果を `11010` で受けます。図には通信経路を確認するための主要サービスだけを載せています。

同じプロジェクトで通常構成のトラッカー・GC・SSL ログが動いていると、手動構成への切り替えは自動停止せずに中断します。`./scripts/docker-dev.sh sim ps --all` で稼働状況を確認し、録画を終了して通常構成を明示的に停止してから、手動モードで起動します。別プロジェクトやホスト上のトラッカーは検出しないため、`11010` に配信するのは Duck 1つにします。起動時はマルチキャストをホスト内に隔離し、必要に応じて `sudo` の入力を求めます。

### ターミナル2：Duck を Release で起動する

```bash
cd ~/Duck
dotnet run --project Tracker/Tracker.RuntimeHost -c Release --no-launch-profile -- --profile sim
```

`-c Release` を付けて、Debug ビルドのまま試走しないようにします。これはビルド構成の指定で、公開操作ではありません。Duck の `sim` プロファイルは `224.5.23.2:10020` の Vision を受け、`224.5.23.2:11010` に追跡結果を配信します。[Duck の設定確認](https://github.com/ibis-ssl/Duck/blob/main/Tracker/Design/RuntimeHost/runtime-host-plan.md#起動せずに設定を確認する)

### ターミナル3：Crane を起動する

```bash
cd ~/ibis_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ros2 launch crane_bringup crane.launch.xml sim:=true planner:=visibility_graph record:=false
```

別のターミナルで同じ ROS 環境を読み込み、`ros2 topic echo /world_model` を実行します。`delay_checkpoints` の `tracker_udp_received` と `tracker_parsed` が更新されれば、Crane が Duck の追跡結果を受け取っています。フィールドに座標が出るだけでは Vision の代替表示と区別できません。更新されない場合は、Duck の起動ログと `sim` プロファイル、`sim ps` で表示される周辺サービスを先に確認します。

終了時は Crane、Duck の順に Ctrl+C で止めます。ターミナル1の周辺サービスは `up -d` で起動したため、録画はまだ続いています。Crane のリポジトリで `./scripts/docker-dev.sh sim down` を実行して録画を終了します。

通常の Docker 起動で ER-Force と Duck を切り替える場合は、[`docker/dev/docker-compose.yaml` の `services` 先頭](../docker/dev/docker-compose.yaml)で、起動したいトラッカーの行だけコメントを外します。両方を有効にもできます。Duck だけをトラッカーとして選んだ場合も、通常の Docker 構成では ER-Force が自動審判のために起動します。[選択肢と配信先](network.md)を参照してください。手動モードでは、ホストの Duck を起動するためにこの切り替えは不要です。

## 4. 実機に切り替える

試走をすべて終了し、[ネットワーク手順](network.md#実機へ切り替える)に従い、Crane のリポジトリ直下で `sudo ./scripts/restore-real-network.sh` を実行します。`sim:=false` だけでは試走用の隔離は解除されません。

**解除スクリプトが警告を出して失敗したら、Duck と Crane は起動せずに止めます。** `224.0.0.0/4` が `lo` を向いている場合、スクリプトはその経路を自動削除しません。ROS 2 の通信への影響を確認したうえでスクリプトの案内に従い、再実行が成功してから実機構成へ進みます。

| 信号 | シミュレーション | 実機構成の例 |
|---|---|---|
| Vision → Duck / Crane | `224.5.23.2:10020` | `224.5.23.2:10006` |
| Referee → Crane | `224.5.23.1:11003` | `224.5.23.1:10003` |
| Tracker → Crane | `224.5.23.2:11010` | `224.5.23.2:11010` |

### Crane が受け取るトラッカーを指定する

手動モードのシミュレーションではホストの Duck だけが `224.5.23.2:11010` に配信します。Crane は sim・real のどちらでもこの公開先を使うので、`tracker_port` の指定は不要です。Docker で両方の配信元を使う場合は、シミュレーションでも実機でも Compose の `*erforce-tracking` と `*duck-tracking` の両方を有効にします。起動は[接続先ごとの手順](network.md#compose-で配信元を選ぶ)に従ってください。Crane だけを `tracker_source:=duck` または `tracker_source:=erforce` で切り替える場合は、[併用時の起動手順とポート表](network.md#併用中に-crane-の追跡元だけを選ぶ)を使ってください。

実機でソース版の Duck を使う場合は、専用 LAN で既存の `11010` の送信元が止まっていることを確認します。Vision と Referee は上の表の実機設定を使います。Duck の既定の出力ポートは `10010` なので、`Tracker__Profiles__default__Publish__Port` で `11010` を指定します。開発用の公開ポートを変更したときは、ホストの Duck にもその番号を渡してください（sim は `Tracker__Profiles__sim__Publish__Port`、real は `Tracker__Profiles__default__Publish__Port`）。[ポート変更の共通手順](network.md#併用中に-crane-の追跡元だけを選ぶ)

```bash
cd ~/Duck
Tracker__Profiles__default__Publish__Port=11010 \
 dotnet run --project Tracker/Tracker.RuntimeHost -c Release --no-launch-profile -- \
 --profile default --VisionReceiver:Port=10006
```

### Crane を実機モードで起動する

[試合チェック](match.md)に従い、担当者と停止手順・チーム色・サイド・機体番号を確認し、会場側を `HALT` にしてから Crane を起動します。

```bash
cd ~/ibis_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ros2 launch crane_bringup crane.launch.xml sim:=false planner:=visibility_graph record:=false
```

`/world_model` と `/diagnostics_agg` で Vision・Referee・Tracker の受信、機体フィードバックを確認します。受信が揃うまでは走行を始めません。シミュレーションに戻るときは `HALT` で Crane とローカルの Duck を止め、実機 LAN から切り離して手順3を実行します。

## CI の使い分け

[Duck の Linux 短縮試合](https://github.com/ibis-ssl/Duck/blob/main/Tracker/Design/Testing/aspire-apphost-match.md#github-actions-で短縮試合を実行する)は得点・完走・再生用データの確認に使えます。この経路では Duck の追跡結果を UDP 送信しないため、Crane がホスト上の Duck の出力を受け取ったかは、手順3で確認します。
