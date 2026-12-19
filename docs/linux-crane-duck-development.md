# Ubuntu 24.04 で Crane と Duck をソースから開発する

**Crane と Duck は Linux ホストで直接動かします。** Docker は、Crane が用意するシミュレーター・CM4 シミュレーター・Game Controller にだけ使います。Duck の Compose や Docker イメージは不要です。

```text
  Docker（Crane の起動スクリプト）
    ER-Force シミュレーター ── Vision :10020 ──┐
    Game Controller ───────── Referee :11003 ───┼──────┐
    CM4 シミュレーター                          │      │
                                                  ▼      ▼
  Linux ホスト                                   Duck → Crane
                                            Tracker :11010
```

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

シミュレーションを使うホストには [Docker Engine と Compose V2](https://docs.docker.com/engine/install/ubuntu/) が必要です。以前起動したローカルのトラッカーがあれば停止します。

```bash
cd ~/ibis_ws/src/crane
./scripts/docker-dev.sh sim down
./scripts/docker-dev.sh sim up -d erforce-sim cm4-sim ssl-game-controller
./scripts/docker-dev.sh sim ps
```

起動するサービスを明示するので、初期状態の Compose ファイルは編集不要です。以前 `*duck-tracking`（自動審判との併用）に切り替えた作業ツリーでは、Game Controller の追跡入力も `11011` に切り替わっているため、標準の `*erforce-tracking` に戻します。標準設定でも、サービス名を指定しているので `duck-tracker` と `autoref-erforce` は起動しません。3サービスが起動中で、これらのトラッカーが起動していないことを `ps` で確認します。引数なしの `up` や `--minimal` に置き換えないでください。起動スクリプトは試走用のマルチキャストをホスト内に隔離します。初回など、設定変更時は `sudo` の入力が必要です。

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

別のターミナルで同じ ROS 環境を読み込み、`ros2 topic echo /world_model` を実行します。`delay_checkpoints` の `tracker_udp_received` と `tracker_parsed` が更新されれば、Crane が Duck の追跡結果を受け取っています。フィールドに座標が出るだけでは Vision の代替表示と区別できません。更新されない場合は、Duck の起動ログと `sim` プロファイル、Compose の3サービスを先に確認します。

終了時は Crane、Duck の順に Ctrl+C で止め、Crane のリポジトリで `./scripts/docker-dev.sh sim down` を実行します。

## 4. 実機に切り替える

試走をすべて終了し、[ネットワーク手順](network.md#実機へ切り替える)に従い、Crane のリポジトリ直下で `sudo ./scripts/restore-real-network.sh` を実行します。`sim:=false` だけでは試走用の隔離は解除されません。

**解除スクリプトが警告を出して失敗したら、Duck と Crane は起動せずに止めます。** `224.0.0.0/4` が `lo` を向いている場合、スクリプトはその経路を自動削除しません。ROS 2 の通信への影響を確認したうえでスクリプトの案内に従い、再実行が成功してから実機構成へ進みます。

| 信号 | シミュレーション | 実機構成の例 |
|---|---|---|
| Vision → Duck / Crane | `224.5.23.2:10020` | `224.5.23.2:10006` |
| Referee → Crane | `224.5.23.1:11003` | `224.5.23.1:10003` |
| Tracker → Crane | `224.5.23.2:11010` | `224.5.23.2:11010` |

- **会場の Tracker を使う場合**：ローカルの Duck は起動しません。会場の Vision・Tracker・Game Controller を使うなら、この手順の Docker サービスも不要です。
- **専用 LAN でソース版の Duck を使う場合**：Vision と Referee は実機側を利用し、`11010` へ配信するトラッカーが Duck だけになることを確認します。会場のアドレス・ポート・ネットワークインターフェースが表と合う場合は、Duck のリポジトリで次のように起動します。

```bash
cd ~/Duck
Tracker__Profiles__default__Publish__Port=11010 \
  dotnet run --project Tracker/Tracker.RuntimeHost -c Release --no-launch-profile -- \
  --profile default --VisionReceiver:Port=10006
```

Duck 単体の `default` プロファイルは `10010` に配信するため、このコマンドでは Crane に合わせて `11010` を指定しています。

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
