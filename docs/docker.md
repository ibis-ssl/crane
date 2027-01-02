# Docker環境

Docker Engine と Compose V2 を使用します。導入は [Docker公式手順](https://docs.docker.com/engine/install/ubuntu/)、起動・停止は [開発環境README](https://github.com/ibis-ssl/crane/blob/develop/docker/dev/README.md)を参照してください。

host network のシミュレーションでは、起動前のマルチキャスト隔離が必要です。実機へ切り替える際は解除が必要になるため、[ネットワーク設定](network.md)を確認してください。

## 用途別の入口

- [開発用コンテナ](#開発用コンテナ)（Ubuntu 24.04 以外のホストで Crane をビルド・テストする）
- [開発・シミュレーション・実機](https://github.com/ibis-ssl/crane/blob/develop/docker/dev/README.md)
- [シナリオテスト](https://github.com/ibis-ssl/crane/blob/develop/scenario_test/README.md)
- [対戦テスト](https://github.com/ibis-ssl/crane/blob/develop/docker/match/README.md)

Docker側のツール群を起動した後、ホスト側のCraneは[環境構築・起動](setup.md#起動)に従って起動します。

## 開発用コンテナ

ホストに ROS 2 Jazzy を入れられないときは、colcon・ros2・テストだけを[開発用コンテナ](https://github.com/ibis-ssl/crane/blob/develop/scripts/dev-container.sh)で実行します。編集、git、pre-commit はホストで行います。リポジトリは `<ワークスペース>/src/crane` に置きます。[依存パッケージ](https://github.com/ibis-ssl/crane/blob/develop/dependency_jazzy.repos)はイメージに入っているので、`src/` には取得しません。

```bash
cd ~/ibis_ws
src/crane/scripts/dev-container.sh build   # 初回と、package.xml・dependency_jazzy.repos・Dockerfile を変えたとき
src/crane/scripts/dev-container.sh colcon build
src/crane/scripts/dev-container.sh colcon test
src/crane/scripts/dev-container.sh colcon test-result --verbose
src/crane/scripts/dev-container.sh bash -c 'source install/local_setup.bash && ros2 pkg list'
```

- コマンドは今のディレクトリのまま、ホストと同じ uid・同じ絶対パスで実行され、終了コードもそのまま返ります。コンテナは自動で起動します。`shell` で対話シェルを開き、`down` で削除します。イメージを作り直したら `down` してください。
- 引数なしの `colcon build` は CI に合わせた Release 構成です。`--cmake-args` を付けると既定の一覧ごと置き換わります。既定値は [Dockerfile](https://github.com/ibis-ssl/crane/blob/develop/docker/Dockerfile) の `dev` 段にあります。
- ホストの ROS でビルドした `build/`・`install/` は混ぜずに、消してからビルドします。
- ccache とコンテナ内の HOME は `~/.cache/crane-dev` に残ります。

git worktree ごとに並行して開発するときは、コンテナ内の [cwm](https://github.com/HansRobo/colcon-worktree-manager) を使います。`cwm ws build` は本体の `install/` に重ねるので、先に本体をビルドします。

```bash
cd ~/ibis_ws
src/crane/scripts/dev-container.sh cwm init --underlay /opt/crane_deps --repo crane   # 初回だけ
src/crane/scripts/dev-container.sh cwm worktree add feat/example
src/crane/scripts/dev-container.sh cwm ws build -w feat/example
```

既定のネットワークはホストから分離されています。シミュレータへつなぐときだけ `--host-net` をコマンドの前に付けます。[マルチキャストの隔離](network.md#シミュレーションの隔離)を確認できなければ実行しません。実機には使いません。
