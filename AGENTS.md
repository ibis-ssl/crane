# AGENTS.md

Crane は RoboCup SSL 向けの ROS 2 Jazzy / C++20 フレームワークです。

## 作業の入口

- [環境構築・起動](docs/setup.md)、[開発・テスト手順](docs/tools.md)、[開発規約](CONTRIBUTING.md)を参照する。
- 設計・運用上の注意は[文書索引](docs/index.md)から確認する。実装・設定の正本はソースコード。
- ロボット全体の仕様（パケット・ポート・停止判定・cm4-sim）の正本は `specs/`（[ibis-ssl/specs](https://github.com/ibis-ssl/specs) のサブモジュール）。Crane の文書に仕様を書き写さずリンクする。
- プロジェクトコンテキストは `docs/agent-context/`、なければ明示的な context-link を参照する。private context の内容を公開文書へ無断転載しない。

## 実機走行・位置異常の調査

- 実機の走行や位置の飛びを調べるときは、rosbag だけで結論を出さず、SSL ログ `~/ibis_logs/<日本時間の日付>/ssl/YYYY-MM-DD_HH-MM-SS.log.gz`（`ssl-log-recorder` が記録。生のビジョン検出・トラッカー・referee を含む。rosbag は同じ日付の `rosbag/`、Duck は `duck/`）も確認する。rosbag には生のビジョン/トラッカー出力がなく、検出の欠落・誤検出・crane 側の統合処理の切り分けには SSL ログが要る。
- ファイル名の時刻は **UTC**（JST − 9 時間）。**記録中のファイルは `*.log.gz.partial`** で、コンテナの再起動で `.log.gz` に確定し、新しい `.partial` が始まる。調べる時刻を含むファイルを、更新時刻で選ぶこと（古い `.log.gz` は再起動前で終わっている）。
- 記録中のファイルは gzip の末尾が未完のため、読めるところまで読む（`zlib.decompressobj`）。元のファイルは変更しない。
- 解析の手順は `/analyze-ssl-log`（[コマンド定義](.claude/commands/analyze-ssl-log.md)）に従う。rosbag と突き合わせるときは、時刻を unix 秒に揃える。

## 必須制約

- colcon は `src/` のある **ROS ワークスペースのルート**で実行する。リポジトリ内に `build/`・`install/`・`log/` を作らない。
- ビルド後はワークスペースの `install/local_setup.bash` を読み込む。
- 既存の ament_cmake_auto / make ベースのビルドを維持する。
- 制御周期、座標・単位、通信タイミングを変更するときは、呼び出し側と実機への影響を確認する。
- 機体との指令・帰還・停止条件は、固定した [specsの連携条件](specs/pc/crane_integration.md) から確認する。旧機体リポジトリや別機種の実装を仕様の根拠にしない。参照の更新は [通信の変更手順](docs/network.md#通信仕様を変更するとき) に従う。
- `robot_packet.h` を変更したら、robotsのSBC・対象機種のMain・シミュレータとの互換性を確認し、各ビルドと統合通信テストを実行する。
- シミュレーションと実機のネットワーク設定を混同しない。[ネットワーク設定](docs/network.md)を確認する。
- バージョン番号を手動変更しない。リリースは GitHub Actions が管理する。
- 既存の未コミット変更を保護し、生成物・IDE設定・秘密情報をコミットしない。コミット前にステージ対象と必要な検証結果を確認する。

## 文書を変更するとき

- 手順、設計理由、守るべき制約を簡潔に残す。API・設定値・依存関係の一覧はソースへリンクする。
- 同じ説明は一か所に置く。実装の転載、進捗や成熟度の記述、裏付けのない性能表現を増やさない。
- `docs/` は別リポジトリへ同期される。文書間は相対リンク、コードへの参照は GitHub の `develop` 上の具体的なファイル・ディレクトリへのリンクを使う。
