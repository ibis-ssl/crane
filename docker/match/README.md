# 他チームとの対戦

ER-Forceのシミュレータ上でCraneと相手チームを対戦させ、スコア・イベントを保存する。
Docker Composeと利用可能なCraneイメージが必要。リポジトリルートから実行する。

```bash
CRANE_TAG=<利用可能なタグ> ./scripts/match/run_local.sh
```

相手は環境変数 `OPPONENT` で選ぶ。値は [opponents/](opponents/) のディレクトリ名で、省略時は `tigers`（TIGERs Mannheim の Sumatra）。`erforce` は ER-Force の GLaDOS。`crane` のときは、相手のイメージを `OPPONENT_CRANE_TAG` で選ぶ。省略時は `scenario-develop` で、手元に古いものがあればそれを使うので、先に `docker pull` する。

このスクリプトは開始時に既存コンテナ・ボリュームを停止・削除し、`docker/match/results/` を消去する。前回の結果が必要なら先に退避する。

## CI でまとめて対戦させる

[対戦CI](https://github.com/ibis-ssl/crane/actions/workflows/match.yaml) を手動で起動すると、同じ条件の試合を何本でも並べて走らせ、集計を実行のサマリーに出します。

```bash
gh workflow run match.yaml --ref <ブランチ> -f matches=10 -f label=<条件の名前>
```

- 相手は `-f opponent=<相手>` で選びます。1 回の起動で 1 チームです。push の相手は `tigers` です。定期実行は毎週月曜に、`tigers` と `erforce` を 1 試合ずつ走らせます。
- crane のビルドはコミットごとに 1 回です。作ってあるイメージは使い回します。
- 入力の一覧と既定値は[ワークフロー](https://github.com/ibis-ssl/crane/blob/develop/.github/workflows/match.yaml)の `workflow_dispatch` を参照してください。
- 最後まで終わらなかった試合と、途中でサービスや crane のノードが落ちた試合は集計から除き、そのジョブを失敗にします。「失敗したジョブを再実行」で、その試合だけ補えます（集計も更新されます）。
- `max_parallel` は 1 回の起動の中での上限です。何回も起動すると合計は増え、PR の CI が待たされます。
- rosbag は既定で 14 日で消えます。後で調べる試合は `rosbag_retention_days` を延ばすか、手元に落としてください。

### 変更前と比べる

比較対象を指定すると、両方を同じ数だけ交互に走らせ、差と 95% 区間（試合単位）を出します。

```bash
# develop と比べる
gh workflow run match.yaml --ref <ブランチ> -f matches=10 -f baseline_ref=develop
# コードは同じで、起動引数だけを変えて比べる
gh workflow run match.yaml --ref develop -f matches=10 \
  -f crane_launch_args='planning_deceleration:=3.0' -f baseline_overrides='crane_launch_args='
```

- 比較対象は、変更側の設定をすべて引き継ぎます。`baseline_overrides` に書いた項目だけが変わり、値を空にすると既定に戻ります。
- **比べられるのは、crane のイメージと、入力で指定した設定だけです。** compose と試合コントローラは、両方とも起動したブランチのものを使います。ブランチで compose を変えても、その効果は差に出ません。
- `crane_launch_args` と `cm4_sim_args` の値に、空白は使えません。存在しない引数を書くと、試合の前に失敗します。

### crane 同士で戦わせる

起動したブランチの crane（黄）を、別の版の crane（青）と戦わせます。`opponent_ref` を省略すると、相手は develop です。

```bash
# develop と戦う
gh workflow run match.yaml --ref <ブランチ> -f opponent=crane -f matches=10
# 同じ版どうしで戦う
gh workflow run match.yaml --ref <ブランチ> -f opponent=crane -f opponent_ref=<ブランチ> -f matches=10
```

- `crane_launch_args` は黄だけに効きます。`robot_model`・`cm4_sim_args`・`cm4_sim_tag` は両チームに効きます。後の 3 つを `baseline_overrides` で変えると、相手の機体の動きも変わるので、得失点差を crane の強さの差として読まないでください。
- 青にできるのは、`crane.launch.xml` に `sim_port_offset` がある版だけです。ない版を選ぶと、試合の前に失敗します。
- 最初のキックオフは、いつも黄です。
- rosbag は黄の分だけ残ります。青の動きは SSL ログで確認してください。

### 別々に起動した結果をまとめる

別々に起動した結果は、手元でまとめて集計できます。イメージ・相手・設定・試合時間・対戦環境（compose と試合コントローラ）が同じ試合は、1 つの条件として扱います。

```bash
gh run download <run-id> -p 'match-result-*' -D results/<run-id>
./scripts/match/summarize_matches.py results --baseline <比較対象の名前かイメージタグ>
```

## 対戦相手を足す

`opponents/<相手>/compose.yaml` を作り、[ワークフロー](https://github.com/ibis-ssl/crane/blob/develop/.github/workflows/match.yaml)の `opponent` の選択肢に `<相手>` を加えます。共通の compose に重ねて使うので、相手のサービスだけを書きます。例は [opponents/tigers/compose.yaml](opponents/tigers/compose.yaml) です。

- 相手は青です。青の機体だけに指令を送らせます。黄にも送ると、crane の指令を打ち消します。
- Vision は `224.5.23.2:10020`、Referee は `224.5.23.1:11003` から受けます。
- `ssl-game-controller` の環境変数 `OPPONENT_NAME` に、Game Controller に登録するチーム名を書きます。結果の表示にもこの名前を使います。`/`・`&`・`\`・`"` は使えません。
- 相対パスの基準は、相手のディレクトリではなく `docker/match/` です。
- 共通のサービスの設定を変えたいときは、同じサービス名で上書きします。

### ER-Force のイメージ

ER-Force は画面なしで対戦できるイメージを配っていないので、[ibis-ssl/framework の `erforce-ai` ブランチ](https://github.com/ibis-ssl/framework/tree/erforce-ai)で作っています。本家の版を上げるときは、このブランチに取り込み、公開されたイメージのタグを [opponents/erforce/compose.yaml](opponents/erforce/compose.yaml) に書きます。手元のイメージを試すときは `ERFORCE_AI_TAG` で指定します。

## ネットワークと結果

- 各サービスはhost networkを使う。起動時のマルチキャスト隔離確認を省略しない。ループバックへのルーティングと物理インターフェースへの遮断が必要。[Docker運用](../../docs/docker.md)を参照し、実機運用前には隔離を解除する。
- SSLレコーダーは[開発環境と同じイメージ・設定](../dev/README.md#sslログレコーダーと機体帰還の録画)を使います。イメージは `up` のたびに取得します。cm4-simの帰還を自動録画します。対戦CIのSSLログ成果物に含めるのは完成した公式ログだけです。保存先 `docker/match/ssl-logs/` はレコーダーの UID 1000 が書き込めるようにします。
- 試合結果は `docker/match/results/match_result.txt`（集計用は `match_result.json`）。通信ログとrosbagは同対戦ディレクトリ配下の `ssl-logs/` と `crane-rosbag/` に保存する。
- 試合は後半の終了（`POST_GAME`）で終わる。実時間の上限で打ち切ったときは、結果に「試合の完了: 未完了」と残り時間が出る。その試合のスコアは強さの比較に使わない。
- 結果ファイルがない場合はコントローラと各サービスのログを確認する。スクリプト終了だけで試合成立を判断しない。
- 中断時・コンテナ維持を選んだ場合は、ログ取得後に明示的に停止する。

```bash
export COMPOSE_FILE=docker/match/docker-compose.yaml:docker/match/opponents/tigers/compose.yaml
docker compose logs
docker compose down
```

試合時間・使用イメージ・設定は[Compose](https://github.com/ibis-ssl/crane/blob/develop/docker/match/docker-compose.yaml)、開始・終了条件は[試合コントローラ](https://github.com/ibis-ssl/crane/blob/develop/docker/match/scripts/match_controller_pb.py)、ローカル後処理は[実行スクリプト](https://github.com/ibis-ssl/crane/blob/develop/scripts/match/run_local.sh)を参照する。
過去の限定的な検証記録は[TESTING_NOTES](TESTING_NOTES.md)に残す。
