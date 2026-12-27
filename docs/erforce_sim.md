# ER-Forceシミュレータ

Craneで使うシミュレータは [ibis-ssl/framework](https://github.com/ibis-ssl/framework) です。通常は [Docker開発環境](docker.md)から起動します。

単独ビルド・起動はframework側のREADMEと `simulator-cli --help` を参照してください。フィールド形状や物理条件の選択肢もシミュレータ側が正本です。

Craneと組み合わせる際は、送信形式・フィールド形状・Vision/Refereeの接続先を合わせ、[ネットワーク隔離](network.md)を適用してください。

## 機体モデルの切り替え

`docker/dev`・`docker/scenario`・`docker/match-vs-tigers` の compose は、環境変数 `SIM_ROBOT_MODEL` で、機体の応答・Vision の劣化・cm4-sim の引数・キックの換算表をまとめて切り替えます。

| 値 | 動き |
|---|---|
| `orion`（既定） | 実機（Orion）に合わせた応答。加速の遅れ、方向別の加減速、キックの球速、Vision の周期と揺れを含む |
| `orion8` | `orion` に、8番機だけの横への漏れを足す。全機に効くので、1台で試すときに使う |
| `legacy` | 指令にほぼ遅れず追従する、従来の理想の機体 |

相手チームの機体は、どの値でも従来のモデルのままです。crane をホストで起動するときは、`ros2 launch` にも同じ環境変数を渡してください（キックの換算表が変わります）。

無線の途切れは既定では入りません。cm4-sim の `--rx-burst-interval-s` で入れられます。

実機との差と、合わせた根拠は[2026-12-27 の記録](logs/2026-12-27_sim-real-parity.md)を参照してください。
