# juiz_ros2_broker

[JUIZ](https://github.com/OpenJUIZ/juiz) の ROS 2 ブローカーです。DDS([rustorb-dds](https://github.com/rustorb/rustorb-dds)、純 Rust)で、別プロセス・別ホストの juiz を呼び出します。ROS 2 を入れずにビルド・実行できます。

仕様は juiz の [docs/spec/ros2-broker.md](https://github.com/OpenJUIZ/juiz/blob/main/docs/spec/ros2-broker.md) です。ブローカーは 2 つの役目を持ちます。

| 役目 | 中身 | この版 |
|---|---|---|
| juiz 同士の通り道(§4) | CRUD のフレームを DDS-RPC で運ぶ。ROS 2 の道具からは見えない | あり |
| ROS 2 の Topic の層(§5〜§9) | juiz の Topic を ROS 2 の topic として出し、ROS 2 の topic を juiz の Topic として取り込む | まだ(OpenJUIZ/juiz#669) |

ブローカーのプラグインの C ABI([docs/spec/broker-plugin-abi.md](https://github.com/OpenJUIZ/juiz/blob/main/docs/spec/broker-plugin-abi.md))で作ってあるので、読み込む juiz と違う rustc・違う版でビルドしたものでも使えます(ブローカーの ABI の版が同じなら)。

## 入れ方

```sh
juiz broker install ros2
```

このリポジトリの [Releases](https://github.com/OpenJUIZ/juiz_ros2_broker/releases) から、その juiz が読める ABI の版とその OS・CPU のアーカイブを取り、sha256 を照合して `~/.juiz/brokers/ros2/<版>/` に置きます(`JUIZ_BROKER_HOME` で変えられます)。版を決めるときは `--version <版>`、手元のアーカイブは `--from <パス>` です。`juiz broker list` で入っているものが、`juiz broker remove ros2` で消せます。

| OS・CPU | アーカイブ |
|---|---|
| Linux x86_64 / arm64 | `juiz_broker-ros2-<版>-abi<N>-x86_64-unknown-linux-gnu.tar.gz` / `…-aarch64-unknown-linux-gnu.tar.gz` |
| macOS Intel / Apple シリコン | `…-x86_64-apple-darwin.tar.gz` / `…-aarch64-apple-darwin.tar.gz` |
| Windows x86_64 | `…-x86_64-pc-windows-msvc.zip` |

## 使い方

入れた後は、conf に `type_name: ros2` を書くだけで使えます(`plugins.broker_factories` は要りません)。

```yaml
brokers:
  - type_name: ros2
    name: robot1:0          # <instance>:<domain_id>。省くと juiz_<ホスト名>_<pid>:0
    timeout_ms: 10000       # 要求の応答を待つ時間(既定 10000)
    connect_timeout_ms: 5000  # 相手のサーバーが見えるまで待つ時間(既定 5000)
```

繋ぐ側は `broker_proxies` / `subsystems` / `mastersystem` に `type_name: ros2`、`name: <instance>:<domain_id>` を書くか、ID `ros2://<instance>:<domain_id>` を使います(`juiz -s ros2://robot1:0 process list` など)。

- 名前は `<instance>:<domain_id>` です。`instance` は英数字・`_`・`-` の 1〜64 字、`domain_id` は 0〜232(省くと 0)。ほかの juiz から呼ばれるサーバーは `name` を書いておいてください(自動の名前はプロセスごとに変わります)。
- 要求のトピックは `juiz/v1/<instance>/crud_Request` と `juiz/v1/<instance>/crud_Reply`(型 `juiz::v1::Frame`)です。`rt/` で始まらないので、`ros2 topic list` には出ません。インスタンスごとに分かれるので、同じドメインに juiz がいくつあっても混ざりません。同じドメインに同じ instance のサーバーが 2 つあると、警告を出します。
- フレームは IPC・Zenoh・qmp と同じ生バイトの形式(先頭が `JZF1`、[docs/spec/large-data.md](https://github.com/OpenJUIZ/juiz/blob/main/docs/spec/large-data.md) §3)で、画像は PNG にせず画素をそのまま送ります。大きなフレームは DDS の DATA_FRAG で分けて送られ、同じホストの相手へは rustorb-dds の共有メモリを通ります。
- participant はドメインごとに 1 つで、そのドメインのサーバー・クライアントが共有します。
- 発見の範囲は ROS 2 と同じ環境変数で決めます。`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`(か `ROS_LOCALHOST_ONLY=1`)のときは、同じ機械の中だけで探します。
- 相手の IP アドレスは取れないので、`requesting_host_addr` は付きません。
- DDS Security は使いません。信頼できるネットワークの中で使ってください。

自分で `System` を作る Rust のアプリケーションに組み込むときは、このクレートを git の依存で `default-features = false` にして、`setup()` の前に `juiz_core::register_builtin_cabi_broker(juiz_ros2_broker::broker_entry)` を呼んでください。

conf の `plugins.broker_factories.juiz_ros2_broker` でライブラリ(`libjuiz_ros2_broker.so` など)のあるディレクトリを書いて読むこともできます(組み込みより優先されます)。

## 版

版は juiz の版とそろえません。juiz と合わせるのはブローカーの ABI の版だけで、アーカイブの名前の `abi<N>` がそれです。`juiz broker install` は、その juiz が読める ABI の版のうちで一番新しいリリースを選びます。ROS 2 の Topic の層は Topic の口(broker-plugin-abi.md §16、juiz#667)を使うので、それを持つ juiz で使えます。

## ビルドとテスト

```sh
cargo build --release                  # target/release/libjuiz_ros2_broker.so など
scripts/test.sh                        # テスト (DDS のドメイン 77、HTTP のポート 8632〜8669 などを使う)
scripts/package.sh x86_64-unknown-linux-gnu    # dist/ にアーカイブと .sha256
scripts/build-juiz.sh                  # 確かめの相手の juiz をビルドする
scripts/check-install.sh dist/juiz_broker-ros2-*.tar.gz target/debug   # juiz broker install で入れて使えるか
```

テストはブローカー共通のスイート(juiz の `brokers/broker_suite`)を git の依存で使い、juiz コマンドと例のプラグインを相手にします。`scripts/test.sh` は `juiz-rev.txt` の rev の juiz を `.juiz/` に取ってきて、このリポジトリと同じ `target/debug` にビルドします(手元の juiz を使うときは `JUIZ_SRC=../juiz scripts/test.sh`)。juiz の rev を変えるときは、`Cargo.toml` の 3 か所の `rev` と `juiz-rev.txt` をそろえてください。テストとスクリプトは `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` にして、同じ網のほかの DDS を拾わないようにします。

rustorb-dds と rustorb-dds-ros2 は、rustorb-dds-ros2 が crates.io に出るまで同じ rev の git の依存です。

## 公開

`Cargo.toml` の `version` を上げてマージし、`v<版>` のタグを付けると、[release.yml](.github/workflows/release.yml) が 5 つのターゲットのアーカイブを作り、それぞれ `juiz broker install --from` で入れて使えることを確かめてから、タグのリリースに置きます。crates.io には出しません。

## ライセンス

MIT または Apache-2.0 のどちらか([LICENSE-MIT](LICENSE-MIT)・[LICENSE-APACHE](LICENSE-APACHE))。
