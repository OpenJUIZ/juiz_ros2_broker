# juiz_ros2_broker

[JUIZ](https://github.com/OpenJUIZ/juiz) の ROS 2 ブローカーです。DDS([rustorb-dds](https://github.com/rustorb/rustorb-dds)、純 Rust)で、別プロセス・別ホストの juiz を呼び出し、juiz の Topic を ROS 2 の topic として出し入れします。ROS 2 を入れずにビルド・実行でき、ROS 2 の側は既定の rmw(Fast DDS・Cyclone DDS)のままで通じます。

仕様は juiz の [docs/spec/ros2-broker.md](https://github.com/OpenJUIZ/juiz/blob/main/docs/spec/ros2-broker.md) です。ブローカーは 2 つの役目を持ちます。

| 役目 | 中身 | この版 |
|---|---|---|
| juiz 同士の通り道(§4) | CRUD のフレームを DDS-RPC で運ぶ。ROS 2 の道具からは見えない | あり |
| ROS 2 の Topic の層(§5〜§9) | juiz の Topic を ROS 2 の topic として出し、ROS 2 の topic を juiz の Topic として取り込む | あり |
| ROS 2 の service の層(§17) | juiz の Process を ROS 2 の service として出し、ROS 2 の service を juiz の Process として呼ぶ | あり(action・parameter は無し) |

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

### ROS 2 の topic として出す・取り込む

サーバー(`brokers`)の項目の `ros2:` で決めます。何も書かなければ、その System の Process が publish する **型付きの** Topic が全部、同じ名前の ROS 2 の topic(`/<Topic の名前>`)として出ます。ブローカーは ROS 2 のノード(既定の名前 `juiz_<instance>`)として `ros2 node list` に出ます。

```yaml
brokers:
  - type_name: ros2
    name: robot1:0
    ros2:
      export: typed              # typed(既定、型付きの Topic を全部)/ listed(topics に書いたものだけ)/ none
      ros_namespace: /           # 出す topic の ROS 名の頭
      node_name: juiz_robot1
      msg_paths: [./msg]         # .msg を探す場所(conf からの相対)。この後 AMENT_PREFIX_PATH の share、同梱の標準メッセージ
      type_maps: [./ros2_types.yaml]  # 型の対応表
      qos: { profile: default }  # default / sensor_data / system_default …、reliability・durability・history・depth で上書き
      from_juiz: false           # ほかの juiz が出した ROS 2 の topic も取り込む
      generic_value: false       # 型の無い Topic などを汎用の型 juiz_msgs/msg/Value で出す
      schema_service: true       # 型の名前から schema を返す ROS 2 のサービス /juiz/get_schema
      type_description_service: true  # ノードの型記述サービス ~/get_type_description (REP-2016)
      topics:
        - juiz: cmd_vel                       # juiz の Topic の名前
          direction: to_ros                   # to_ros / from_ros / both / none
          ros_name: /turtle1/cmd_vel
        - ros_name: /scan                     # 取り込むときは ros_name が要る
          direction: from_ros
          type: sensor_msgs/msg/LaserScan     # 省くと、書き手のノードの型記述サービスから取る (Jazzy 以降)
          qos: { profile: sensor_data }
        - ros_name: /map
          juiz: map
          direction: from_ros
          type: nav_msgs/msg/OccupancyGrid
          qos: { durability: transient_local, depth: 1 }
```

型の対応(仕様 §7):

| juiz の Topic の型 | ROS 2 の型 |
|---|---|
| `boolean` / `int` / `long` / `float` / `double` / `string`・enum | `std_msgs/msg/Bool` / `Int32` / `Int64` / `Float32` / `Float64` / `String`(値は `data`) |
| juiz_std の型(`juiz_std.geometry.Twist` など、datatype.md §25.2 の表) | ROS 2 の標準メッセージ(`geometry_msgs/msg/Twist` など)。両向き |
| 取り込んだ ROS 2 の型(`ros2.<pkg>.msg.<Name>`) | `<pkg>/msg/<Name>` |
| 独自の型 `acme.robot.Foo` | `acme_robot_msgs/msg/Foo`(フィールド名で対応。ROS 2 側のパッケージは `juiz idl export-ros2` で書き出す) |
| 型なし・`any`・`map` を含む型 | 出さない。`generic_value: true` なら `juiz_msgs/msg/Value` |
| `image` | 出さない |

- 取り込んだ ROS 2 の topic は juiz の Topic になり、型が `juiz type list` などに出ます(型は `juiz idl import-ros2` と同じ指紋なので、取り込んだ .jidl の型の引数を持つ Process をそのままつなげます)。
- 二重配送しないように、ROS 2 に書くのは値を作った System だけで、juiz の書いた ROS 2 の topic(書き手の USER_DATA に `juiz=<UUID>;`)は既定で取り込みません。`direction: both` で自分の書いたものを受け直すこともありません。
- 対応表(`type_maps`)の形は仕様 §7.4 です。

```yaml
format: 1
types:
  - juiz: robot.geometry.Pose2D
    ros: geometry_msgs/msg/Pose2D
    fields: { theta: theta }     # juiz のフィールド名: ROS のフィールド名
  - ros: geometry_msgs/msg/Twist
    std_map: false               # 既定の juiz_std への置き換えをやめる
```

### ROS 2 の側で独自型を使う(juiz idl export-ros2)

juiz の型を ROS 2 のメッセージのパッケージに書き出し、colcon でビルドします。ブローカーが出す型と同じ型(型ハッシュ RIHS01 も同じ)になるので、rclcpp・rclpy の型付きのコードで読み書きできます(仕様 §7.9)。

```sh
juiz idl export-ros2 robot.jidl -o ~/ros2_ws/src           # acme.robot.Status → acme_robot_msgs/msg/Status
juiz idl export-ros2 app-0.1.0.juizapp -o ~/ros2_ws/src    # .juizapp の types/ から
juiz -s http://robot1:8000 idl export-ros2 --from-system -o ~/ros2_ws/src   # 動いている juiz から
cd ~/ros2_ws && colcon build
```

juiz では互換な変更(既定値つきのフィールドを足すなど)でも、ROS 2 では別の型になります。juiz の型を変えたら書き出し直してビルドし直してください。対応表(`type_maps`)を使っているときは、`--map`・`--rename`・`--no-std-map` で同じ対応を書きます。

### 汎用の型 juiz_msgs/msg/Value

`generic_value: true` にすると、型の無い Topic と ROS 2 の型にできない型(`map`・`any` を含む)の Topic を、`juiz_msgs/msg/Value`(`type_name`・`fingerprint`・`encoding`・`uint8[] data`)で出します。中身は juiz の値の MessagePack です。`topics` に `type: juiz_msgs/msg/Value` と書けば、型付きの Topic も汎用の型で出し、取り込むこともできます(取り込んだ Topic は型なし)。

ROS 2 の側では、[ros2/juiz_msgs](ros2/juiz_msgs/) を colcon のワークスペースに入れてビルドし、読み取りライブラリで中身を開きます(仕様 §8)。

```python
import juiz_value                                   # Python (依存なし)
v = juiz_value.decode(msg)                          # dict / list / str / int / float / bool / None
schema = juiz_value.get_schema(node, msg.type_name, msg.fingerprint)   # /juiz/get_schema。答えが無ければ None
```

```cpp
#include "juiz_msgs/value.hpp"                      // C++17、ヘッダだけ
juiz_value::Value v = juiz_value::decode(msg);      // v["position"]["x"].as_double()、juiz_value::to_json(v)
```

`/juiz/get_schema`(`juiz_msgs/srv/GetSchema`)は、そのブローカーが出している・取り込んでいる Topic の型にだけ答え、知らない型には答えません(同じドメインの juiz がみな同じ名前で出すため)。呼ぶときは待ち時間を決めてください。

### .msg の無い型(型記述サービス)

取り込む topic の `type` を省くか、その .msg が見つからないときは、書き手のノードの型記述サービス(REP-2016、`<node>/get_type_description`、ROS 2 Jazzy 以降の rclcpp・rclpy のノードは既定で出す)から型を取ります(仕様 §7.7)。書き手が見えるまで、その Topic は juiz に現れません。見えて型が取れたところで Topic ができ、型が `juiz type list` に載り、先に subscribe していた Process にも値が届きます。取った型を .jidl にするには、動いている juiz から書き出します。

```sh
juiz -s http://robot1:8000 idl import-ros2 --from-system -o types/             # 取り込んだ ROS 2 の型を全部
juiz -s http://robot1:8000 idl import-ros2 --from-system -t acme_msgs/msg/Foo -o types/
```

- 型記述サービスは .msg の定数とコメントを返さないことがあるので、そのときの型には定数が入りません。
- ROS 2 Humble のノードには型記述サービスが無い(型ハッシュも載せない)ので、`msg_paths` か `AMENT_PREFIX_PATH` に .msg を置いてください。
- ブローカーのノードも `~/get_type_description` で、出している・取り込んでいる Topic の ROS 2 の型(と .msg の文)を答えます(`type_description_service: false` で止められます)。

### 画像(sensor_msgs/msg/Image)

型 `image` の Topic(画像を返す Process が publish する Topic)は `sensor_msgs/msg/Image` で出ます。`type: sensor_msgs/msg/Image` の取り込みは型 `image` の Topic になり、`image` の引数の Process にそのまま届きます(仕様 §7.10)。画素は値に開かず、生バイトのまま運びます(juiz とブローカーの間は複製なし)。

```yaml
      topics:
        - juiz: camera/image
          direction: to_ros
          frame_id: camera_optical       # header.frame_id(既定は空)
          qos: { profile: sensor_data }
        - ros_name: /camera/image_raw
          juiz: image_in
          direction: from_ros
          type: sensor_msgs/msg/Image
```

- `bgr8`・`bgra8` などの BGR は RGB に並べ替えて届きます。`32FC1`(深度)・Bayer・YUV のように juiz の画像に無い形式は捨てます(最初の 1 回は warn)。
- 取り込むと `header` は無くなります。`header` も要るとき、juiz に無い形式を受けるときは、対応表に `- ros: sensor_msgs/msg/Image` と `std_map: false` を書くと、レコード `ros2.sensor_msgs.msg.Image` で取り込みます。
- `CompressedImage` と `PointCloud2` は今までどおりレコード(`data` は `bytes`)で運びます。開く・組み立てるのは Process で。
- 画像を画像として渡すのは、それに対応した juiz(broker-plugin-abi.md §16.11)のときだけです。古い juiz では画像の Topic は出ず、取り込みはレコードになります。

### ROS 2 の service と Process

conf の `services` に書いた ROS 2 の service は juiz の Process になり、juiz の Process は ROS 2 の service として出せます(仕様 §17)。

```yaml
      export_services: listed            # 出す Process: listed(services に書いたものだけ、既定)/ typed / none
      services:
        - ros_name: /add_two_ints        # ROS 2 の service を Process add_two_ints にする
          direction: from_ros
          type: example_interfaces/srv/AddTwoInts
          timeout_ms: 2000
        - juiz: math/add                 # juiz の Process を ROS 2 の service にする
          ros_name: /juiz/add
          type: example_interfaces/srv/AddTwoInts   # 省くと Process の型から作る
```

- 取り込んだ Process の引数は Request のフィールド、戻り値は Response のレコード(`{"sum": 3}`)です。相手がいない・答えが来ないときは呼び出しのエラーになります。
- `type` を省いて出すと、Process の型の名前からサービスの型を作ります(`move_to` → `juiz_srvs/srv/MoveTo`、Request は引数、Response は `result` 1 つ)。ROS 2 の側で使うには `juiz idl export-ros2 --services`(`--from-system` でも)で .srv を書き出して colcon でビルドしてください。
- Process の呼び出しが失敗したときは応答を返しません(呼んだ側は待ち時間切れになります)。

ROS 2 の標準メッセージのうち juiz_std に対応するもの(と std_msgs の基本型)の .msg は同梱しているので([ros2_msgs/](ros2_msgs/)、[NOTICE](NOTICE))、ROS 2 を入れていない機械でも出せます。ほかの ROS 2 の型を取り込むときは、ROS 2 の setup.bash を source した環境(`AMENT_PREFIX_PATH`)か、`msg_paths` に .msg を置いてください。

自分で `System` を作る Rust のアプリケーションに組み込むときは、このクレートを git の依存で `default-features = false` にして、`setup()` の前に `juiz_core::register_builtin_cabi_broker(juiz_ros2_broker::broker_entry)` を呼んでください。

conf の `plugins.broker_factories.juiz_ros2_broker` でライブラリ(`libjuiz_ros2_broker.so` など)のあるディレクトリを書いて読むこともできます(組み込みより優先されます)。

## サンプル

[examples/](examples/) に、pip の `juiz-cli` と Python の Process だけで動くサンプルがあります。juiz と ROS 2 の talker / listener、[teleop_twist](https://github.com/OpenJUIZ/teleop_twist) で turtlesim を動かす例、独自型を両向きにやりとりする例です。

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

テストはブローカー共通のスイート(juiz の `brokers/broker_suite`)を git の依存で使い、juiz コマンドと例のプラグインを相手にします。`scripts/test.sh` は `juiz-rev.txt` の rev の juiz を `.juiz/` に取ってきて、このリポジトリと同じ `target/debug` にビルドします(手元の juiz を使うときは `JUIZ_SRC=../juiz scripts/test.sh`)。juiz の rev を変えるときは、`Cargo.toml` の 5 か所の `rev` と `juiz-rev.txt` をそろえてください。テストとスクリプトは `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` にして、同じ網のほかの DDS を拾わないようにします。

ROS 2 そのものと通じるかは、ros:jazzy のコンテナで確かめます([ros2.yml](.github/workflows/ros2.yml))。手元でも、ROS 2 Jazzy を source して次で走らせられます。

```sh
cargo build --example ros2_interop
source /opt/ros/jazzy/setup.bash
scripts/ros2-interop.sh        # Fast DDS と Cyclone DDS で ros2 topic echo / pub、demo の talker / listener、独自型、汎用の型

cargo build --release --example ros2_image_relay
scripts/ros2-image-bench.sh    # 画像・点群の確かめと、720p・4K の往復の時間 (rclpy の中継と比べる)

# examples/ のサンプルを pip の juiz-cli で動かす (demo_nodes_cpp・turtlesim・colcon が要る)
cargo build --release && scripts/package.sh x86_64-unknown-linux-gnu
ARCHIVE=$(ls dist/*.tar.gz) scripts/ros2-examples.sh
```

juiz_msgs の読み取りライブラリの試験は ROS 2 なしでも走ります(本体の CI でも走らせています)。

```sh
python3 ros2/juiz_msgs/test/test_juiz_value.py
g++ -std=c++17 -I ros2/juiz_msgs/include ros2/juiz_msgs/test/test_value.cpp -o test_value && ./test_value
```

rustorb-dds と rustorb-dds-ros2 は crates.io の同じ版(今は 0.4.0)にそろえます。juiz_types・juiz_idl も juiz の git の依存で、rev は juiz_sdk と同じにします(`juiz_idl::ros2::export_ros2` が crates.io に出るまで)。

## 公開

`Cargo.toml` の `version` を上げてマージし、`v<版>` のタグを付けると、[release.yml](.github/workflows/release.yml) が 5 つのターゲットのアーカイブを作り、それぞれ `juiz broker install --from` で入れて使えることを確かめてから、タグのリリースに置きます。crates.io には出しません。

## ライセンス

MIT または Apache-2.0 のどちらか([LICENSE-MIT](LICENSE-MIT)・[LICENSE-APACHE](LICENSE-APACHE))。
