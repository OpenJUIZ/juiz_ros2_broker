# サンプル

ROS 2 ブローカーで juiz と ROS 2 をつなぐサンプルです。どれも pip の `juiz-cli` と Python の Process だけで動き、Rust のツールチェーンは要りません(このディレクトリの `.rs` は開発用の確かめのアプリで、サンプルではありません)。

| サンプル | 中身 |
|---|---|
| [talker_listener](talker_listener/) | juiz の talker → ROS 2 の listener、ROS 2 の talker → juiz の listener |
| [turtlesim](turtlesim/) | [teleop_twist](https://github.com/OpenJUIZ/teleop_twist) の画面で ROS 2 の turtlesim の亀を動かす(形の違う型を Process で変える) |
| [custom_types](custom_types/) | juiz の独自型を rclpy で読む、ROS 2 の独自型を juiz で読む |

CI(`.github/workflows/ros2.yml` の examples)が、ROS 2 Jazzy の上で 3 つとも [scripts/ros2-examples.sh](../scripts/ros2-examples.sh) で動かして確かめています。

## 準備

```sh
pip install "juiz-cli>=0.6.1"
juiz broker install ros2
```

ROS 2(Jazzy で確かめています)を入れた端末で、`source /opt/ros/jazzy/setup.bash` してから ROS 2 の側を動かします。juiz の側は ROS 2 を入れていない機械でも動きます(同じネットワークの同じドメインにいれば通じます)。ブローカーの名前 `<instance>:<domain_id>` の `domain_id` は、ROS 2 の側の `ROS_DOMAIN_ID`(既定 0)とそろえてください。

## talker_listener

juiz → ROS 2:

```sh
cd talker_listener
juiz -f talker.conf -d                  # Process talker0 が 1 秒ごとに文字列を Topic chatter に出す
ros2 run demo_nodes_cpp listener        # 別の端末で
# => [INFO] [listener]: I heard: [Hello from juiz: 12:34:56]
```

ROS 2 → juiz:

```sh
juiz -f listener.conf -d                # ROS 2 の /chatter を Topic chatter として取り込み、listener0 が表示する
ros2 run demo_nodes_cpp talker          # 別の端末で
# juiz の端末に => I heard: [Hello World: 1]
```

- 出すほうは何も書かなくても、型の付いた Topic(`chatter` は戻り値が `-> str` の Process が出すので `string`)が同じ名前の ROS 2 の topic になります。`string` は `std_msgs/msg/String` です。
- 取り込むほうは `ros2.topics` に `ros_name`・`type` を書きます。`std_msgs/msg/String` は `{"data": "…"}` のレコードとして届きます。
- Python の `-> str` などの基本型の戻り値に型が付くのは juiz 0.6.1 からです。0.6.0 では、その Topic は型なしなので ROS 2 に出ません。

## turtlesim

teleop_twist は `juiz_std.geometry.Twist2D` を Topic `cmd_vel` に出しますが、turtlesim が受けるのは `geometry_msgs/msg/Twist`(juiz の `juiz_std.geometry.Twist`)です。形が違うので、Python の Process `twist2d_to_twist` で変えてから ROS 2 に出します。

```text
teleop_twist --cmd_vel (Twist2D)--> convert0 --turtle_cmd_vel (Twist)--> ROS 2 ブローカー --> /turtle1/cmd_vel --> turtlesim
```

```sh
cd turtlesim
juiz idl -g python -o gen juiz_std/geometry.jidl         # Twist2D・Twist の Python の型 (gen/)
ros2 run turtlesim turtlesim_node                        # 端末 1
juiz run teleop_twist-0.1.2.juizapp --depend mobile_sim=none   # 端末 2。mobile_sim にはつながない
juiz -f bridge.conf -d                                   # 端末 3。teleop_twist を副系にしてつなぐ
```

ブラウザで http://localhost:8002/ を開き、W・A・S・D(かゲームパッド)で亀が動きます。teleop_twist の `.juizapp` は [Releases](https://github.com/OpenJUIZ/teleop_twist/releases) から取ってきます。

- `bridge.conf` は `export: listed` にして、`topics` に書いた `turtle_cmd_vel` だけを `/turtle1/cmd_vel` として出します(teleop_twist の `cmd_vel` は ROS 2 に出しません)。
- teleop_twist は名前の登録(ネーミングサービス)で見つけてつなぎます(`subsystems` の `type_name: name`)。先に teleop_twist を起動しておいてください。
- teleop_twist の速度は既定で前 0.25 m/s・回転 0.5 rad/s(倍率 0.5)です。画面の倍率か `app/app.conf` の `max_velocity` で変えられます。

## custom_types

juiz の独自型 `demo.robot.BatteryState`([types/robot.jidl](custom_types/types/robot.jidl))を ROS 2 の `/battery` に出して rclpy の型付きのノードで読み、ROS 2 の独自型 `alarm_msgs/msg/Alarm`([ros2_ws/src/alarm_msgs](custom_types/ros2_ws/src/alarm_msgs/))を rclpy のノードが `/alarm` に書いて juiz の Process で読みます。

```sh
cd custom_types
# juiz の側の型: ROS 2 の Alarm.msg を JIDL に取り込み (idl/)、両方の型を Python にする (gen/)
juiz idl import-ros2 ros2_ws/src/alarm_msgs/msg/Alarm.msg -o idl
juiz idl -I idl -g python -o gen types/robot.jidl idl/ros2/alarm_msgs/msg/Alarm.jidl
# ROS 2 の側の型: juiz の型を ROS 2 のパッケージ demo_robot_msgs に書き出し、alarm_msgs と一緒にビルドする
juiz idl export-ros2 types/robot.jidl -o ros2_ws/src
(cd ros2_ws && colcon build)

juiz -f custom_types.conf -d                    # 端末 1
source ros2_ws/install/setup.bash               # 端末 2・3 で
python3 ros2/battery_listener.py                # 端末 2 => [battery_listener]: battery0: 12.32 V, 82.3 % (charging)
python3 ros2/alarm_talker.py                    # 端末 3。juiz の端末に => alarm: [INFO] alarm 0 from ROS 2 at (0.0, 1.0, 0.0)
```

- juiz → ROS 2: `demo.robot.BatteryState` は名前の規則で `demo_robot_msgs/msg/BatteryState` になります。`juiz idl export-ros2` で書き出したパッケージは、ブローカーの出す型と同じ型(型ハッシュ RIHS01 も同じ)なので、rclpy の型付きのコードで読めます。juiz の型を変えたら、書き出し直してビルドし直してください。
- ROS 2 → juiz: conf の `msg_paths` で `Alarm.msg` の場所を教えます。Jazzy 以降なら、`msg_paths` も `type` も書かずに、書き手のノードの型記述サービスから型を取ることもできます。juiz の Process の引数の型は、`juiz idl import-ros2` で同じ `.msg` から作った `ros2.alarm_msgs.msg.Alarm` です(同じ指紋になるので、そのままつながります)。
- `geometry_msgs/Point` は juiz_std の `juiz_std.geometry.Point3D` に置き換わります。
