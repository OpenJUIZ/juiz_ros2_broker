//! ROS 2 そのもの (ros2 topic echo / pub、demo_nodes_cpp の talker / listener) との確認に使う juiz のアプリ
//! (scripts/ros2-interop.sh、CI の ros:jazzy のジョブ。ros2-broker.md §5.6・§11)
//!
//! ```sh
//! # 独自型 acme.robot.Status の ROS 2 のパッケージを書き出す (juiz idl export-ros2 と同じ)
//! cargo run --example ros2_interop -- write-msgs <dir>
//! # ROS 2 ブローカーを組み込んだ System を動かす (ROS_DOMAIN_ID のドメイン、<msg_dir> は上で書いたもの)
//! cargo run --example ros2_interop -- run <msg_dir>
//! ```
//!
//! 出す (juiz → ROS): `/chatter` (string → std_msgs/msg/String)、`/cmd_vel` (juiz_std.geometry.Twist →
//! geometry_msgs/msg/Twist)、`/status` (acme.robot.Status → acme_robot_msgs/msg/Status)、`/untyped` (型なし →
//! juiz_msgs/msg/Value、generic_value: true)。200 ms ごとに書く。
//! 取り込む (ROS → juiz): `/ros_chatter` (std_msgs/msg/String)、`/ros_twist` (geometry_msgs/msg/Twist)、
//! `/ros_status` (acme_robot_msgs/msg/Status)、`/ros_generic` (juiz_msgs/msg/Value)、`/ros_probe` (型を書かない。
//! 書き手のノードの型記述サービスから取る、§7.7)。届いた値を `RECV <topic> <JSON>` の行で標準出力に書く。
//!
//! service (ros2-broker.md §17): Process `scale0` (型 scale_wheel、acme.robot.Wheel を k 倍) を Process の型から
//! 作る型 `juiz_srvs/srv/ScaleWheel` で `/juiz/scale_wheel` に、Process `add0` (long a + long b) を
//! `example_interfaces/srv/AddTwoInts` で `/juiz/add_two_ints` に出す。ROS 2 の `/add_two_ints`
//! (demo_nodes_cpp の add_two_ints_server) を Process `add_two_ints` として取り込み、1 秒ごとに a=2, b=3 で呼んで
//! `CALL add_two_ints <JSON>` の行を書く。
//!
//! ```sh
//! # DDS の TypeObject (XTypes の TypeLookup) で topic の型が取れるかを見る (ros2-broker.md §7.7 の調べ)
//! cargo run --example ros2_interop -- probe-types /chatter /ros_probe
//! ```

use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::Duration;

use juiz_core::prelude::*;
use juiz_sdk::manifests::TopicManifest;
use juiz_sdk::types::{DataType, TypeSchema};

const ACME: &str = r#"namespace acme.robot;
import idl "juiz_std/geometry.jidl";

enum Mode { IDLE, RUN } = IDLE;

record Wheel {
    double speed = 0.0;
}

record Status {
    string name = "";
    int count = 0;
    long total = 0;
    float ratio = 0.0;
    boolean ok = false;
    bytes blob = "";
    array<Wheel> wheels = [];
    double? limit = null;
    Mode mode = "IDLE";
    juiz_std.geometry.Twist twist = {"linear": {"x": 0.0, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": 0.0}};
}

/** Wheel の速さを k 倍する (ROS 2 の service juiz_srvs/srv/ScaleWheel として出す、ros2-broker.md 17.4) */
process Wheel scale_wheel(Wheel wheel, double k = 1.0);
"#;

fn acme_status() -> DataType {
    let dir = std::env::temp_dir().join(format!("juiz_ros2_interop_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let p = dir.join("acme.jidl");
    std::fs::write(&p, ACME).unwrap();
    let model = juiz_idl::load_files(&[p]).expect("acme.jidl");
    model.get_type("acme.robot.Status").unwrap().clone()
}

fn twist() -> DataType {
    let model = juiz_idl::load_files(&["juiz_std/geometry.jidl"]).unwrap();
    model.get_type("juiz_std.geometry.Twist").unwrap().clone()
}

fn acme_wheel() -> DataType {
    let dir = std::env::temp_dir().join(format!("juiz_ros2_interop_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let p = dir.join("acme.jidl");
    std::fs::write(&p, ACME).unwrap();
    let model = juiz_idl::load_files(&[p]).expect("acme.jidl");
    model.get_type("acme.robot.Wheel").unwrap().clone()
}

/// acme_robot_msgs のパッケージと、Process の型 scale_wheel の service の型のパッケージ juiz_srvs を
/// `juiz idl export-ros2 --services` と同じ道 (juiz_idl::cli) で書く (ros2-broker.md §7.9・§17.4)
fn write_msgs(dir: &Path) {
    let src = std::env::temp_dir().join(format!("juiz_ros2_interop_{}", std::process::id()));
    std::fs::create_dir_all(&src).unwrap();
    let jidl = src.join("acme.jidl");
    std::fs::write(&jidl, ACME).unwrap();
    use clap::Parser;
    #[derive(Parser)]
    struct Cli {
        #[command(flatten)]
        args: juiz_idl::cli::IdlArgs,
    }
    let cli = Cli::try_parse_from([
        "juiz-idl".as_ref(),
        "export-ros2".as_ref(),
        jidl.as_os_str(),
        "-t".as_ref(),
        "acme.robot.Status".as_ref(),
        "--services".as_ref(),
        "--license".as_ref(),
        "MIT OR Apache-2.0".as_ref(),
        "-o".as_ref(),
        dir.as_os_str(),
    ])
    .unwrap();
    juiz_idl::cli::run(&cli.args).unwrap();
}

fn recv(topic: &str, args: CapsuleMap) -> JuizResult<Capsule> {
    let v = args.get("msg")?.lock_as_value(|v| v.clone())?;
    let mut out = std::io::stdout().lock();
    let _ = writeln!(out, "RECV {topic} {v}");
    let _ = out.flush();
    Ok(jvalue!(null).into())
}

fn recv_chatter(args: CapsuleMap) -> JuizResult<Capsule> {
    recv("ros_chatter", args)
}

fn recv_twist(args: CapsuleMap) -> JuizResult<Capsule> {
    recv("ros_twist", args)
}

fn recv_status(args: CapsuleMap) -> JuizResult<Capsule> {
    recv("ros_status", args)
}

fn recv_generic(args: CapsuleMap) -> JuizResult<Capsule> {
    recv("ros_generic", args)
}

fn recv_probe(args: CapsuleMap) -> JuizResult<Capsule> {
    recv("ros_probe", args)
}

/// 型の無い Topic (汎用の型 juiz_msgs/msg/Value で出る、ros2-broker.md §8)
fn make_untyped(a: CapsuleMap) -> JuizResult<Capsule> {
    let n = a.get("n")?.lock_as_value(|v| v.as_i64().unwrap_or(0))?;
    Ok(jvalue!({"n": n, "tags": ["juiz", "generic"]}).into())
}

fn scale_wheel(a: CapsuleMap) -> JuizResult<Capsule> {
    let speed = a.get("wheel")?.lock_as_value(|v| v["speed"].as_f64().unwrap_or(0.0))?;
    let k = a.get("k")?.lock_as_value(|v| v.as_f64().unwrap_or(1.0))?;
    Ok(jvalue!({"speed": speed * k}).into())
}

fn add(a: CapsuleMap) -> JuizResult<Capsule> {
    let x = a.get("a")?.lock_as_value(|v| v.as_i64().unwrap_or(0))?;
    let y = a.get("b")?.lock_as_value(|v| v.as_i64().unwrap_or(0))?;
    Ok(jvalue!(x + y).into())
}

fn say(a: CapsuleMap) -> JuizResult<Capsule> {
    let n = a.get("n")?.lock_as_value(|v| v.as_i64().unwrap_or(0))?;
    Ok(jvalue!(format!("juiz says {n}")).into())
}

fn make_twist(a: CapsuleMap) -> JuizResult<Capsule> {
    let n = a.get("n")?.lock_as_value(|v| v.as_i64().unwrap_or(0))?;
    Ok(jvalue!({"linear": {"x": n as f64 * 0.5, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": 0.25}}).into())
}

fn make_status(a: CapsuleMap) -> JuizResult<Capsule> {
    let n = a.get("n")?.lock_as_value(|v| v.as_i64().unwrap_or(0))?;
    Ok(jvalue!({
        "name": "juiz", "count": n, "total": 1i64 << 40, "ratio": 0.5, "ok": true,
        "blob": "AQID", "wheels": [{"speed": 1.0}, {"speed": 2.0}], "limit": 3.5, "mode": "RUN",
        "twist": {"linear": {"x": 1.0, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": 0.0}}
    }).into())
}

fn run(msg_dir: PathBuf) -> JuizResult<()> {
    juiz_core::register_builtin_cabi_broker(juiz_ros2_broker::broker_entry);
    let domain = std::env::var("ROS_DOMAIN_ID").ok().and_then(|d| d.parse::<u32>().ok()).unwrap_or(0);
    System::new(jvalue!({
        "name": "ros2_interop",
        "option": { "http_broker": { "start": false } },
        "brokers": [ {
            "type_name": "ros2", "name": format!("interop:{domain}"),
            "ros2": {
                "node_name": "juiz_interop",
                "generic_value": true,
                "msg_paths": [msg_dir.to_string_lossy()],
                "topics": [
                    { "ros_name": "/ros_chatter", "direction": "from_ros", "type": "std_msgs/msg/String" },
                    { "ros_name": "/ros_twist", "direction": "from_ros", "type": "geometry_msgs/msg/Twist" },
                    { "ros_name": "/ros_status", "direction": "from_ros", "type": "acme_robot_msgs/msg/Status" },
                    { "ros_name": "/ros_generic", "direction": "from_ros", "type": "juiz_msgs/msg/Value" },
                    // 型を書かない: 書き手のノードの型記述サービスから取る (§7.7)
                    { "ros_name": "/ros_probe", "direction": "from_ros" }
                ],
                // service と Process (§17)
                "services": [
                    { "juiz": "scale0", "ros_name": "/juiz/scale_wheel" },
                    { "juiz": "add0", "ros_name": "/juiz/add_two_ints", "type": "example_interfaces/srv/AddTwoInts" },
                    { "ros_name": "/add_two_ints", "direction": "from_ros", "type": "example_interfaces/srv/AddTwoInts",
                      "timeout_ms": 2000 }
                ]
            }
        } ]
    }))?
    .setup()?
    .run_and_do(|system| {
        let status = TypeSchema::from_data_type(&acme_status()).unwrap();
        let wheel = TypeSchema::from_data_type(&acme_wheel()).unwrap();
        let long = TypeSchema::from_data_type(&DataType::Long).unwrap();
        let double = TypeSchema::from_data_type(&DataType::Double).unwrap();
        let factories: Vec<(ProcessManifest, fn(CapsuleMap) -> JuizResult<Capsule>)> = vec![
            (
                ProcessManifest::new("say").use_memo(false).add_int_arg("n", "", 0)
                    .set_output_schema(Some(TypeSchema::from_data_type(&DataType::String).unwrap()))?,
                say,
            ),
            (
                ProcessManifest::new("twist").use_memo(false).add_int_arg("n", "", 0)
                    .set_output_schema(Some(TypeSchema::from_data_type(&twist()).unwrap()))?,
                make_twist,
            ),
            (ProcessManifest::new("status").use_memo(false).add_int_arg("n", "", 0).set_output_schema(Some(status))?, make_status),
            (ProcessManifest::new("recv_chatter").use_memo(false).add_object_arg("msg", "", jvalue!({})), recv_chatter),
            (ProcessManifest::new("recv_twist").use_memo(false).add_object_arg("msg", "", jvalue!({})), recv_twist),
            (ProcessManifest::new("recv_status").use_memo(false).add_object_arg("msg", "", jvalue!({})), recv_status),
            (ProcessManifest::new("recv_generic").use_memo(false).add_object_arg("msg", "", jvalue!({})), recv_generic),
            (ProcessManifest::new("recv_probe").use_memo(false).add_object_arg("msg", "", jvalue!({})), recv_probe),
            (ProcessManifest::new("untyped").use_memo(false).add_int_arg("n", "", 0), make_untyped),
            (
                ProcessManifest::new("scale_wheel")
                    .use_memo(false)
                    .add_typed_arg("wheel", "", wheel.clone(), jvalue!({"speed": 0.0}))?
                    .add_typed_arg("k", "", double, jvalue!(1.0))?
                    .set_output_schema(Some(wheel))?,
                scale_wheel,
            ),
            (
                ProcessManifest::new("add")
                    .use_memo(false)
                    .add_typed_arg("a", "", long.clone(), jvalue!(0))?
                    .add_typed_arg("b", "", long.clone(), jvalue!(0))?
                    .set_output_schema(Some(long))?,
                add,
            ),
        ];
        let mut publishers = Vec::new();
        {
            let mut cb = system.core_broker().lock_mut()?;
            for (manifest, function) in factories {
                let type_name = manifest.type_name.clone();
                let pf = process_factory_create(manifest, function)?;
                cb.worker_mut().store_mut().processes.register_factory(&type_name, pf)?;
            }
            for (t, topic) in [("say", "chatter"), ("twist", "cmd_vel"), ("status", "status"), ("untyped", "untyped")] {
                let p = cb.worker_mut().create_process_ref(&ProcessManifest::new(t).name(&format!("{t}0")).use_memo(false))?;
                cb.worker_mut().process_publish_topic(p.clone(), TopicManifest::new(topic))?;
                publishers.push(p);
            }
            // ROS 2 の service として出す (§17.3)
            cb.worker_mut().create_process_ref(&ProcessManifest::new("scale_wheel").name("scale0").use_memo(false))?;
            cb.worker_mut().create_process_ref(&ProcessManifest::new("add").name("add0").use_memo(false))?;
            for (t, topic) in [
                ("recv_chatter", "ros_chatter"),
                ("recv_twist", "ros_twist"),
                ("recv_status", "ros_status"),
                ("recv_generic", "ros_generic"),
                // 型が取れるまで Topic は無いが、subscribe 側は先に作っておける (取り込まれたらつながる)
                ("recv_probe", "ros_probe"),
            ] {
                let p = cb.worker_mut().create_process_ref(&ProcessManifest::new(t).name(&format!("{t}0")).use_memo(false))?;
                cb.worker_mut().process_subscribe_topic(p, &"msg".to_owned(), TopicManifest::new(topic))?;
            }
        }
        println!("READY");
        let _ = std::io::stdout().flush();
        // 取り込んだ ROS 2 の service (§17.2) を 1 秒ごとに呼ぶ。相手を待つあいだ Topic を止めないよう別のスレッドで
        // .srv (example_interfaces) が見つからなければ Process はできない (ブローカーの warn のログ)
        let caller = {
            let cb = system.core_broker().lock()?;
            match cb.process_list(false, None)?.into_iter().find(|id| id.name == "add_two_ints") {
                Some(id) => Some(cb.worker().store().processes.get(&id.to_string())?.clone()),
                None => {
                    println!("CALL add_two_ints is not made from the ROS 2 service");
                    None
                }
            }
        };
        std::thread::scope(|s| -> JuizResult<()> {
            let caller = caller.as_ref();
            s.spawn(move || while let Some(caller) = caller {
                let r = jvalue!({"a": 2, "b": 3})
                    .try_into()
                    .and_then(|args: CapsuleMap| caller.lock()?.call(args))
                    .and_then(|c| c.lock_as_value(|v| v.clone()));
                let mut out = std::io::stdout().lock();
                let _ = match r {
                    Ok(v) => writeln!(out, "CALL add_two_ints {v}"),
                    Err(e) => writeln!(out, "CALL add_two_ints failed: {e}"),
                };
                let _ = out.flush();
                drop(out);
                std::thread::sleep(Duration::from_secs(1));
            });
            for n in 0i64.. {
                for p in publishers.iter() {
                    p.lock_mut()?.p_apply("n", jvalue!(n).into())?;
                    p.lock()?.execute()?;
                }
                std::thread::sleep(Duration::from_millis(200));
            }
            Ok(())
        })
    })
}

/// DDS の TypeObject (DDS-XTypes の TypeLookup、TypeInformation) で topic の型が取れるかを見る (§7.7 の調べ)。
/// `TYPEOBJECT <topic> yes <DDS の型の名前>` か `TYPEOBJECT <topic> no` と、書き手の型と USER_DATA の型ハッシュを書く
fn probe_types(topics: &[String]) {
    let domain = std::env::var("ROS_DOMAIN_ID").ok().and_then(|d| d.parse::<u32>().ok()).unwrap_or(0);
    let dp = rustorb_dds::DomainParticipant::new(domain).expect("a participant");
    for topic in topics {
        let dds = format!("rt{topic}");
        let ty = dp.discover_topic_type(&dds, Duration::from_secs(10)).expect("discover_topic_type");
        for w in dp.discovered_publications(Some(&dds)) {
            let hash = rustorb_dds_ros2::UserData::parse(&w.user_data).type_hash();
            println!("WRITER {topic} {} {}", w.type_name, hash.map(|h| h.to_string()).unwrap_or_else(|| "-".to_owned()));
        }
        // discover_topic_type は読み手の TypeInformation も使うので、読み手も書いておく
        for r in dp.discovered_subscriptions(Some(&dds)) {
            println!("READER {topic} {}", r.type_name);
        }
        match ty {
            Some(t) => println!("TYPEOBJECT {topic} yes {}", t.get_name()),
            None => println!("TYPEOBJECT {topic} no"),
        }
    }
}

fn main() -> JuizResult<()> {
    let _ = juiz_core::env_logger::try_init();
    let args: Vec<String> = std::env::args().collect();
    match args.get(1).map(String::as_str) {
        Some("write-msgs") => {
            write_msgs(Path::new(args.get(2).map(String::as_str).unwrap_or(".")));
            Ok(())
        }
        Some("run") => run(PathBuf::from(args.get(2).map(String::as_str).unwrap_or("."))),
        Some("probe-types") => {
            probe_types(&args[2..]);
            Ok(())
        }
        _ => {
            eprintln!("usage: ros2_interop write-msgs <dir> | run <msg_dir> | probe-types <topic>...");
            std::process::exit(2)
        }
    }
}
