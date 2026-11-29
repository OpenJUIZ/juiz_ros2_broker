//! ROS 2 そのもの (ros2 topic echo / pub、demo_nodes_cpp の talker / listener) との確認に使う juiz のアプリ
//! (scripts/ros2-interop.sh、CI の ros:jazzy のジョブ。ros2-broker.md §5.6・§11)
//!
//! ```sh
//! # 独自型 acme.robot.Status の .msg と、colcon でビルドできる ROS 2 のパッケージを書き出す
//! cargo run --example ros2_interop -- write-msgs <dir>
//! # ROS 2 ブローカーを組み込んだ System を動かす (ROS_DOMAIN_ID のドメイン、<msg_dir> は上で書いたもの)
//! cargo run --example ros2_interop -- run <msg_dir>
//! ```
//!
//! 出す (juiz → ROS): `/chatter` (string → std_msgs/msg/String)、`/cmd_vel` (juiz_std.geometry.Twist →
//! geometry_msgs/msg/Twist)、`/status` (acme.robot.Status → acme_robot_msgs/msg/Status)。200 ms ごとに書く。
//! 取り込む (ROS → juiz): `/ros_chatter` (std_msgs/msg/String)、`/ros_twist` (geometry_msgs/msg/Twist)、
//! `/ros_status` (acme_robot_msgs/msg/Status)。届いた値を `RECV <topic> <JSON>` の行で標準出力に書く。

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

/// acme_robot_msgs の .msg と package.xml・CMakeLists.txt を書く
fn write_msgs(dir: &Path) {
    let ex = juiz_idl::ros2::export_ros2(&acme_status(), &Default::default()).unwrap();
    let pkg = dir.join("acme_robot_msgs");
    std::fs::create_dir_all(pkg.join("msg")).unwrap();
    let mut names = Vec::new();
    for m in ex.messages.iter() {
        let name = m.ros_type.rsplit('/').next().unwrap();
        std::fs::write(pkg.join("msg").join(format!("{name}.msg")), &m.text).unwrap();
        names.push(format!("\"msg/{name}.msg\""));
        println!("{}", m.ros_type);
    }
    std::fs::write(
        pkg.join("package.xml"),
        r#"<?xml version="1.0"?>
<package format="3">
  <name>acme_robot_msgs</name>
  <version>0.0.0</version>
  <description>juiz の型 acme.robot から作った ROS 2 のメッセージ (juiz_ros2_broker の確認用)</description>
  <maintainer email="noreply@example.com">juiz</maintainer>
  <license>MIT OR Apache-2.0</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <buildtool_depend>rosidl_default_generators</buildtool_depend>
  <depend>geometry_msgs</depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
  <export><build_type>ament_cmake</build_type></export>
</package>
"#,
    )
    .unwrap();
    std::fs::write(
        pkg.join("CMakeLists.txt"),
        format!(
            "cmake_minimum_required(VERSION 3.8)\nproject(acme_robot_msgs)\nfind_package(ament_cmake REQUIRED)\n\
             find_package(geometry_msgs REQUIRED)\nfind_package(rosidl_default_generators REQUIRED)\n\
             rosidl_generate_interfaces(${{PROJECT_NAME}} {} DEPENDENCIES geometry_msgs)\nament_package()\n",
            names.join(" ")
        ),
    )
    .unwrap();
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
                "msg_paths": [msg_dir.to_string_lossy()],
                "topics": [
                    { "ros_name": "/ros_chatter", "direction": "from_ros", "type": "std_msgs/msg/String" },
                    { "ros_name": "/ros_twist", "direction": "from_ros", "type": "geometry_msgs/msg/Twist" },
                    { "ros_name": "/ros_status", "direction": "from_ros", "type": "acme_robot_msgs/msg/Status" }
                ]
            }
        } ]
    }))?
    .setup()?
    .run_and_do(|system| {
        let status = TypeSchema::from_data_type(&acme_status()).unwrap();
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
        ];
        let mut publishers = Vec::new();
        {
            let mut cb = system.core_broker().lock_mut()?;
            for (manifest, function) in factories {
                let type_name = manifest.type_name.clone();
                let pf = process_factory_create(manifest, function)?;
                cb.worker_mut().store_mut().processes.register_factory(&type_name, pf)?;
            }
            for (t, topic) in [("say", "chatter"), ("twist", "cmd_vel"), ("status", "status")] {
                let p = cb.worker_mut().create_process_ref(&ProcessManifest::new(t).name(&format!("{t}0")).use_memo(false))?;
                cb.worker_mut().process_publish_topic(p.clone(), TopicManifest::new(topic))?;
                publishers.push(p);
            }
            for (t, topic) in [("recv_chatter", "ros_chatter"), ("recv_twist", "ros_twist"), ("recv_status", "ros_status")] {
                let p = cb.worker_mut().create_process_ref(&ProcessManifest::new(t).name(&format!("{t}0")).use_memo(false))?;
                cb.worker_mut().process_subscribe_topic(p, &"msg".to_owned(), TopicManifest::new(topic))?;
            }
        }
        println!("READY");
        let _ = std::io::stdout().flush();
        for n in 0i64.. {
            for p in publishers.iter() {
                p.lock_mut()?.p_apply("n", jvalue!(n).into())?;
                p.lock()?.execute()?;
            }
            std::thread::sleep(Duration::from_millis(200));
        }
        Ok(())
    })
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
        _ => {
            eprintln!("usage: ros2_interop write-msgs <dir> | run <msg_dir>");
            std::process::exit(2)
        }
    }
}
