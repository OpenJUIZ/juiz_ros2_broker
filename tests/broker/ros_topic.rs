//! ROS 2 の Topic の層のテスト (ros2-broker.md §5〜§9、OpenJUIZ/juiz#669)
//!
//! ROS 2 は使わない。テストの中で rustorb-dds-ros2 の participant (ROS 2 のノードと同じものを DDS に出す) を
//! もう 1 つ作り、ROS 2 の側の書き手・読み手にする。ROS 2 そのもの (Fast DDS・Cyclone DDS) との確認は
//! CI の ros:jazzy のジョブ (.github/workflows/ros2.yml)。
//!
//! - 出す: 型付きの Topic が `rt/<topic>` に出る。基本型は std_msgs、juiz_std は標準メッセージ、独自型は
//!   `<ns>_msgs/msg/<Name>`。書き手の USER_DATA に `juiz=<System の UUID>;` と ROS 2 の型ハッシュ
//! - 取り込む: conf に並べた ROS 2 の topic が juiz の Topic になり、型が型の登録所に載る。値が subscribe 側に届く
//! - 二重配送: juiz の印のある書き手の標本は取り込まない。direction: both の Topic で自分の書いたものを受け直さない

use std::collections::HashMap;
use std::sync::Mutex;
use std::time::{Duration, Instant};

use crate::common::*;
use juiz_core::env_logger;
use juiz_core::prelude::*;
use juiz_sdk::manifests::TopicManifest;
use juiz_sdk::types::{DataType, RecordField, RecordType, TypeSchema};
use rustorb_dds::ParticipantConfig;
use rustorb_dds_ros2::{QosProfile, RosParticipant, TypeLibrary, UserData, Value as RosValue};

/// テストの ROS 2 の側 (ROS 2 のノードの代わり)
struct RosSide {
    _participant: RosParticipant,
    node: rustorb_dds_ros2::Node,
    library: TypeLibrary,
}

impl RosSide {
    fn new(extra_types: &[(&str, &str)]) -> RosSide {
        let participant = RosParticipant::with_config(ParticipantConfig::localhost(TEST_DOMAIN)).unwrap();
        let node = participant.create_node("/", "tester").unwrap();
        let mut library = TypeLibrary::new();
        library.add_text("std_msgs/msg/String", "string data\n").unwrap();
        library.add_text("geometry_msgs/msg/Vector3", "float64 x\nfloat64 y\nfloat64 z\n").unwrap();
        library.add_text("geometry_msgs/msg/Twist", "Vector3 linear\nVector3 angular\n").unwrap();
        for (n, t) in extra_types {
            library.add_text(n, t).unwrap();
        }
        RosSide { _participant: participant, node, library }
    }
}

fn pose2d() -> TypeSchema {
    TypeSchema::from_data_type(&DataType::Record(
        RecordType::new("robot.geometry", "Pose2D")
            .field(RecordField::new("x", DataType::Double))
            .field(RecordField::new("y", DataType::Double)),
    ))
    .unwrap()
}

fn twist() -> TypeSchema {
    let model = juiz_idl::load_files(&["juiz_std/geometry.jidl"]).unwrap();
    TypeSchema::from_data_type(model.get_type("juiz_std.geometry.Twist").unwrap()).unwrap()
}

static RECEIVED: Mutex<Vec<(String, Value)>> = Mutex::new(Vec::new());

fn received(name: &str) -> Vec<Value> {
    RECEIVED.lock().unwrap().iter().filter(|(n, _)| n == name).map(|(_, v)| v.clone()).collect()
}

fn register_factories(system: &System, factories: Vec<(ProcessManifest, fn(CapsuleMap) -> JuizResult<Capsule>)>) -> JuizResult<()> {
    let mut cb = system.core_broker().lock_mut()?;
    for (manifest, function) in factories {
        let type_name = manifest.type_name.clone();
        let pf = process_factory_create(manifest, function)?;
        cb.worker_mut().store_mut().processes.register_factory(&type_name, pf)?;
    }
    Ok(())
}

fn create(system: &System, type_name: &str, name: &str) -> JuizResult<ProcessPtr> {
    system
        .core_broker()
        .lock_mut()?
        .worker_mut()
        .create_process_ref(&ProcessManifest::new(type_name).name(name).use_memo(false))
}

fn publish(system: &System, p: &ProcessPtr, topic: &str) -> JuizResult<()> {
    system.core_broker().lock_mut()?.worker_mut().process_publish_topic(p.clone(), TopicManifest::new(topic))
}

fn subscribe(system: &System, p: &ProcessPtr, arg: &str, topic: &str) -> JuizResult<()> {
    system
        .core_broker()
        .lock_mut()?
        .worker_mut()
        .process_subscribe_topic(p.clone(), &arg.to_owned(), TopicManifest::new(topic))
}

fn wait_for(what: &str, mut f: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(20);
    while !f() {
        assert!(Instant::now() < deadline, "timeout waiting for {what}");
        std::thread::sleep(Duration::from_millis(50));
    }
}

fn say(args: CapsuleMap) -> JuizResult<Capsule> {
    let text = args.get("text")?.lock_as_value(|v| v.as_str().unwrap_or("").to_owned())?;
    Ok(jvalue!(text).into())
}

fn make_pose(args: CapsuleMap) -> JuizResult<Capsule> {
    let x = args.get("x")?.lock_as_value(|v| v.as_f64().unwrap_or(0.0))?;
    Ok(jvalue!({ "x": x, "y": 2.0 }).into())
}

fn make_twist(args: CapsuleMap) -> JuizResult<Capsule> {
    let x = args.get("x")?.lock_as_value(|v| v.as_f64().unwrap_or(0.0))?;
    Ok(jvalue!({ "linear": { "x": x, "y": 0.0, "z": 0.0 }, "angular": { "x": 0.0, "y": 0.0, "z": 0.5 } }).into())
}

fn record(name: &'static str) -> impl Fn(CapsuleMap) -> JuizResult<Capsule> {
    move |args: CapsuleMap| {
        let v = args.get("msg")?.lock_as_value(|v| v.clone())?;
        RECEIVED.lock().unwrap().push((name.to_owned(), v));
        Ok(jvalue!(null).into())
    }
}

fn record_chatter(args: CapsuleMap) -> JuizResult<Capsule> {
    record("chatter_in")(args)
}

fn record_twist(args: CapsuleMap) -> JuizResult<Capsule> {
    record("twist_in")(args)
}

fn record_loop(args: CapsuleMap) -> JuizResult<Capsule> {
    record("loop")(args)
}

/// ROS の側で読んだもの。来るまで juiz の Process を実行し続ける
fn read_until(sub: &rustorb_dds_ros2::RosSubscription, mut kick: impl FnMut()) -> RosValue {
    let mut got = None;
    wait_for(&format!("a message on {}", sub.topic()), || {
        kick();
        if let Some((v, _)) = sub.take().unwrap().into_iter().next() {
            got = Some(v);
        }
        got.is_some()
    });
    got.unwrap()
}

/// 出す: 基本型・独自型・juiz_std の型の Topic が ROS 2 の topic になる
#[test]
fn exports_typed_topics() -> JuizResult<()> {
    let _ = env_logger::try_init();
    register();
    let name = test_name(8700);
    System::new(jvalue!({
        "name": "ros2_topic_export",
        "option": { "http_broker": { "start": false } },
        "brokers": [ {
            "type_name": "ros2", "name": name,
            "ros2": {
                "node_name": "juiz_export_test",
                "topics": [ { "juiz": "pose", "ros_name": "/robot/pose" } ]
            }
        } ]
    }))?
    .setup()?
    .run_and_do_once(|system| {
        register_processes(system)?;
        let talker = create(system, "rt_say", "talker0")?;
        publish(system, &talker, "chatter")?;
        let pose = create(system, "rt_make_pose", "pose0")?;
        publish(system, &pose, "pose")?;
        let tw = create(system, "rt_make_twist", "twist0")?;
        publish(system, &tw, "cmd_vel")?;
        // 型の無い Topic は出さない
        let untyped = create(system, "rt_make_untyped", "untyped0")?;
        publish(system, &untyped, "untyped")?;

        // 独自型の ROS の型は juiz_idl の export_ros2 で作ったものと同じ
        let ex = juiz_idl::ros2::export_ros2(&pose2d().data_type().unwrap(), &Default::default()).unwrap();
        assert_eq!(ex.ros_type, "robot_geometry_msgs/msg/Pose2D");
        let texts: Vec<(&str, &str)> = ex.messages.iter().map(|m| (m.ros_type.as_str(), m.text.as_str())).collect();
        let ros = RosSide::new(&texts);

        let string = ros.library.message("std_msgs/msg/String").unwrap();
        let sub = ros.node.create_subscription("/chatter", &string, &QosProfile::DEFAULT, &UserData::new()).unwrap();
        talker.lock_mut()?.p_apply("text", jvalue!("hello").into())?;
        let v = read_until(&sub, || {
            let _ = talker.lock().unwrap().execute();
        });
        assert_eq!(v, RosValue::Struct(vec![("data".into(), RosValue::String("hello".into()))]));

        let pose_type = ros.library.message("robot_geometry_msgs/msg/Pose2D").unwrap();
        let sub = ros.node.create_subscription("/robot/pose", &pose_type, &QosProfile::DEFAULT, &UserData::new()).unwrap();
        pose.lock_mut()?.p_apply("x", jvalue!(1.5).into())?;
        let v = read_until(&sub, || {
            let _ = pose.lock().unwrap().execute();
        });
        assert_eq!(v.get("x"), Some(&RosValue::Float(1.5)));
        assert_eq!(v.get("y"), Some(&RosValue::Float(2.0)));

        let twist_type = ros.library.message("geometry_msgs/msg/Twist").unwrap();
        let sub = ros.node.create_subscription("/cmd_vel", &twist_type, &QosProfile::DEFAULT, &UserData::new()).unwrap();
        tw.lock_mut()?.p_apply("x", jvalue!(0.25).into())?;
        let v = read_until(&sub, || {
            let _ = tw.lock().unwrap().execute();
        });
        assert_eq!(v.get("linear").and_then(|l| l.get("x")), Some(&RosValue::Float(0.25)));
        assert_eq!(v.get("angular").and_then(|l| l.get("z")), Some(&RosValue::Float(0.5)));

        // 書き手の USER_DATA: ROS 2 の型ハッシュと juiz の印 (§9.2)
        let uuid = system.core_broker().lock()?.worker().system_uuid().to_string();
        let writers = ros._participant.participant().discovered_publications(Some("rt/cmd_vel"));
        assert_eq!(writers.len(), 1, "{writers:?}");
        let ud = UserData::parse(&writers[0].user_data);
        assert_eq!(ud.get("juiz"), Some(uuid.as_str()));
        assert_eq!(ud.type_hash(), Some(twist_type.type_hash()));
        assert_eq!(writers[0].type_name, "geometry_msgs::msg::dds_::Twist_");
        assert!(ros._participant.participant().discovered_publications(Some("rt/untyped")).is_empty());
        Ok(())
    })
}

fn register_processes(system: &System) -> JuizResult<()> {
    register_factories(
        system,
        vec![
            (
                ProcessManifest::new("rt_say")
                    .use_memo(false)
                    .add_string_arg("text", "", "")
                    .set_output_schema(Some(TypeSchema::from_data_type(&DataType::String).unwrap()))?,
                say,
            ),
            (
                ProcessManifest::new("rt_make_pose")
                    .use_memo(false)
                    .add_float_arg("x", "", 0.0)
                    .set_output_schema(Some(pose2d()))?,
                make_pose,
            ),
            (ProcessManifest::new("rt_make_untyped").use_memo(false).add_float_arg("x", "", 0.0), make_pose),
            (
                ProcessManifest::new("rt_make_twist")
                    .use_memo(false)
                    .add_float_arg("x", "", 0.0)
                    .set_output_schema(Some(twist()))?,
                make_twist,
            ),
        ],
    )
}

/// 取り込む: conf に並べた ROS 2 の topic が juiz の Topic になり、値が届く。juiz の印のある書き手は取り込まない
#[test]
fn imports_listed_topics() -> JuizResult<()> {
    let _ = env_logger::try_init();
    register();
    let name = test_name(8701);
    System::new(jvalue!({
        "name": "ros2_topic_import",
        "option": { "http_broker": { "start": false } },
        "brokers": [ {
            "type_name": "ros2", "name": name,
            "ros2": {
                "export": "listed",
                "topics": [
                    { "ros_name": "/chatter_in", "direction": "from_ros", "type": "std_msgs/msg/String" },
                    { "juiz": "twist_in", "ros_name": "/turtle1/cmd_vel", "direction": "from_ros", "type": "geometry_msgs/Twist" },
                    { "ros_name": "/nothing", "direction": "from_ros", "type": "no_msgs/msg/Nothing" }
                ]
            }
        } ]
    }))?
    .setup()?
    .run_and_do_once(|system| {
        // 取り込んだ Topic が作られ、型が型の登録所に載る。型の見つからない topic は取り込まない
        let twist_schema = {
            let cb = system.core_broker().lock()?;
            assert!(cb.worker().store().topics.contains_key("chatter_in"));
            assert!(cb.worker().store().topics.contains_key("twist_in"));
            assert!(!cb.worker().store().topics.contains_key("nothing"));
            let types = cb.type_list()?;
            let s = types.iter().find(|t| t.name == "ros2.std_msgs.msg.String").expect("String is registered");
            assert_eq!(s.used_by, vec!["topic:chatter_in".to_owned()]);
            let t = types.iter().find(|t| t.name == "juiz_std.geometry.Twist").expect("Twist is juiz_std");
            assert!(t.used_by.contains(&"topic:twist_in".to_owned()), "{:?}", t.used_by);
            twist()
        };
        register_factories(
            system,
            vec![
                (
                    ProcessManifest::new("rt_record_chatter").use_memo(false).add_typed_arg(
                        "msg",
                        "",
                        TypeSchema::from_data_type(&juiz_idl::ros2::import_message("std_msgs/msg/String", &string_options()).unwrap()).unwrap(),
                        jvalue!({"data": ""}),
                    )?,
                    record_chatter,
                ),
                (
                    ProcessManifest::new("rt_record_twist").use_memo(false).add_typed_arg("msg", "", twist_schema, jvalue!({}))?,
                    record_twist,
                ),
            ],
        )?;
        let l1 = create(system, "rt_record_chatter", "listener0")?;
        subscribe(system, &l1, "msg", "chatter_in")?;
        let l2 = create(system, "rt_record_twist", "listener1")?;
        subscribe(system, &l2, "msg", "twist_in")?;

        let ros = RosSide::new(&[]);
        let string = ros.library.message("std_msgs/msg/String").unwrap();
        // juiz の印のある書き手 (ほかの juiz) の標本は取り込まない (§9.2)
        let mut juiz_mark = UserData::new();
        juiz_mark.set("juiz", "00000000-0000-0000-0000-000000000000");
        let other_juiz = ros.node.create_publisher("/chatter_in", &string, &QosProfile::DEFAULT, &juiz_mark).unwrap();
        let ros_pub = ros.node.create_publisher("/chatter_in", &string, &QosProfile::DEFAULT, &UserData::new()).unwrap();
        let msg = |s: &str| RosValue::Struct(vec![("data".into(), RosValue::String(s.into()))]);
        wait_for("the value from ROS 2", || {
            other_juiz.publish(&msg("from juiz")).unwrap();
            ros_pub.publish(&msg("hi")).unwrap();
            !received("chatter_in").is_empty()
        });
        let got = received("chatter_in");
        assert!(got.iter().all(|v| v == &jvalue!({"data": "hi"})), "{got:?}");

        let twist_type = ros.library.message("geometry_msgs/msg/Twist").unwrap();
        let twist_pub = ros.node.create_publisher("/turtle1/cmd_vel", &twist_type, &QosProfile::DEFAULT, &UserData::new()).unwrap();
        let v = RosValue::Struct(vec![(
            "linear".into(),
            RosValue::Struct(vec![("x".into(), RosValue::Float(2.0))]),
        )]);
        wait_for("the twist from ROS 2", || {
            twist_pub.publish(&v).unwrap();
            !received("twist_in").is_empty()
        });
        assert_eq!(
            received("twist_in")[0],
            jvalue!({"linear": {"x": 2.0, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": 0.0}})
        );
        // 出さない (export: listed で、topics に to_ros が無い)
        assert!(ros._participant.participant().discovered_publications(Some("rt/chatter_in")).iter().all(|w| UserData::parse(&w.user_data).get("juiz").is_none()
            || w.participant_guid == ros._participant.participant().guid()));
        Ok(())
    })
}

fn string_options() -> juiz_idl::ros2::Ros2ImportOptions {
    let mut texts = HashMap::new();
    texts.insert("std_msgs/msg/String".to_owned(), "string data\n".to_owned());
    juiz_idl::ros2::Ros2ImportOptions { texts, ..Default::default() }
}

/// direction: both の Topic: juiz の値は ROS 2 に出て、juiz の中では 1 度だけ届く (自分の書いたものを受け直さない、§9.1)。
/// ROS 2 から来た値も届く
#[test]
fn both_directions_deliver_once() -> JuizResult<()> {
    let _ = env_logger::try_init();
    register();
    let name = test_name(8702);
    System::new(jvalue!({
        "name": "ros2_topic_both",
        "option": { "http_broker": { "start": false } },
        "brokers": [ {
            "type_name": "ros2", "name": name,
            "ros2": {
                "topics": [ { "juiz": "loop", "ros_name": "/loop", "direction": "both", "type": "std_msgs/msg/String" } ]
            }
        } ]
    }))?
    .setup()?
    .run_and_do_once(|system| {
        let schema = TypeSchema::from_data_type(&juiz_idl::ros2::import_message("std_msgs/msg/String", &string_options()).unwrap()).unwrap();
        register_factories(
            system,
            vec![
                (
                    ProcessManifest::new("rt_loop_talker")
                        .use_memo(false)
                        .add_string_arg("text", "", "")
                        .set_output_schema(Some(schema.clone()))?,
                    |args| {
                        let text = args.get("text")?.lock_as_value(|v| v.as_str().unwrap_or("").to_owned())?;
                        Ok(jvalue!({ "data": text }).into())
                    },
                ),
                (ProcessManifest::new("rt_loop_listener").use_memo(false).add_typed_arg("msg", "", schema, jvalue!({"data": ""}))?, record_loop),
            ],
        )?;
        let listener = create(system, "rt_loop_listener", "listener0")?;
        subscribe(system, &listener, "msg", "loop")?;
        let talker = create(system, "rt_loop_talker", "talker0")?;
        publish(system, &talker, "loop")?;

        let ros = RosSide::new(&[]);
        let string = ros.library.message("std_msgs/msg/String").unwrap();
        let sub = ros.node.create_subscription("/loop", &string, &QosProfile::DEFAULT, &UserData::new()).unwrap();
        talker.lock_mut()?.p_apply("text", jvalue!("from juiz").into())?;
        let before = received("loop").len();
        let v = read_until(&sub, || {
            let _ = talker.lock().unwrap().execute();
        });
        assert_eq!(v.get("data"), Some(&RosValue::String("from juiz".into())));
        // juiz の中では、実行の回数だけ届く (ROS 2 から戻ってきた分が足されない)
        let sent = received("loop").len() - before;
        std::thread::sleep(Duration::from_millis(500));
        assert_eq!(received("loop").len() - before, sent, "values came back from ROS 2");

        let ros_pub = ros.node.create_publisher("/loop", &string, &QosProfile::DEFAULT, &UserData::new()).unwrap();
        wait_for("the value from ROS 2", || {
            ros_pub.publish(&RosValue::Struct(vec![("data".into(), RosValue::String("from ros".into()))])).unwrap();
            received("loop").iter().any(|v| v == &jvalue!({"data": "from ros"}))
        });
        Ok(())
    })
}
