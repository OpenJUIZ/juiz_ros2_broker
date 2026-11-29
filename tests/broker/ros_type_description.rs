//! ROS 2 の型記述サービス (REP-2016) のテスト (ros2-broker.md §7.7、OpenJUIZ/juiz#671)
//!
//! ROS 2 は使わない (ros_topic.rs と同じく、rustorb-dds-ros2 の participant を ROS 2 の側にする)。
//!
//! - 取る側: conf に `type` を書かず、ブローカーの知らない型 (probe_msgs/msg/Probe) の ROS 2 の topic を取り込む。
//!   書き手のノードの型記述サービスから型を取り、起動の後で Topic が作られて (ホストへの知らせ、
//!   broker-plugin-abi.md §16.10)、型の登録所に載り、値が届く
//! - 出す側: ブローカーのノードの `~/get_type_description` が、出している Topic の ROS の型を答え、
//!   知らない型には successful: false で答える。答えから作った型の RIHS01 は書き手のものと同じ

use std::sync::{Arc, Mutex};
use std::time::Duration;

use crate::common::*;
use juiz_core::env_logger;
use juiz_core::prelude::*;
use juiz_ros2_broker::type_description::{self, FetchError};
use juiz_sdk::manifests::TopicManifest;
use juiz_sdk::types::{DataType, RecordField, RecordType, TypeSchema};
use rustorb_dds::ParticipantConfig;
use rustorb_dds_ros2::{QosProfile, RosParticipant, TypeLibrary, UserData, Value as RosValue};

const TDI: &[(&str, &str)] = &[
    ("type_description_interfaces/msg/Field", include_str!("../../ros2_msgs/type_description_interfaces/msg/Field.msg")),
    ("type_description_interfaces/msg/FieldType", include_str!("../../ros2_msgs/type_description_interfaces/msg/FieldType.msg")),
    (
        "type_description_interfaces/msg/IndividualTypeDescription",
        include_str!("../../ros2_msgs/type_description_interfaces/msg/IndividualTypeDescription.msg"),
    ),
    ("type_description_interfaces/msg/KeyValue", include_str!("../../ros2_msgs/type_description_interfaces/msg/KeyValue.msg")),
    (
        "type_description_interfaces/msg/TypeDescription",
        include_str!("../../ros2_msgs/type_description_interfaces/msg/TypeDescription.msg"),
    ),
    ("type_description_interfaces/msg/TypeSource", include_str!("../../ros2_msgs/type_description_interfaces/msg/TypeSource.msg")),
    (
        "type_description_interfaces/srv/GetTypeDescription",
        include_str!("../../ros2_msgs/type_description_interfaces/srv/GetTypeDescription.srv"),
    ),
];

const VECTOR3: &str = include_str!("../../ros2_msgs/geometry_msgs/msg/Vector3.msg");
const TWIST: &str = include_str!("../../ros2_msgs/geometry_msgs/msg/Twist.msg");

/// ブローカーの知らない独自型 (参照している geometry_msgs/Twist はブローカーに同梱されている)
const PROBE: &str = "# a probe\nint32 TOP=3\nstring name\nint32[3] counts\nfloat64[] values\ngeometry_msgs/Twist twist\nprobe_msgs/Part[<=2] parts\n";
const PART: &str = "string<=8 label\nbool ok\n";

static RECEIVED: Mutex<Vec<Value>> = Mutex::new(Vec::new());

fn library() -> TypeLibrary {
    let mut lib = TypeLibrary::new();
    for (n, t) in TDI {
        lib.add_text(n, t).unwrap();
    }
    lib.add_text("geometry_msgs/msg/Vector3", VECTOR3).unwrap();
    lib.add_text("geometry_msgs/msg/Twist", TWIST).unwrap();
    lib.add_text("probe_msgs/msg/Probe", PROBE).unwrap();
    lib.add_text("probe_msgs/msg/Part", PART).unwrap();
    lib
}

fn wait_for(what: &str, mut f: impl FnMut() -> bool) {
    let deadline = std::time::Instant::now() + Duration::from_secs(30);
    while !f() {
        assert!(std::time::Instant::now() < deadline, "timeout waiting for {what}");
        std::thread::sleep(Duration::from_millis(50));
    }
}

fn record(args: CapsuleMap) -> JuizResult<Capsule> {
    let v = args.get("msg")?.lock_as_value(|v| v.clone())?;
    RECEIVED.lock().unwrap().push(v);
    Ok(jvalue!(null).into())
}

fn probe_value(name: &str) -> RosValue {
    RosValue::Struct(vec![
        ("name".into(), RosValue::String(name.into())),
        ("counts".into(), RosValue::List(vec![RosValue::Int(1), RosValue::Int(2), RosValue::Int(3)])),
        ("values".into(), RosValue::List(vec![RosValue::Float(0.5)])),
        (
            "parts".into(),
            RosValue::List(vec![RosValue::Struct(vec![
                ("label".into(), RosValue::String("a".into())),
                ("ok".into(), RosValue::Bool(true)),
            ])]),
        ),
    ])
}

/// type を書かない取り込みは、書き手のノードの型記述サービスから型を取り、起動の後で取り込まれる
#[test]
fn takes_the_type_from_the_writers_node() -> JuizResult<()> {
    let _ = env_logger::try_init();
    register();
    let name = test_name(8705);

    // ROS 2 の側: 独自型を書くノードと、その型記述サービス (rclcpp と同じ ~/get_type_description)
    let participant = RosParticipant::with_config(ParticipantConfig::localhost(TEST_DOMAIN)).unwrap();
    let node = participant.create_node("/", "probe_talker").unwrap();
    let lib = library();
    let probe = lib.message("probe_msgs/msg/Probe").unwrap();
    let publisher = node.create_publisher("/probe", &probe, &QosProfile::DEFAULT, &UserData::new()).unwrap();
    let srv = lib.service(type_description::SRV_TYPE).unwrap();
    let served = probe.clone();
    let lookup: Arc<type_description::Lookup> = Arc::new(move |n: &str, h: &str| {
        (n == served.name().to_string() && h == served.type_hash().to_string()).then(|| (served.clone(), Vec::new()))
    });
    let _provider = type_description::serve(
        participant.participant(),
        (),
        &srv,
        &node.expand(type_description::SERVICE_NAME).unwrap(),
        lookup,
    )
    .unwrap();

    System::new(jvalue!({
        "name": "ros2_type_description",
        "option": { "http_broker": { "start": false } },
        "brokers": [ {
            "type_name": "ros2", "name": name,
            "ros2": { "topics": [ { "ros_name": "/probe", "direction": "from_ros" } ] }
        } ]
    }))?
    .setup()?
    .run_and_do_once(|system| {
        // 型が取れると Topic が作られ、型の登録所に載る
        wait_for("the probe topic", || {
            system
                .core_broker()
                .lock()
                .ok()
                .and_then(|cb| cb.type_list().ok())
                .is_some_and(|l| l.iter().any(|t| t.name == "ros2.probe_msgs.msg.Probe" && t.used_by.contains(&"topic:probe".to_owned())))
        });
        {
            let mut cb = system.core_broker().lock_mut()?;
            let manifest = ProcessManifest::new("td_record").use_memo(false).add_object_arg("msg", "", jvalue!({}));
            let type_name = manifest.type_name.clone();
            let pf = process_factory_create(manifest, record)?;
            let w = cb.worker_mut();
            w.store_mut().processes.register_factory(&type_name, pf)?;
            let p = w.create_process_ref(&ProcessManifest::new("td_record").name("record0").use_memo(false))?;
            w.process_subscribe_topic(p, &"msg".to_owned(), TopicManifest::new("probe"))?;
            // 取り込んだ型は .msg から取り込んだのと同じ形 (定数は型記述に無いので入らない)
            let schema = cb.type_schema("ros2.probe_msgs.msg.Probe")?;
            let t = schema.data_type().unwrap();
            let DataType::Record(r) = t else { panic!("{t:?}") };
            let names: Vec<&str> = r.fields.iter().map(|f| f.name.as_str()).collect();
            assert_eq!(names, ["name", "counts", "values", "twist", "parts"]);
        }
        wait_for("a probe value", || {
            publisher.publish(&probe_value("p1")).unwrap();
            !RECEIVED.lock().unwrap().is_empty()
        });
        let v = RECEIVED.lock().unwrap()[0].clone();
        assert_eq!(v["name"], jvalue!("p1"));
        assert_eq!(v["counts"], jvalue!([1, 2, 3]));
        assert_eq!(v["parts"], jvalue!([{ "label": "a", "ok": true }]));
        Ok(())
    })
}

fn pose() -> DataType {
    DataType::Record(
        RecordType::new("robot.geometry", "Pose2D")
            .field(RecordField::new("x", DataType::Double))
            .field(RecordField::new("y", DataType::Double)),
    )
}

fn make_pose(a: CapsuleMap) -> JuizResult<Capsule> {
    let x = a.get("x")?.lock_as_value(|v| v.as_f64().unwrap_or(0.0))?;
    Ok(jvalue!({ "x": x, "y": 1.0 }).into())
}

/// ブローカーのノードの型記述サービスは、出している Topic の ROS の型を答える
#[test]
fn serves_the_types_of_its_topics() -> JuizResult<()> {
    let _ = env_logger::try_init();
    register();
    let name = test_name(8706);
    System::new(jvalue!({
        "name": "ros2_type_description_serve",
        "option": { "http_broker": { "start": false } },
        "brokers": [ { "type_name": "ros2", "name": name } ]
    }))?
    .setup()?
    .run_and_do_once(|system| {
        {
            let mut cb = system.core_broker().lock_mut()?;
            let manifest = ProcessManifest::new("td_pose")
                .use_memo(false)
                .add_float_arg("x", "", 0.0)
                .set_output_schema(Some(TypeSchema::from_data_type(&pose()).unwrap()))?;
            let type_name = manifest.type_name.clone();
            let pf = process_factory_create(manifest, make_pose)?;
            let w = cb.worker_mut();
            w.store_mut().processes.register_factory(&type_name, pf)?;
            let p = w.create_process_ref(&ProcessManifest::new("td_pose").name("pose0").use_memo(false))?;
            w.process_publish_topic(p, TopicManifest::new("td_pose"))?;
        }
        let participant = RosParticipant::with_config(ParticipantConfig::localhost(TEST_DOMAIN)).unwrap();
        let lib = library();
        let srv = lib.service(type_description::SRV_TYPE).unwrap();
        let own = participant.participant().guid().prefix;
        // 書き手 (juiz) の型と型ハッシュを、ブローカーのノードの型記述サービスから取る
        let mut fetched = None;
        wait_for("the type description of the broker", || {
            match type_description::fetch(participant.participant(), &srv, "rt/td_pose", None, own, &[], &[], Duration::from_secs(2)) {
                Ok(f) => fetched = Some(f),
                Err(FetchError::NotYet(_)) => {}
                Err(FetchError::Failed(e)) => panic!("{e}"),
            }
            fetched.is_some()
        });
        let f = fetched.unwrap();
        assert_eq!(f.ros_type, "robot_geometry_msgs/msg/Pose2D");
        let writer = participant.participant().discovered_publications(Some("rt/td_pose"));
        assert_eq!(UserData::parse(&writer[0].user_data).type_hash(), Some(f.hash));
        assert!(f.service.ends_with("/get_type_description"), "{}", f.service);
        // 答えには、出すときに作った .msg の文 (type_sources) が付く
        assert!(f.texts.iter().any(|(n, t)| n == "robot_geometry_msgs/msg/Pose2D" && t.contains("float64 x")), "{:?}", f.texts);
        Ok(())
    })
}
