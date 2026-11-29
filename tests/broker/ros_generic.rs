//! 汎用の型 juiz_msgs/msg/Value と /juiz/get_schema のテスト (ros2-broker.md §8、OpenJUIZ/juiz#670)
//!
//! ROS 2 は使わない (ros_topic.rs と同じく、rustorb-dds-ros2 の participant を ROS 2 の側にする)。
//!
//! - generic_value: true で、型の無い Topic・ROS の型に組めない型 (map) の Topic が juiz_msgs/msg/Value で出る。
//!   `topics[].type: juiz_msgs/msg/Value` と書いた型付きの Topic も汎用の型で出る
//! - `type: juiz_msgs/msg/Value` で取り込んだ Topic は型なしで、msgpack・json の中身が juiz の値で届く
//! - /juiz/get_schema が、出している Topic の型 (と中の名前付き型) に答え、知らない型には答えない

use std::sync::Mutex;
use std::time::Duration;

use crate::common::*;
use juiz_core::env_logger;
use juiz_core::prelude::*;
use juiz_sdk::manifests::TopicManifest;
use juiz_sdk::types::{DataType, EnumType, RecordField, RecordType, TypeSchema};
use juiz_ros2_broker::schema_service::{GetSchemaRequest, GetSchemaResponse, SERVICE_NAME};
use rustorb_dds::rpc::{Requester, RpcConfig};
use rustorb_dds::ParticipantConfig;
use rustorb_dds_ros2::{QosProfile, RosParticipant, TypeLibrary, UserData, Value as RosValue};

const VALUE_MSG: &str = include_str!("../../ros2/juiz_msgs/msg/Value.msg");

static RECEIVED: Mutex<Vec<Value>> = Mutex::new(Vec::new());

fn mode() -> DataType {
    DataType::Enum(EnumType::new("robot.geometry", "Mode", &["Idle", "Run"]).default_symbol("Idle"))
}

fn pose() -> DataType {
    DataType::Record(
        RecordType::new("robot.geometry", "Pose2D")
            .field(RecordField::new("x", DataType::Double))
            .field(RecordField::new("mode", mode())),
    )
}

fn register_processes(system: &System) -> JuizResult<()> {
    let factories: Vec<(ProcessManifest, fn(CapsuleMap) -> JuizResult<Capsule>)> = vec![
        (ProcessManifest::new("gv_untyped").use_memo(false).add_float_arg("x", "", 0.0), |a| {
            let x = a.get("x")?.lock_as_value(|v| v.as_f64().unwrap_or(0.0))?;
            Ok(jvalue!({ "x": x, "tags": ["a", "b"] }).into())
        }),
        (
            ProcessManifest::new("gv_map")
                .use_memo(false)
                .add_float_arg("x", "", 0.0)
                .set_output_schema(Some(TypeSchema::from_data_type(&DataType::Map(Box::new(DataType::Double))).unwrap()))?,
            |a| {
                let x = a.get("x")?.lock_as_value(|v| v.as_f64().unwrap_or(0.0))?;
                Ok(jvalue!({ "speed": x }).into())
            },
        ),
        (
            ProcessManifest::new("gv_pose")
                .use_memo(false)
                .add_float_arg("x", "", 0.0)
                .set_output_schema(Some(TypeSchema::from_data_type(&pose()).unwrap()))?,
            |a| {
                let x = a.get("x")?.lock_as_value(|v| v.as_f64().unwrap_or(0.0))?;
                Ok(jvalue!({ "x": x, "mode": "Run" }).into())
            },
        ),
        (ProcessManifest::new("gv_record").use_memo(false).add_object_arg("msg", "", jvalue!({})), |a| {
            let v = a.get("msg")?.lock_as_value(|v| v.clone())?;
            RECEIVED.lock().unwrap().push(v);
            Ok(jvalue!(null).into())
        }),
    ];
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

fn wait_for(what: &str, mut f: impl FnMut() -> bool) {
    let deadline = std::time::Instant::now() + Duration::from_secs(20);
    while !f() {
        assert!(std::time::Instant::now() < deadline, "timeout waiting for {what}");
        std::thread::sleep(Duration::from_millis(50));
    }
}

fn read_until(sub: &rustorb_dds_ros2::RosSubscription, p: &ProcessPtr, x: f64) -> RosValue {
    p.lock_mut().unwrap().p_apply("x", jvalue!(x).into()).unwrap();
    let mut got = None;
    wait_for(&format!("a message on {}", sub.topic()), || {
        let _ = p.lock().unwrap().execute();
        if let Some((v, _)) = sub.take().unwrap().into_iter().next() {
            got = Some(v);
        }
        got.is_some()
    });
    got.unwrap()
}

fn string_of<'a>(v: &'a RosValue, field: &str) -> &'a str {
    match v.get(field) {
        Some(RosValue::String(s)) => s,
        other => panic!("{field}: {other:?}"),
    }
}

/// 汎用の型の標本の data を juiz の値にする
fn data_of(v: &RosValue) -> Value {
    assert_eq!(string_of(v, "encoding"), "msgpack");
    let bytes = match v.get("data") {
        Some(RosValue::Bytes(b)) => b.clone(),
        Some(RosValue::List(l)) => l.iter().map(|x| match x {
            RosValue::UInt(u) => *u as u8,
            RosValue::Int(i) => *i as u8,
            o => panic!("{o:?}"),
        }).collect(),
        other => panic!("data: {other:?}"),
    };
    rmp_serde::from_slice(&bytes).unwrap()
}

fn value_msg(encoding: &str, data: Vec<u8>) -> RosValue {
    RosValue::Struct(vec![
        ("type_name".into(), RosValue::String(String::new())),
        ("fingerprint".into(), RosValue::String(String::new())),
        ("encoding".into(), RosValue::String(encoding.into())),
        ("data".into(), RosValue::Bytes(data)),
    ])
}

#[test]
fn generic_values_and_schema_service() -> JuizResult<()> {
    let _ = env_logger::try_init();
    register();
    let name = test_name(8703);
    System::new(jvalue!({
        "name": "ros2_generic",
        "option": { "http_broker": { "start": false } },
        "brokers": [ {
            "type_name": "ros2", "name": name,
            "ros2": {
                "generic_value": true,
                "topics": [
                    { "juiz": "pose", "type": "juiz_msgs/msg/Value" },
                    { "ros_name": "/generic_in", "direction": "from_ros", "type": "juiz_msgs/msg/Value" }
                ]
            }
        } ]
    }))?
    .setup()?
    .run_and_do_once(|system| {
        register_processes(system)?;
        let untyped = create(system, "gv_untyped", "untyped0")?;
        let map = create(system, "gv_map", "map0")?;
        let pose_p = create(system, "gv_pose", "pose0")?;
        let rec = create(system, "gv_record", "record0")?;
        {
            let mut cb = system.core_broker().lock_mut()?;
            let w = cb.worker_mut();
            w.process_publish_topic(untyped.clone(), TopicManifest::new("untyped"))?;
            w.process_publish_topic(map.clone(), TopicManifest::new("speeds"))?;
            w.process_publish_topic(pose_p.clone(), TopicManifest::new("pose"))?;
            // 汎用の型で取り込んだ Topic は型なし
            assert!(w.store().topics.contains_key("generic_in"));
            w.process_subscribe_topic(rec.clone(), &"msg".to_owned(), TopicManifest::new("generic_in"))?;
        }

        let participant = RosParticipant::with_config(ParticipantConfig::localhost(TEST_DOMAIN)).unwrap();
        let node = participant.create_node("/", "tester").unwrap();
        let mut library = TypeLibrary::new();
        library.add_text("juiz_msgs/msg/Value", VALUE_MSG).unwrap();
        let value = library.message("juiz_msgs/msg/Value").unwrap();
        let sub = |topic: &str| node.create_subscription(topic, &value, &QosProfile::DEFAULT, &UserData::new()).unwrap();

        // 型の無い Topic
        let v = read_until(&sub("/untyped"), &untyped, 1.5);
        assert_eq!(string_of(&v, "type_name"), "");
        assert_eq!(string_of(&v, "fingerprint"), "");
        assert_eq!(data_of(&v), jvalue!({ "x": 1.5, "tags": ["a", "b"] }));
        // ROS の型に組めない型 (map)
        let v = read_until(&sub("/speeds"), &map, 2.0);
        assert_eq!(string_of(&v, "type_name"), "map<double>");
        assert!(string_of(&v, "fingerprint").starts_with("sha256:"));
        assert_eq!(data_of(&v), jvalue!({ "speed": 2.0 }));
        // type: juiz_msgs/msg/Value と書いた型付きの Topic
        let v = read_until(&sub("/pose"), &pose_p, 3.0);
        assert_eq!(string_of(&v, "type_name"), "robot.geometry.Pose2D");
        assert_eq!(string_of(&v, "fingerprint"), pose().fingerprint());
        assert_eq!(data_of(&v), jvalue!({ "x": 3.0, "mode": "Run" }));
        let writers = participant.participant().discovered_publications(Some("rt/pose"));
        assert_eq!(writers[0].type_name, "juiz_msgs::msg::dds_::Value_");

        // 取り込む: msgpack と json
        let publisher = node.create_publisher("/generic_in", &value, &QosProfile::DEFAULT, &UserData::new()).unwrap();
        let mp = rmp_serde::to_vec(&jvalue!({ "a": 1, "b": [true, null] })).unwrap();
        wait_for("the msgpack value", || {
            publisher.publish(&value_msg("msgpack", mp.clone())).unwrap();
            RECEIVED.lock().unwrap().iter().any(|v| v == &jvalue!({ "a": 1, "b": [true, null] }))
        });
        wait_for("the json value", || {
            publisher.publish(&value_msg("json", b"{\"c\": \"x\"}".to_vec())).unwrap();
            RECEIVED.lock().unwrap().iter().any(|v| v == &jvalue!({ "c": "x" }))
        });

        // /juiz/get_schema
        let (rq, rr) = rustorb_dds_ros2::names::service_to_dds(SERVICE_NAME).unwrap();
        let requester =
            Requester::<GetSchemaRequest, GetSchemaResponse>::with_config(participant.participant(), &RpcConfig::with_topics(&rq, &rr))
                .unwrap();
        assert!(requester.wait_for_service(Duration::from_secs(10)), "no {SERVICE_NAME}");
        let ask = |type_name: &str, fingerprint: &str| {
            requester.request(
                &GetSchemaRequest { type_name: type_name.into(), fingerprint: fingerprint.into() },
                Duration::from_secs(2),
            )
        };
        let r = ask("robot.geometry.Pose2D", "").unwrap();
        assert_eq!(r.identifier, format!("robot.geometry.Pose2D@{}", pose().fingerprint()));
        assert!(r.jidl.contains("record Pose2D"), "{}", r.jidl);
        let schema: Value = serde_json::from_str(&r.schema).unwrap();
        assert_eq!(TypeSchema::from_data_type(&pose()).unwrap(), serde_json::from_value(schema).unwrap());
        // 中の名前付き型 (enum) にも、識別子でも答える
        let r = ask(&format!("robot.geometry.Mode@{}", mode().fingerprint()), "").unwrap();
        assert!(r.jidl.contains("enum Mode"), "{}", r.jidl);
        // 知らない型・指紋の違う型には答えない
        assert!(ask("robot.geometry.Nothing", "").is_err());
        assert!(ask("robot.geometry.Pose2D", "sha256:00").is_err());
        Ok(())
    })
}

/// schema_service: false ならサービスを出さない
#[test]
fn schema_service_can_be_off() -> JuizResult<()> {
    let _ = env_logger::try_init();
    register();
    let name = test_name(8704);
    System::new(jvalue!({
        "name": "ros2_generic_off",
        "option": { "http_broker": { "start": false } },
        "brokers": [ { "type_name": "ros2", "name": name, "ros2": { "schema_service": false } } ]
    }))?
    .setup()?
    .run_and_do_once(|_system| {
        let participant = RosParticipant::with_config(ParticipantConfig::localhost(TEST_DOMAIN)).unwrap();
        std::thread::sleep(Duration::from_secs(2));
        let (_, rr) = rustorb_dds_ros2::names::service_to_dds(SERVICE_NAME).unwrap();
        assert!(participant.participant().discovered_publications(Some(&rr)).is_empty());
        Ok(())
    })
}
