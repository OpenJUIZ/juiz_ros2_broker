//! ROS 2 の service と juiz の Process のテスト (ros2-broker.md §17、OpenJUIZ/juiz#673)
//!
//! ROS 2 は使わない (ros_topic.rs と同じく、rustorb-dds の DDS-RPC を ROS 2 の側にする)。
//!
//! - 出す: conf の `services` に書いた Process を、Process の型から作った型 (juiz_srvs/srv/…) と conf の `type`
//!   (example_interfaces/srv/AddTwoInts) で出し、rustorb-dds の Requester から呼ぶ。書いていない Process は出さない
//! - 取り込む: rustorb-dds の Replier の service を conf の `from_ros` で取り込み、juiz の Process として呼ぶ。
//!   戻り値は Response のレコード。相手のいない service はエラー
//! - 往復: 同じブローカーが出した service を、別の名前で取り込んで呼ぶ

use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use crate::common::*;
use juiz_core::env_logger;
use juiz_core::prelude::*;
use juiz_sdk::process_identifier::ProcessIdentifier;
use juiz_sdk::types::{DataType, TypeSchema};
use rustorb_dds::rpc::{Replier, Requester, RpcConfig};
use rustorb_dds::{DomainParticipant, DynamicData, ParticipantConfig};
use rustorb_dds_ros2::{ServiceType, TypeLibrary, Value as RosValue};

const ADD_TWO_INTS: &str = "int64 a\nint64 b\n---\nint64 sum\n";
/// Process の型 rs_add から作る型 (ros2-broker.md §17.4)
const RS_ADD: &str = "int64 a\nint64 b\n---\nint64 result\n";

fn long() -> TypeSchema {
    TypeSchema::from_data_type(&DataType::Long).unwrap()
}

fn add(args: CapsuleMap) -> JuizResult<Capsule> {
    let a = args.get("a")?.lock_as_value(|v| v.as_i64().unwrap_or(0))?;
    let b = args.get("b")?.lock_as_value(|v| v.as_i64().unwrap_or(0))?;
    if b < 0 {
        return Err(juiz_sdk::anyhow::anyhow!("b must not be negative"));
    }
    Ok(jvalue!(a + b).into())
}

/// rs_add の Process `name` を作る
fn create_add(system: &System, name: &str, register: bool) -> JuizResult<()> {
    let mut cb = system.core_broker().lock_mut()?;
    if register {
        let manifest = ProcessManifest::new("rs_add")
            .use_memo(false)
            .add_typed_arg("a", "", long(), jvalue!(0))?
            .add_typed_arg("b", "", long(), jvalue!(0))?
            .set_output_schema(Some(long()))?;
        let pf = process_factory_create(manifest, add)?;
        cb.worker_mut().store_mut().processes.register_factory("rs_add", pf)?;
    }
    cb.worker_mut().create_process_ref(&ProcessManifest::new("rs_add").name(name).use_memo(false))?;
    Ok(())
}

fn find(system: &System, name: &str) -> JuizResult<ProcessIdentifier> {
    Ok(system
        .core_broker()
        .lock()?
        .process_list(false, None)?
        .into_iter()
        .find(|id| id.name == name)
        .unwrap_or_else(|| panic!("process {name} not found")))
}

fn call(system: &System, id: &ProcessIdentifier, args: Value) -> JuizResult<Value> {
    let args: CapsuleMap = args.try_into()?;
    system.core_broker().lock()?.process_call(id, args)?.lock_as_value(|v| v.clone())
}

/// .srv を置いたディレクトリ (conf の msg_paths)
fn srv_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("juiz_ros2_service_{name}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(dir.join("example_interfaces/srv")).unwrap();
    std::fs::write(dir.join("example_interfaces/srv/AddTwoInts.srv"), ADD_TWO_INTS).unwrap();
    std::fs::create_dir_all(dir.join("juiz_srvs/srv")).unwrap();
    std::fs::write(dir.join("juiz_srvs/srv/RsAdd.srv"), RS_ADD).unwrap();
    dir
}

fn service_type(name: &str, text: &str) -> ServiceType {
    let mut lib = TypeLibrary::new();
    lib.add_text(name, text).unwrap();
    lib.service(name).unwrap()
}

fn topics(service: &str) -> (String, String) {
    rustorb_dds_ros2::names::service_to_dds(service).unwrap()
}

/// ROS 2 の側の client
fn requester(dp: &DomainParticipant, srv: &ServiceType, service: &str) -> Requester<DynamicData, DynamicData> {
    let (rq, rr) = topics(service);
    let req = dp.create_dynamic_topic(&rq, srv.request().dynamic_type()).unwrap();
    let rep = dp.create_dynamic_topic(&rr, srv.response().dynamic_type()).unwrap();
    Requester::with_topics(dp, &req, &rep, &RpcConfig::with_topics(&rq, &rr)).unwrap()
}

fn ros_call(r: &Requester<DynamicData, DynamicData>, srv: &ServiceType, a: i64, b: i64) -> Option<RosValue> {
    let request = srv
        .request()
        .to_data(&RosValue::Struct(vec![("a".into(), RosValue::Int(a)), ("b".into(), RosValue::Int(b))]))
        .unwrap();
    let reply = r.request(&request, Duration::from_secs(2)).ok()?;
    Some(srv.response().from_data(&reply).unwrap())
}

fn int_field(v: &RosValue, name: &str) -> i64 {
    match v.get(name) {
        Some(RosValue::Int(i)) => *i,
        other => panic!("{name}: {other:?}"),
    }
}

/// conf に書いた Process を ROS 2 の service として出す (§17.3・§17.4)
#[test]
fn serves_processes() -> JuizResult<()> {
    let _ = env_logger::try_init();
    register();
    let name = test_name(8709);
    let dir = srv_dir("serve");
    System::new(jvalue!({
        "name": "ros2_service_serve",
        "option": { "http_broker": { "start": false } },
        "brokers": [ {
            "type_name": "ros2", "name": name,
            "ros2": {
                "msg_paths": [dir.to_str().unwrap()],
                "services": [
                    { "juiz": "add0", "ros_name": "/juiz/add" },
                    { "juiz": "add1", "ros_name": "/juiz/add_two_ints", "type": "example_interfaces/srv/AddTwoInts" }
                ]
            }
        } ]
    }))?
    .setup()?
    .run_and_do_once(|system| {
        create_add(system, "add0", true)?;
        create_add(system, "add1", false)?;
        // conf に書いていない Process は出さない (export_services: listed)
        create_add(system, "add2", false)?;

        let dp = DomainParticipant::with_config(ParticipantConfig::localhost(TEST_DOMAIN)).unwrap();
        // Process の型から作った型 (juiz_srvs/srv/RsAdd、Response は result)
        let rs_add = service_type("juiz_srvs/srv/RsAdd", RS_ADD);
        let add = requester(&dp, &rs_add, "/juiz/add");
        let r = &add;
        assert!(r.wait_for_service(Duration::from_secs(30)), "/juiz/add is not seen");
        let v = ros_call(r, &rs_add, 2, 3).expect("a reply from /juiz/add");
        assert_eq!(int_field(&v, "result"), 5);
        // Process が失敗したら応答しない (§17.3)
        assert!(ros_call(r, &rs_add, 2, -1).is_none());
        // 失敗の後も答える
        assert_eq!(int_field(&ros_call(r, &rs_add, 1, 1).unwrap(), "result"), 2);

        // conf の type (example_interfaces/srv/AddTwoInts、Response は sum)
        let ati = service_type("example_interfaces/srv/AddTwoInts", ADD_TWO_INTS);
        let r = requester(&dp, &ati, "/juiz/add_two_ints");
        assert!(r.wait_for_service(Duration::from_secs(30)), "/juiz/add_two_ints is not seen");
        assert_eq!(int_field(&ros_call(&r, &ati, 40, 2).unwrap(), "sum"), 42);

        // 書いていない Process は出ていない
        let r = requester(&dp, &rs_add, "/add2");
        assert!(!r.wait_for_service(Duration::from_secs(2)), "add2 is served");

        // Process を消すと出すのをやめる
        let add0 = find(system, "add0")?;
        system.core_broker().lock_mut()?.worker_mut().destroy_process_ref(&add0)?;
        assert!(ros_call(&add, &rs_add, 1, 1).is_none(), "/juiz/add still answers");
        Ok(())
    })
}

/// ROS 2 の service を juiz の Process として呼ぶ (§17.2)
#[test]
fn calls_ros_services() -> JuizResult<()> {
    let _ = env_logger::try_init();
    register();
    let name = test_name(8710);
    let dir = srv_dir("call");

    // ROS 2 の側の server (add_two_ints_server と同じ)
    let dp = DomainParticipant::with_config(ParticipantConfig::localhost(TEST_DOMAIN)).unwrap();
    let ati = service_type("example_interfaces/srv/AddTwoInts", ADD_TWO_INTS);
    let (rq, rr) = topics("/add_two_ints");
    let req = dp.create_dynamic_topic(&rq, ati.request().dynamic_type()).unwrap();
    let rep = dp.create_dynamic_topic(&rr, ati.response().dynamic_type()).unwrap();
    let replier =
        Replier::<DynamicData, DynamicData>::with_topics(&dp, &req, &rep, &RpcConfig::with_topics(&rq, &rr)).unwrap();
    let stop = Arc::new(AtomicBool::new(false));
    let server = {
        let stop = stop.clone();
        let ati = ati.clone();
        std::thread::spawn(move || {
            while !stop.load(Ordering::SeqCst) {
                for r in replier.receive_requests(Duration::from_millis(100)).unwrap() {
                    let v = ati.request().from_data(&r.data).unwrap();
                    let (a, b) = (int_field(&v, "a"), int_field(&v, "b"));
                    if b == 99 {
                        continue; // 答えない
                    }
                    let reply = ati.response().to_data(&RosValue::Struct(vec![("sum".into(), RosValue::Int(a + b))])).unwrap();
                    replier.send_reply(&reply, &r.id).unwrap();
                }
            }
        })
    };

    let r = System::new(jvalue!({
        "name": "ros2_service_call",
        "option": { "http_broker": { "start": false } },
        "brokers": [ {
            "type_name": "ros2", "name": name, "connect_timeout_ms": 1000,
            "ros2": {
                "msg_paths": [dir.to_str().unwrap()],
                "services": [
                    { "ros_name": "/add_two_ints", "direction": "from_ros", "type": "example_interfaces/srv/AddTwoInts",
                      "timeout_ms": 1000 },
                    { "ros_name": "/nobody", "juiz": "ros/nobody", "direction": "from_ros", "type": "example_interfaces/srv/AddTwoInts" },
                    // .srv が無いものは取り込まない (ほかは取り込む)
                    { "ros_name": "/missing", "direction": "from_ros", "type": "example_interfaces/srv/Missing" }
                ]
            }
        } ]
    }))?
    .setup()?
    .run_and_do_once(|system| {
        let id = find(system, "add_two_ints")?;
        assert_eq!(id.type_name, "ros2.example_interfaces.srv.AddTwoInts");
        {
            let cb = system.core_broker().lock()?;
            let p = cb.worker().store().processes.get(&id.to_string())?.clone();
            let m = p.lock()?.profile()?.into_manifest();
            assert_eq!(m.arguments.iter().map(|a| a.name.as_str()).collect::<Vec<_>>(), ["a", "b"]);
            assert_eq!(m.language, "ros2");
            let out = m.output_schema.as_ref().unwrap().validate().unwrap();
            assert_eq!(out.full_name().as_deref(), Some("ros2.example_interfaces.srv.AddTwoInts_Response"));
        }
        // 戻り値は Response のレコード。省いた引数は 0
        assert_eq!(call(system, &id, jvalue!({ "a": 1, "b": 2 }))?, jvalue!({ "sum": 3 }));
        assert_eq!(call(system, &id, jvalue!({ "a": 5 }))?, jvalue!({ "sum": 5 }));
        // 答えが来なければ待ち時間切れ
        let e = call(system, &id, jvalue!({ "a": 1, "b": 99 })).expect_err("no reply");
        assert!(format!("{e:#}").contains("no response within 1000 ms"), "{e:#}");
        // 相手のいない service
        let nobody = find(system, "nobody")?;
        assert_eq!(nobody.namespace, "ros");
        let e = call(system, &nobody, jvalue!({ "a": 1, "b": 2 })).expect_err("nobody serves it");
        assert!(format!("{e:#}").contains("is not available"), "{e:#}");
        assert!(system.core_broker().lock()?.process_list(false, None)?.iter().all(|p| p.name != "missing"));
        Ok(())
    });
    stop.store(true, Ordering::SeqCst);
    server.join().unwrap();
    r
}

/// 同じブローカーが出した service を、別の名前で取り込んで呼ぶ (§17.5)
#[test]
fn serves_and_calls_back() -> JuizResult<()> {
    let _ = env_logger::try_init();
    register();
    let name = test_name(8711);
    let dir = srv_dir("loop");
    System::new(jvalue!({
        "name": "ros2_service_loop",
        "option": { "http_broker": { "start": false } },
        "brokers": [ {
            "type_name": "ros2", "name": name,
            "ros2": {
                "msg_paths": [dir.to_str().unwrap()],
                "export_services": "typed",
                "services": [
                    { "ros_name": "/math/add0", "juiz": "remote_add", "direction": "from_ros", "type": "juiz_srvs/srv/RsAdd" }
                ]
            }
        } ]
    }))?
    .setup()?
    .run_and_do_once(|system| {
        // export_services: typed なので、型付きの Process は書かなくても出す (ROS 名は ros_namespace + 名前)
        {
            let mut cb = system.core_broker().lock_mut()?;
            let manifest = ProcessManifest::new("rs_add")
                .use_memo(false)
                .add_typed_arg("a", "", long(), jvalue!(0))?
                .add_typed_arg("b", "", long(), jvalue!(0))?
                .set_output_schema(Some(long()))?;
            let pf = process_factory_create(manifest, add)?;
            cb.worker_mut().store_mut().processes.register_factory("rs_add", pf)?;
            cb.worker_mut()
                .create_process_ref(&ProcessManifest::new("rs_add").name("add0").namespace("math").use_memo(false))?;
        }
        let remote = find(system, "remote_add")?;
        let deadline = std::time::Instant::now() + Duration::from_secs(30);
        loop {
            match call(system, &remote, jvalue!({ "a": 20, "b": 22 })) {
                Ok(v) => {
                    assert_eq!(v, jvalue!({ "result": 42 }));
                    break;
                }
                Err(_) if std::time::Instant::now() < deadline => std::thread::sleep(Duration::from_millis(200)),
                Err(e) => panic!("{e:#}"),
            }
        }
        Ok(())
    })
}
