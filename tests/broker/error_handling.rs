//! ROS 2 ブローカーのエラーと待ち時間のテスト (docs/spec/ros2-broker.md §3・§4.3・§10)
//!
//! - 相手のサーバーがいないとき、待ち時間切れ、max_frame_bytes を超えるフレーム
//! - サーバーを再起動した後も、同じ BrokerProxy で呼べる
//! - 名前を書かないサーバーは自動の名前 `juiz_<ホスト名>_<pid>:0` になる
//! - HTTP の処理から ros2 の BrokerProxy を呼ぶ (HTTP で受けた要求を ros2 の副系へ転送する)
//!
//! ros2 は組み込み (crate::common::register、C ABI の入口を登録する) で使う。別プロセスのサーバーは juiz コマンドに
//! プラグイン (libjuiz_ros2_broker) を読ませる。どちらも JUIZ_BROKER_SUITE_TARGET_DIR にビルドされている前提 (scripts/test.sh)。

use std::collections::HashMap;
use std::time::{Duration, Instant};

use crate::common::*;
use juiz_core::cabi::CabiBrokerProxy;
use juiz_core::env_logger;
use juiz_core::prelude::*;
use juiz_core::CRUDBrokerProxy;

const UNUSED_PORT: i64 = 5640;
const TIMEOUT_PORT: i64 = 5642;
const RESTART_PORT: i64 = 5643;
const FORWARD_SUB_PORT: i64 = 5644;
const FORWARD_MASTER_PORT: i64 = 5645;
const FORWARD_HTTP_PORT: i64 = 8645;

fn setup() {
    let _ = env_logger::try_init();
    register();
}

fn param(id: &str) -> HashMap<String, String> {
    HashMap::from([("identifier".to_owned(), id.to_owned())])
}

/// 相手がいなければ、connect_timeout_ms だけ待って「いない」とわかる。接続 (BrokerProxy を作ること) は待たない
#[test]
fn ros2_no_server() -> JuizResult<()> {
    setup();
    let name = test_name(UNUSED_PORT);
    let start = Instant::now();
    let proxy = proxy(&jvalue!({ "name": name, "connect_timeout_ms": 500 }))?;
    assert!(start.elapsed() < Duration::from_secs(2), "{:?}", start.elapsed());
    let e = proxy.read("system", "uuid", HashMap::new()).unwrap_err();
    let message = format!("{e:#}");
    assert!(
        message.contains(&format!("no juiz ros2 broker 't{UNUSED_PORT}' on domain {TEST_DOMAIN}")),
        "{message}"
    );
    assert!(start.elapsed() < Duration::from_secs(3), "{:?}", start.elapsed());
    Ok(())
}

#[test]
fn ros2_bad_names() {
    setup();
    for name in ["127.0.0.1:5000", "a:233", ""] {
        let e = proxy(&jvalue!({ "name": name })).err().unwrap_or_else(|| panic!("'{name}' must be refused"));
        assert!(format!("{e:#}").contains("ros2 broker name"), "{e:#}");
    }
}

fn slow(args: CapsuleMap) -> JuizResult<Capsule> {
    let ms = args.get("ms")?.lock_as_value(|v| v.as_u64().unwrap_or(0))?;
    std::thread::sleep(Duration::from_millis(ms));
    Ok(jvalue!(ms).into())
}

/// timeout_ms までに応答が無ければエラーになり、その後も同じ BrokerProxy で呼べる。
/// 送るフレームが max_frame_bytes を超えるときは送らずにエラーになる
#[test]
fn ros2_timeout_and_frame_limit() -> JuizResult<()> {
    setup();
    let broker_name = test_name(TIMEOUT_PORT);
    System::new(jvalue!({
        "name": "ros2_timeout_test",
        "option": { "http_broker": { "start": false } },
        "brokers": [ { "type_name": "ros2", "name": broker_name } ]
    }))?
    .setup()?
    .run_and_do_once(|system| {
        {
            let mut cb = system.core_broker().lock_mut()?;
            let worker = cb.worker_mut();
            let pm = ProcessManifest::new("ros2_slow").use_memo(false).add_int_arg("ms", "ms", 0);
            let pf = process_factory_create(pm, slow)?;
            worker.store_mut().processes.register_factory("ros2_slow", pf)?;
            worker.create_process_ref(&ProcessManifest::new("ros2_slow").name("slow0").use_memo(false))?;
        }
        let proxy = proxy(&jvalue!({
            "name": broker_name,
            "timeout_ms": 300,
            "max_frame_bytes": 100_000
        }))?;
        let id = "core://core/process/slow0::ros2_slow";
        let call = |ms: i64| proxy.update("process", "call", args("ms", ms), param(id));

        assert_eq!(call(0)?.extract_value()?, jvalue!(0));
        let start = Instant::now();
        let e = call(1500).unwrap_err();
        assert!(format!("{e:#}").contains("no response within 300 ms"), "{e:#}");
        assert!(start.elapsed() < Duration::from_millis(1400), "{:?}", start.elapsed());
        // 遅れて届いた応答は捨てられ、次の要求に混ざらない
        std::thread::sleep(Duration::from_millis(1500));
        assert_eq!(call(10)?.extract_value()?, jvalue!(10));

        // 100 KB を超える要求は送らない
        let big: Vec<i64> = (0..50_000).collect();
        let start = Instant::now();
        let e = proxy
            .update("process", "call", vec![("ms", jvalue!(big))].into(), param(id))
            .unwrap_err();
        assert!(format!("{e:#}").contains("too large"), "{e:#}");
        assert!(start.elapsed() < Duration::from_millis(300));
        assert_eq!(call(1)?.extract_value()?, jvalue!(1));

        // 並行に呼んでも、それぞれの要求に自分の応答が返る
        std::thread::scope(|s| {
            let hs: Vec<_> = (0..8).map(|i| s.spawn(move || call(20 + i))).collect();
            for (i, h) in hs.into_iter().enumerate() {
                assert_eq!(h.join().unwrap().unwrap().extract_value().unwrap(), jvalue!(20 + i as i64));
            }
        });
        Ok(())
    })
}

/// サーバー (別プロセス) を止めて同じ名前で起動し直すと、同じ BrokerProxy でまた呼べる
#[test]
fn ros2_server_restart() -> JuizResult<()> {
    setup();
    let broker_name = test_name(RESTART_PORT);
    let list = |proxy: &CabiBrokerProxy| -> JuizResult<usize> {
        let v = proxy.read("process", "list", HashMap::new())?.extract_value()?;
        Ok(v.as_array().map(|a| a.len()).unwrap_or(0))
    };
    let wait_list = |proxy: &CabiBrokerProxy, server: &mut ServerProcess| -> JuizResult<usize> {
        let deadline = Instant::now() + Duration::from_secs(60);
        loop {
            if let Some(status) = server.0.try_wait()? {
                panic!("juiz server exited ({status})");
            }
            match list(proxy) {
                Ok(n) => return Ok(n),
                Err(e) => {
                    assert!(Instant::now() < deadline, "can not call the server: {e:#}");
                    std::thread::sleep(Duration::from_millis(200));
                }
            }
        }
    };
    let proxy = proxy(&jvalue!({ "name": broker_name, "connect_timeout_ms": 2000 }))?;

    let mut server = ROS2.spawn_server(RESTART_PORT, 8643, true);
    assert_eq!(wait_list(&proxy, &mut server)?, 2);
    drop(server);
    // 止まっている間はエラーになる (待ち続けない)。相手の participant が消えたと知るまでは待ち時間切れになる
    let start = Instant::now();
    assert!(list(&proxy).is_err());
    assert!(start.elapsed() < Duration::from_secs(13), "{:?}", start.elapsed());

    let mut server = ROS2.spawn_server(RESTART_PORT, 8643, true);
    assert_eq!(wait_list(&proxy, &mut server)?, 2);
    Ok(())
}

/// conf に name を書かないサーバーは juiz_<ホスト名>_<pid>:0 の名前になり、その名前で呼べる
#[test]
fn ros2_automatic_name() -> JuizResult<()> {
    setup();
    System::new(jvalue!({
        "name": "ros2_automatic_name_test",
        "option": { "http_broker": { "start": false } },
        "brokers": [ { "type_name": "ros2" } ]
    }))?
    .setup()?
    .run_and_do_once(|system| {
        let brokers = system.core_broker().lock()?.broker_list(false)?;
        let suffix = format!(":0::ros2");
        let id = brokers
            .iter()
            .find(|id| id.ends_with(&suffix))
            .unwrap_or_else(|| panic!("no ros2 broker in {brokers:?}"));
        let name = id
            .rsplit_once("/broker/")
            .and_then(|(_, n)| n.strip_suffix("::ros2"))
            .unwrap_or_else(|| panic!("{id}"));
        assert!(name.starts_with("juiz_"), "{name}");
        assert!(name.ends_with(&format!("_{}:0", std::process::id())), "{name}");
        let proxy = proxy(&jvalue!({ "name": name }))?;
        assert!(proxy.read("system", "uuid", HashMap::new()).is_ok());
        Ok(())
    })
}

/// HTTP で受けた要求を、ros2 の副系へ転送する。HTTP の処理 (tokio) の中から ros2 の BrokerProxy を呼ぶ
#[test]
fn ros2_forward_from_http() -> JuizResult<()> {
    setup();
    let mut sub = ROS2.server_manifest("ros2_forward_sub", FORWARD_SUB_PORT, 8646, false);
    sub["namespace"] = jvalue!("robot1");
    System::new(sub)?.setup()?.run_and_do_once(|_sub| {
        let mut master = ROS2.client_manifest("ros2_forward_master", false);
        master["option"] = jvalue!({ "http_broker": { "start": true, "port": FORWARD_HTTP_PORT } });
        master["brokers"] = jvalue!([{ "type_name": "ros2", "name": test_name(FORWARD_MASTER_PORT) }]);
        master["subsystems"] = jvalue!([{ "type_name": "ros2", "name": test_name(FORWARD_SUB_PORT) }]);
        System::new(master)?.setup()?.run_and_do_once(|master| {
            let ids = master.core_broker().lock()?.process_list(true, None)?;
            let inc0: String = ids
                .iter()
                .find(|id| id.broker_type_name == "ros2" && id.name == "inc0")
                .unwrap_or_else(|| panic!("ros2 inc0 not listed: {ids:?}"))
                .clone()
                .into();
            // HTTP の BrokerProxy は identifier を core:// に直してしまうので、HTTP の要求を直接送る
            let client = reqwest::blocking::Client::new();
            let r = client
                .patch(format!("http://127.0.0.1:{FORWARD_HTTP_PORT}/api/process/call"))
                .query(&[("identifier", inc0.as_str())])
                .json(&jvalue!({ "arg1": 41 }))
                .send()?;
            assert!(r.status().is_success(), "{r:?}");
            assert_eq!(r.json::<Value>()?, jvalue!(42));
            Ok(())
        })
    })
}

