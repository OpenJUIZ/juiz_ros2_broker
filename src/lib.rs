//! ROS 2 ブローカー (OpenJUIZ/juiz の docs/spec/ros2-broker.md)
//!
//! DDS は rustorb-dds。役目は 2 つある。
//!
//! 1. juiz 同士の通り道 (§4): CRUD のフレーム (docs/spec/large-data.md §3、先頭は "JZF1") を 1 つ丸ごと
//!    DDS-RPC の要求に載せ、応答のフレームを 1 つ受け取る。トピックは `juiz/v1/<instance>/crud_Request` と
//!    `_Reply`、型は `juiz::v1::Frame { sequence<octet> data; }`。ROS 2 の道具には見えない。
//! 2. ROS 2 の Topic の層 (§5〜§9、Step 4 #669): broker-plugin-abi.md §16 の Topic の口で、juiz の型付きの Topic を
//!    ROS 2 の topic `rt/<ns>/<topic>` として書き、conf の `ros2.topics` に並べた ROS 2 の topic を juiz の Topic に
//!    届ける。ブローカーは ROS 2 のノード 1 つとして見える ([`topics`])。
//!
//! ブローカーのプラグインの C ABI (docs/spec/broker-plugin-abi.md) で作る。フレームを作る・読む、自分宛ての ID の
//! 書き換え、`CRUDBroker` への振り分け、エラー応答はホスト (juiz_core) がし、ここはフレームのバイト列を DDS で
//! 運ぶことだけをする。juiz_core には依存しない。
//!
//! - プラグインとして読ませる: feature `plugin` (既定オン) の cdylib が `broker_factory_cabi` を持つ。
//! - 組み込みにする: `juiz_core::register_builtin_cabi_broker(juiz_ros2_broker::broker_entry)` を
//!   System の setup() の前に呼ぶ。

use std::time::Duration;

use juiz_sdk::broker_cabi::{BrokerError, BrokerPlugin, ServerHost};
use serde_json::Value;

mod client;
mod conf;
mod convert;
mod frame;
mod image;
mod name;
mod participant;
pub mod schema_service;
mod server;
mod services;
mod std_msgs;
mod topics;
pub mod type_description;
mod type_map;

pub use name::BrokerName;

/// ブローカーの種類名
pub const TYPE_NAME: &str = "ros2";

/// manifest に timeout_ms が無いときの応答の待ち時間 (§4.3)
pub(crate) const DEFAULT_TIMEOUT: Duration = Duration::from_secs(10);
/// manifest に connect_timeout_ms が無いときの相手を待つ時間 (§4.3)
pub(crate) const DEFAULT_CONNECT_TIMEOUT: Duration = Duration::from_secs(5);

/// ROS 2 ブローカー。[`BrokerPlugin`] の実装
pub struct Ros2Broker;

impl BrokerPlugin for Ros2Broker {
    const TYPE_NAME: &'static str = TYPE_NAME;
    // ポートは無い (§3)。info に default_port を書かない
    const DEFAULT_PORT: Option<u16> = None;
    type Server = server::Server;
    type Client = client::Client;

    fn start(manifest: Value, host: ServerHost) -> Result<(server::Server, String), BrokerError> {
        server::start(&manifest, host)
    }

    fn connect(manifest: Value) -> Result<client::Client, BrokerError> {
        client::Client::connect(&manifest)
    }
}

// 入口の表を返す関数。組み込みにするときは register_builtin_cabi_broker にこれを渡す
juiz_sdk::define_broker_entry!(Ros2Broker, pub fn broker_entry);

/// プラグイン (libjuiz_ros2_broker.so など) として読み込まれたときの入口 (broker-plugin-abi.md §3.1)。
/// feature plugin (既定オン) のときだけ置く。組み込むときは default-features = false にすれば、
/// ほかのブローカーの同じ名前の入口 (#[no_mangle]) と 1 つのバイナリの中でぶつからない (juiz#491)
#[cfg(feature = "plugin")]
#[unsafe(no_mangle)]
pub extern "C" fn broker_factory_cabi() -> *const juiz_sdk::broker_cabi::JuizBrokerEntry {
    broker_entry()
}

/// juiz 同士の要求のトピック (§4.1)。要求と応答の順
pub(crate) fn crud_topics(instance: &str) -> (String, String) {
    (
        format!("juiz/v1/{instance}/crud_Request"),
        format!("juiz/v1/{instance}/crud_Reply"),
    )
}

/// manifest の `<key>` (ミリ秒、正の整数)。書いていなければ default
pub(crate) fn millis(manifest: &Value, key: &str, default: Duration) -> Result<Duration, BrokerError> {
    match manifest.get(key) {
        None | Some(Value::Null) => Ok(default),
        Some(ms) => match ms.as_u64() {
            Some(ms) if ms > 0 => Ok(Duration::from_millis(ms)),
            _ => Err(BrokerError::error(format!("{key} must be a positive integer ({ms})"))),
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn topics_of_an_instance() {
        assert_eq!(
            crud_topics("robot1"),
            ("juiz/v1/robot1/crud_Request".to_owned(), "juiz/v1/robot1/crud_Reply".to_owned())
        );
    }

    #[test]
    fn millis_values() {
        let d = Duration::from_secs(1);
        assert_eq!(millis(&json!({}), "timeout_ms", d).unwrap(), d);
        assert_eq!(millis(&json!({"timeout_ms": 20}), "timeout_ms", d).unwrap(), Duration::from_millis(20));
        assert!(millis(&json!({"timeout_ms": 0}), "timeout_ms", d).is_err());
        assert!(millis(&json!({"timeout_ms": "x"}), "timeout_ms", d).is_err());
    }

    #[test]
    fn entry_has_the_type_name() {
        let entry = broker_entry();
        assert!(!entry.is_null());
        // SAFETY: 表は static
        let entry = unsafe { &*entry };
        assert_eq!(entry.abi_version, juiz_sdk::broker_cabi::BROKER_ABI_VERSION);
    }
}
