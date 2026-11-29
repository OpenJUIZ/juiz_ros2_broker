//! ROS 2 ブローカーのテストで共通に使うもの
//!
//! 確認の中身はブローカー共通のスイート juiz_broker_suite にある (juiz#522)。
//! ここでは ROS 2 ブローカーを [`ROS2`] として渡す。HTTP のポートは qmp のテストの番号に 600 を足したもの。
//! ブローカーの名前はポートの代わりに `t<ポート>:<TEST_DOMAIN>` にする (名前は `<instance>:<domain_id>`、
//! ros2-broker.md §3)。
#![allow(dead_code, unused_imports)]

pub use juiz_broker_suite::data::{image_of_format, setup_data_processes};
pub use juiz_broker_suite::fixture::target_dir;
pub use juiz_broker_suite::remote::{self, RemoteBroker, ServerProcess};
pub use juiz_broker_suite::support::{args, int_of};

use juiz_core::cabi::CabiBrokerProxy;
use juiz_core::prelude::*;

/// テストの DDS のドメイン。既定の 0 (ROS 2 の既定) と分ける
pub const TEST_DOMAIN: u32 = 77;

/// テストのポートに当たるブローカーの名前
pub fn test_name(port: i64) -> String {
    format!("t{port}:{TEST_DOMAIN}")
}

/// 組み込みにする (rlib としてリンクした入口を登録する、docs/spec/broker-plugin-abi.md §6.4 の 2)。
/// 何度呼んでも 1 度だけ登録する
pub fn register() {
    static REGISTER: std::sync::Once = std::sync::Once::new();
    REGISTER.call_once(|| juiz_core::register_builtin_cabi_broker(juiz_ros2_broker::broker_entry));
}

/// ROS 2 ブローカーのサーバーに繋ぐ CRUD のクライアント (System を通さずに呼ぶとき)
pub fn proxy(manifest: &Value) -> JuizResult<CabiBrokerProxy> {
    let mut m = manifest.clone();
    m["type_name"] = jvalue!("ros2");
    CabiBrokerProxy::from_entry_fn(juiz_ros2_broker::broker_entry, &m)
}

pub const ROS2: RemoteBroker = RemoteBroker {
    type_name: "ros2",
    plugin_name: "juiz_ros2_broker",
    port_offset: 600,
    register,
    new_crud_proxy: |manifest| Ok(Box::new(proxy(manifest)?)),
    // ホストは使わない (127.0.0.1 も localhost も同じサーバーを指す名前にする)
    address: |_host, port| test_name(port),
};
