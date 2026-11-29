//! ROS 2 ブローカー経由で別の System の Process / Container を操作するテスト
//!
//! 中身はブローカー共通のスイート (juiz_broker_suite::remote、juiz#522)。qmp・Zenoh と同じ確かめ (docs/spec/ros2-broker.md §11)。
//! - 同じプロセス内: System 自身の ROS 2 ブローカーに ros2 の BrokerProxy で繋ぎ、
//!   ROS 2 のクライアント → ROS 2 のサーバー → CRUDBroker → CoreBroker の経路を通す。
//! - 別プロセス: juiz コマンドに ros2 のプラグインを読ませてサーバーを起動し、
//!   テスト側の System から ros2 の BrokerProxy で Operation を呼ぶ。
//!   プラグインは `cargo test -p juiz_ros2_broker` が juiz_core の feature なしで作るので、
//!   既定の feature の juiz に feature なしのプラグインを読ませる確かめ (juiz#450) も兼ねる。
//! - 画像・数の配列・Topic の push を生バイトのフレームで送る (juiz#234)。大きなフレームは DDS の DATA_FRAG で分けて送られる。
//!
//! プラグイン (juiz_ros2_broker, increment_process, example_container, timer_ec) と juiz コマンドは
//! JUIZ_BROKER_SUITE_TARGET_DIR にビルドされている前提 (scripts/test.sh、CI も同じ)。

use crate::common::*;
use juiz_core::env_logger;
use juiz_core::prelude::*;

#[test]
fn broker_api_in_same_process() -> JuizResult<()> {
    let _ = env_logger::try_init();
    remote::broker_api_in_same_process(&ROS2)
}

#[test]
fn broker_api_between_processes() -> JuizResult<()> {
    let _ = env_logger::try_init();
    remote::broker_api_between_processes(&ROS2)
}

#[test]
fn sends_images_and_arrays_as_frames() -> JuizResult<()> {
    let _ = env_logger::try_init();
    remote::sends_images_and_arrays(&ROS2)
}
