//! ROS 2 ブローカーのテスト
//!
//! どのブローカーでも成り立つ確認の中身はブローカー共通のスイート juiz_broker_suite にあり (juiz#522)、
//! ここではそれを ROS 2 ブローカーで走らせる分と、ROS 2 ブローカーだけの確認を置く。
//! tests/ 直下のファイルは 1 本ずつ別のバイナリになり、それぞれがクレートと依存を丸ごとリンクするので、
//! テストはすべてこの 1 本のバイナリにまとめている (juiz#523)。新しいテストはこのディレクトリに
//! ファイルを置き、ここに `mod` を足すこと。
//!
//! ```sh
//! cargo test --test broker -- error_handling:: --test-threads=1
//! ```
//!
//! テストは固定の HTTP のポートと DDS のドメイン ([`common::TEST_DOMAIN`]) を使うので `--test-threads=1` で走らせる。
//! 発見はループバックだけにする (scripts/test.sh が ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST にする)。

mod common;

mod api;
mod builtin;
mod composite;
mod container_model;
mod datatype;
mod error_handling;
mod namespace;
mod ros_generic;
mod ros_image;
mod ros_service;
mod ros_topic;
mod ros_type_description;
mod transformations;
