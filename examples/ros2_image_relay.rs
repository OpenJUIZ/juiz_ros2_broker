//! 画像など大きなデータの ROS 2 との確認とベンチに使う juiz のアプリ (scripts/ros2-image-bench.py、CI の ros:jazzy の
//! ジョブ。ros2-broker.md §7.10、OpenJUIZ/juiz#672)
//!
//! ```sh
//! # ROS 2 ブローカーを組み込んだ System を動かす (ROS_DOMAIN_ID のドメイン。ROS 2 を source した環境で)
//! cargo run --release --example ros2_image_relay
//! ```
//!
//! - `/image_in` (sensor_msgs/msg/Image) を juiz の `image` の Topic `image_in` に取り込み、画像を受けてそのまま返す
//!   Process を通して、`image_out` (`image`) を `/image_out` (sensor_msgs/msg/Image) に出す (画像の速い道)
//! - `/cloud_in` (sensor_msgs/msg/PointCloud2) をレコード `ros2.sensor_msgs.msg.PointCloud2` で取り込み、同じく
//!   そのまま返す Process を通して `/cloud_out` に出す (値の道、§7.10.3)
//!
//! 起動して取り込み・出す用意ができたら `READY` を標準出力に書く。

use std::io::Write;

use juiz_core::prelude::*;
use juiz_sdk::manifests::TopicManifest;
use juiz_sdk::types::{DataType, TypeSchema};

/// 画像をそのまま返す
fn relay_image(a: CapsuleMap) -> JuizResult<Capsule> {
    let img = a.get("img")?.lock_as_image(|img| img.clone())?;
    Ok(Capsule::from(img))
}

/// 値をそのまま返す
fn relay_value(a: CapsuleMap) -> JuizResult<Capsule> {
    let v = a.get("msg")?.lock_as_value(|v| v.clone())?;
    Ok(v.into())
}

fn main() -> JuizResult<()> {
    let _ = juiz_core::env_logger::try_init();
    juiz_core::register_builtin_cabi_broker(juiz_ros2_broker::broker_entry);
    let domain = std::env::var("ROS_DOMAIN_ID").ok().and_then(|d| d.parse::<u32>().ok()).unwrap_or(0);
    let cloud = juiz_idl::ros2::import_message(
        "sensor_msgs/msg/PointCloud2",
        &juiz_idl::ros2::Ros2ImportOptions::default().with_ament_prefix_path(),
    )
    .expect("sensor_msgs/msg/PointCloud2 (source ROS 2 first)");
    let cloud = TypeSchema::from_data_type(&cloud)?;
    let image = TypeSchema::from_data_type(&DataType::Image)?;
    System::new(jvalue!({
        "name": "ros2_image_relay",
        "option": { "http_broker": { "start": false } },
        "brokers": [ {
            "type_name": "ros2", "name": format!("image_relay:{domain}"),
            "ros2": {
                "node_name": "juiz_image_relay",
                "export": "listed",
                "topics": [
                    { "juiz": "image_in", "ros_name": "/image_in", "direction": "from_ros", "type": "sensor_msgs/msg/Image" },
                    { "juiz": "image_out", "ros_name": "/image_out", "direction": "to_ros", "frame_id": "juiz" },
                    { "juiz": "cloud_in", "ros_name": "/cloud_in", "direction": "from_ros", "type": "sensor_msgs/msg/PointCloud2" },
                    { "juiz": "cloud_out", "ros_name": "/cloud_out", "direction": "to_ros", "type": "sensor_msgs/msg/PointCloud2" }
                ]
            }
        } ]
    }))?
    .setup()?
    .run_and_do(|system| {
        let factories: Vec<(ProcessManifest, fn(CapsuleMap) -> JuizResult<Capsule>)> = vec![
            (
                ProcessManifest::new("relay_image").use_memo(false).add_image_arg("img", "").set_output_schema(Some(image.clone()))?,
                relay_image,
            ),
            (
                ProcessManifest::new("relay_cloud")
                    .use_memo(false)
                    .add_typed_arg("msg", "", cloud.clone(), jvalue!({}))?
                    .set_output_schema(Some(cloud.clone()))?,
                relay_value,
            ),
        ];
        {
            let mut cb = system.core_broker().lock_mut()?;
            for (manifest, function) in factories {
                let type_name = manifest.type_name.clone();
                let pf = process_factory_create(manifest, function)?;
                cb.worker_mut().store_mut().processes.register_factory(&type_name, pf)?;
            }
            for (t, arg, from, to) in [("relay_image", "img", "image_in", "image_out"), ("relay_cloud", "msg", "cloud_in", "cloud_out")] {
                let p = cb.worker_mut().create_process_ref(&ProcessManifest::new(t).name(&format!("{t}0")).use_memo(false))?;
                cb.worker_mut().process_subscribe_topic(p.clone(), &arg.to_owned(), TopicManifest::new(from))?;
                cb.worker_mut().process_publish_topic(p, TopicManifest::new(to))?;
            }
        }
        println!("READY");
        let _ = std::io::stdout().flush();
        loop {
            std::thread::sleep(std::time::Duration::from_secs(1));
        }
    })
}
