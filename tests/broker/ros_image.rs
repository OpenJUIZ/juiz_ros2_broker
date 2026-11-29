//! 画像の Topic と sensor_msgs/msg/Image のテスト (ros2-broker.md §7.10、OpenJUIZ/juiz#672)
//!
//! ROS 2 は使わない。ros_topic.rs と同じく、テストの中の rustorb-dds-ros2 の participant を ROS 2 の側にする。
//!
//! - 出す: juiz の `image` の Topic が sensor_msgs/msg/Image として出る (encoding・step・data・frame_id)
//! - 取り込む: sensor_msgs/msg/Image の topic が juiz の `image` の Topic になり、画像のまま届く (bgr8 は rgb8 に)
//! - 対応表で `std_map: false` にすると、今までどおり record (ros2.sensor_msgs.msg.Image) で取り込む

use std::sync::Mutex;
use std::time::{Duration, Instant};

use crate::common::*;
use juiz_core::env_logger;
use juiz_core::prelude::*;
use juiz_sdk::manifests::TopicManifest;
use juiz_sdk::types::{DataType, TypeSchema};
use rustorb_dds::ParticipantConfig;
use rustorb_dds_ros2::{QosProfile, RosParticipant, TypeLibrary, UserData, Value as RosValue};

const ROS_TYPES: &[(&str, &str)] = &[
    ("builtin_interfaces/msg/Time", include_str!("../../ros2_msgs/builtin_interfaces/msg/Time.msg")),
    ("std_msgs/msg/Header", include_str!("../../ros2_msgs/std_msgs/msg/Header.msg")),
    ("sensor_msgs/msg/Image", include_str!("../../ros2_msgs/sensor_msgs/msg/Image.msg")),
];

/// テストの ROS 2 の側
struct RosSide {
    _participant: RosParticipant,
    node: rustorb_dds_ros2::Node,
    library: TypeLibrary,
}

impl RosSide {
    fn new() -> RosSide {
        let participant = RosParticipant::with_config(ParticipantConfig::localhost(TEST_DOMAIN)).unwrap();
        let node = participant.create_node("/", "image_tester").unwrap();
        let mut library = TypeLibrary::new();
        for (n, t) in ROS_TYPES {
            library.add_text(n, t).unwrap();
        }
        RosSide { _participant: participant, node, library }
    }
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

fn wait_for(what: &str, mut f: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(20);
    while !f() {
        assert!(Instant::now() < deadline, "timeout waiting for {what}");
        std::thread::sleep(Duration::from_millis(50));
    }
}

fn image_schema() -> TypeSchema {
    TypeSchema::from_data_type(&DataType::Image).unwrap()
}

/// 4x2 の rgb8 (画素 (x, y) は [v, x, y])
fn make_image(args: CapsuleMap) -> JuizResult<Capsule> {
    let v = args.get("v")?.lock_as_value(|v| v.as_i64().unwrap_or(0))? as u8;
    let img = image::RgbImage::from_fn(4, 2, |x, y| image::Rgb([v, x as u8, y as u8]));
    Ok(Capsule::from(image::DynamicImage::ImageRgb8(img)))
}

static IMAGES: Mutex<Vec<(u32, u32, Vec<u8>)>> = Mutex::new(Vec::new());
static RECORDS: Mutex<Vec<Value>> = Mutex::new(Vec::new());

fn record_image(args: CapsuleMap) -> JuizResult<Capsule> {
    let got = args.get("img")?.lock_as_image(|img| (img.width(), img.height(), img.to_rgb8().into_raw()))?;
    IMAGES.lock().unwrap().push(got);
    Ok(jvalue!(null).into())
}

fn record_value(args: CapsuleMap) -> JuizResult<Capsule> {
    let v = args.get("msg")?.lock_as_value(|v| v.clone())?;
    RECORDS.lock().unwrap().push(v);
    Ok(jvalue!(null).into())
}

fn ros_image(encoding: &str, width: u64, height: u64, step: u64, data: Vec<u8>) -> RosValue {
    RosValue::Struct(vec![
        ("height".into(), RosValue::UInt(height)),
        ("width".into(), RosValue::UInt(width)),
        ("encoding".into(), RosValue::String(encoding.into())),
        ("step".into(), RosValue::UInt(step)),
        ("data".into(), RosValue::Bytes(data)),
    ])
}

/// 出す・取り込む: 画像の Topic が sensor_msgs/msg/Image として出て、sensor_msgs/msg/Image が画像として届く
#[test]
fn images_go_both_ways() -> JuizResult<()> {
    let _ = env_logger::try_init();
    register();
    let name = test_name(8707);
    System::new(jvalue!({
        "name": "ros2_image",
        "option": { "http_broker": { "start": false } },
        "brokers": [ {
            "type_name": "ros2", "name": name,
            "ros2": {
                "topics": [
                    { "juiz": "camera/image", "direction": "to_ros", "frame_id": "camera_optical" },
                    { "juiz": "image_in", "ros_name": "/image_in", "direction": "from_ros", "type": "sensor_msgs/msg/Image" }
                ]
            }
        } ]
    }))?
    .setup()?
    .run_and_do_once(|system| {
        // 取り込む Topic の型は image
        {
            let cb = system.core_broker().lock()?;
            assert!(cb.worker().store().topics.contains_key("image_in"));
        }
        register_factories(
            system,
            vec![
                (
                    ProcessManifest::new("ri_camera").use_memo(false).add_int_arg("v", "", 0).set_output_schema(Some(image_schema()))?,
                    make_image,
                ),
                (ProcessManifest::new("ri_record").use_memo(false).add_image_arg("img", ""), record_image),
            ],
        )?;
        let listener = create(system, "ri_record", "listener0")?;
        system
            .core_broker()
            .lock_mut()?
            .worker_mut()
            .process_subscribe_topic(listener.clone(), &"img".to_owned(), TopicManifest::new("image_in"))?;
        let camera = create(system, "ri_camera", "camera0")?;
        system.core_broker().lock_mut()?.worker_mut().process_publish_topic(camera.clone(), TopicManifest::new("camera/image"))?;

        let ros = RosSide::new();
        let image_type = ros.library.message("sensor_msgs/msg/Image").unwrap();

        // 出す: rgb8 のまま、画素を変えずに
        let sub = ros.node.create_subscription("/camera/image", &image_type, &QosProfile::DEFAULT, &UserData::new()).unwrap();
        camera.lock_mut()?.p_apply("v", jvalue!(9).into())?;
        let mut got = None;
        wait_for("the image on /camera/image", || {
            let _ = camera.lock().unwrap().execute();
            if let Some((v, _)) = sub.take().unwrap().into_iter().next() {
                got = Some(v);
            }
            got.is_some()
        });
        let v = got.unwrap();
        assert_eq!(v.get("encoding"), Some(&RosValue::String("rgb8".into())));
        assert_eq!((v.get("width"), v.get("height"), v.get("step")), (Some(&RosValue::UInt(4)), Some(&RosValue::UInt(2)), Some(&RosValue::UInt(12))));
        let expected = image::RgbImage::from_fn(4, 2, |x, y| image::Rgb([9, x as u8, y as u8])).into_raw();
        assert_eq!(v.get("data"), Some(&RosValue::Bytes(expected)));
        assert_eq!(v.get("header").and_then(|h| h.get("frame_id")), Some(&RosValue::String("camera_optical".into())));

        // 取り込む: bgr8 (行の終わりに 2 バイトの余白) を rgb8 の画像で受ける
        let ros_pub = ros.node.create_publisher("/image_in", &image_type, &QosProfile::DEFAULT, &UserData::new()).unwrap();
        let msg = ros_image("bgr8", 2, 2, 8, vec![1, 2, 3, 4, 5, 6, 0, 0, 7, 8, 9, 10, 11, 12, 0, 0]);
        wait_for("the image from ROS 2", || {
            ros_pub.publish(&msg).unwrap();
            !IMAGES.lock().unwrap().is_empty()
        });
        assert_eq!(IMAGES.lock().unwrap()[0], (2, 2, vec![3, 2, 1, 6, 5, 4, 9, 8, 7, 12, 11, 10]));
        Ok(())
    })
}

/// 対応表で `std_map: false` にした sensor_msgs/msg/Image は record で取り込む (header なども届く)
#[test]
fn images_as_records_with_the_type_map() -> JuizResult<()> {
    let _ = env_logger::try_init();
    register();
    let dir = std::env::temp_dir().join(format!("juiz_ros2_image_map_{}", std::process::id()));
    std::fs::create_dir_all(&dir)?;
    let map = dir.join("map.yaml");
    std::fs::write(&map, "format: 1\ntypes:\n  - ros: sensor_msgs/msg/Image\n    std_map: false\n")?;
    let name = test_name(8708);
    System::new(jvalue!({
        "name": "ros2_image_record",
        "option": { "http_broker": { "start": false } },
        "brokers": [ {
            "type_name": "ros2", "name": name,
            "ros2": {
                "type_maps": [ map.to_string_lossy() ],
                "topics": [
                    { "juiz": "image_rec", "ros_name": "/image_rec", "direction": "from_ros", "type": "sensor_msgs/msg/Image" }
                ]
            }
        } ]
    }))?
    .setup()?
    .run_and_do_once(|system| {
        {
            let cb = system.core_broker().lock()?;
            let types = cb.type_list()?;
            let t = types.iter().find(|t| t.name == "ros2.sensor_msgs.msg.Image").expect("Image is a record");
            assert_eq!(t.used_by, vec!["topic:image_rec".to_owned()]);
        }
        register_factories(system, vec![(ProcessManifest::new("rr_record").use_memo(false).add_object_arg("msg", "", jvalue!({})), record_value)])?;
        let listener = create(system, "rr_record", "listener0")?;
        system
            .core_broker()
            .lock_mut()?
            .worker_mut()
            .process_subscribe_topic(listener.clone(), &"msg".to_owned(), TopicManifest::new("image_rec"))?;
        let ros = RosSide::new();
        let image_type = ros.library.message("sensor_msgs/msg/Image").unwrap();
        let ros_pub = ros.node.create_publisher("/image_rec", &image_type, &QosProfile::DEFAULT, &UserData::new()).unwrap();
        let msg = ros_image("32FC1", 1, 1, 4, vec![0, 0, 128, 63]);
        wait_for("the record from ROS 2", || {
            ros_pub.publish(&msg).unwrap();
            !RECORDS.lock().unwrap().is_empty()
        });
        let v = RECORDS.lock().unwrap()[0].clone();
        assert_eq!(v["encoding"], jvalue!("32FC1"));
        assert_eq!(v["width"], jvalue!(1));
        Ok(())
    })
}
