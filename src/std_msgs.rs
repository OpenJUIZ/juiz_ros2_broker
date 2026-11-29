//! 同梱する ROS 2 の標準メッセージの .msg (ros2-broker.md §7.1・§7.6)
//!
//! datatype.md §25.2 の置き換え表の型と、それが参照する型、基本型の Topic を出すときの std_msgs の型、
//! 画像など大きなデータの型 (sensor_msgs の Image・CompressedImage・PointCloud2・PointField、§7.10)。
//! ROS 2 Jazzy の ros2/common_interfaces・ros2/rcl_interfaces のファイルをそのまま入れた (Apache-2.0、NOTICE)。
//! 探し先 (conf の msg_paths、AMENT_PREFIX_PATH) にファイルがあれば、そちらが先。

/// (ROS の型, .msg の文)
pub const BUNDLED: &[(&str, &str)] = &[
    ("builtin_interfaces/msg/Duration", include_str!("../ros2_msgs/builtin_interfaces/msg/Duration.msg")),
    ("builtin_interfaces/msg/Time", include_str!("../ros2_msgs/builtin_interfaces/msg/Time.msg")),
    ("geometry_msgs/msg/Point", include_str!("../ros2_msgs/geometry_msgs/msg/Point.msg")),
    ("geometry_msgs/msg/Pose", include_str!("../ros2_msgs/geometry_msgs/msg/Pose.msg")),
    ("geometry_msgs/msg/PoseStamped", include_str!("../ros2_msgs/geometry_msgs/msg/PoseStamped.msg")),
    ("geometry_msgs/msg/Quaternion", include_str!("../ros2_msgs/geometry_msgs/msg/Quaternion.msg")),
    ("geometry_msgs/msg/Transform", include_str!("../ros2_msgs/geometry_msgs/msg/Transform.msg")),
    ("geometry_msgs/msg/TransformStamped", include_str!("../ros2_msgs/geometry_msgs/msg/TransformStamped.msg")),
    ("geometry_msgs/msg/Twist", include_str!("../ros2_msgs/geometry_msgs/msg/Twist.msg")),
    ("geometry_msgs/msg/Vector3", include_str!("../ros2_msgs/geometry_msgs/msg/Vector3.msg")),
    ("sensor_msgs/msg/CompressedImage", include_str!("../ros2_msgs/sensor_msgs/msg/CompressedImage.msg")),
    ("sensor_msgs/msg/Image", include_str!("../ros2_msgs/sensor_msgs/msg/Image.msg")),
    ("sensor_msgs/msg/Imu", include_str!("../ros2_msgs/sensor_msgs/msg/Imu.msg")),
    ("sensor_msgs/msg/LaserScan", include_str!("../ros2_msgs/sensor_msgs/msg/LaserScan.msg")),
    ("sensor_msgs/msg/PointCloud2", include_str!("../ros2_msgs/sensor_msgs/msg/PointCloud2.msg")),
    ("sensor_msgs/msg/PointField", include_str!("../ros2_msgs/sensor_msgs/msg/PointField.msg")),
    ("sensor_msgs/msg/Range", include_str!("../ros2_msgs/sensor_msgs/msg/Range.msg")),
    ("std_msgs/msg/Bool", include_str!("../ros2_msgs/std_msgs/msg/Bool.msg")),
    ("std_msgs/msg/Float32", include_str!("../ros2_msgs/std_msgs/msg/Float32.msg")),
    ("std_msgs/msg/Float64", include_str!("../ros2_msgs/std_msgs/msg/Float64.msg")),
    ("std_msgs/msg/Header", include_str!("../ros2_msgs/std_msgs/msg/Header.msg")),
    ("std_msgs/msg/Int32", include_str!("../ros2_msgs/std_msgs/msg/Int32.msg")),
    ("std_msgs/msg/Int64", include_str!("../ros2_msgs/std_msgs/msg/Int64.msg")),
    ("std_msgs/msg/String", include_str!("../ros2_msgs/std_msgs/msg/String.msg")),
];

/// ROS 2 の型記述サービス (REP-2016、ros2-broker.md §7.7) の型。ROS 2 Jazzy の ros2/rcl_interfaces の
/// type_description_interfaces のファイルをそのまま入れた (Apache-2.0、NOTICE)
pub const TYPE_DESCRIPTION: &[(&str, &str)] = &[
    ("type_description_interfaces/msg/Field", include_str!("../ros2_msgs/type_description_interfaces/msg/Field.msg")),
    ("type_description_interfaces/msg/FieldType", include_str!("../ros2_msgs/type_description_interfaces/msg/FieldType.msg")),
    (
        "type_description_interfaces/msg/IndividualTypeDescription",
        include_str!("../ros2_msgs/type_description_interfaces/msg/IndividualTypeDescription.msg"),
    ),
    ("type_description_interfaces/msg/KeyValue", include_str!("../ros2_msgs/type_description_interfaces/msg/KeyValue.msg")),
    (
        "type_description_interfaces/msg/TypeDescription",
        include_str!("../ros2_msgs/type_description_interfaces/msg/TypeDescription.msg"),
    ),
    ("type_description_interfaces/msg/TypeSource", include_str!("../ros2_msgs/type_description_interfaces/msg/TypeSource.msg")),
    (
        "type_description_interfaces/srv/GetTypeDescription",
        include_str!("../ros2_msgs/type_description_interfaces/srv/GetTypeDescription.srv"),
    ),
];

/// juiz_msgs (ros2/juiz_msgs、ros2-broker.md §8.1) の .msg
pub const JUIZ_MSGS: &[(&str, &str)] = &[("juiz_msgs/msg/Value", include_str!("../ros2/juiz_msgs/msg/Value.msg"))];

/// juiz_msgs の .srv
pub const JUIZ_SRVS: &[(&str, &str)] =
    &[("juiz_msgs/srv/GetSchema", include_str!("../ros2/juiz_msgs/srv/GetSchema.srv"))];

/// 汎用の型 (§8)
pub const VALUE: &str = "juiz_msgs/msg/Value";
/// 型の名前から schema を引くサービスの型 (§8.3)
pub const GET_SCHEMA: &str = "juiz_msgs/srv/GetSchema";
