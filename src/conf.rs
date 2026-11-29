//! conf の `ros2:` (ros2-broker.md §6)。ROS 2 の Topic の層の設定
//!
//! サーバー (conf の `brokers` の項目) の manifest の `ros2:` だけを読む。相対パス (`msg_paths`・`type_maps`) は
//! ホストが manifest に足す `conf_dir` (conf の親ディレクトリの絶対パス、broker-plugin-abi.md §16.9) からの相対、
//! `conf_dir` が無ければカレントディレクトリからの相対。

use std::collections::HashSet;
use std::path::{Path, PathBuf};

use juiz_sdk::broker_cabi::BrokerError;
use juiz_sdk::log;
use rustorb_dds_ros2::QosProfile;
use serde_json::{Map, Value};

/// 出す Topic の決まり方 (§5.1)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Export {
    Typed,
    Listed,
    None,
}

/// `topics[].direction`
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    ToRos,
    FromRos,
    Both,
    None,
}

impl Direction {
    pub fn to_ros(self) -> bool {
        matches!(self, Direction::ToRos | Direction::Both)
    }

    pub fn from_ros(self) -> bool {
        matches!(self, Direction::FromRos | Direction::Both)
    }
}

/// `topics` の項目 1 つ
#[derive(Clone, Debug, PartialEq)]
pub struct TopicEntry {
    /// juiz の Topic の名前
    pub juiz: String,
    pub direction: Direction,
    /// ROS 名 (頭に `/` を付けたもの)。取り込むときは必須
    pub ros_name: Option<String>,
    /// ROS の型 (`pkg/msg/Name`)。取り込むときに省けば、書き手のノードの型記述サービスから取る (§7.7)。
    /// 出すときに書けば、その型で出す
    pub ros_type: Option<String>,
    /// 全体の `qos` に重ねる QoS
    pub qos: Option<Value>,
    /// 画像の Topic を sensor_msgs/msg/Image で出すときの header.frame_id (§7.10、既定は空)
    pub frame_id: String,
}

/// `services[].direction` (§17.1)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ServiceDirection {
    ToRos,
    FromRos,
    None,
}

/// `services` の項目 1 つ (§17.1)
#[derive(Clone, Debug, PartialEq)]
pub struct ServiceEntry {
    /// juiz の Process の名前 (取り込むときは作る Process の名前、出すときは Process の完全な名前)
    pub juiz: String,
    pub direction: ServiceDirection,
    /// ROS 名 (頭に `/` を付けたもの)。取り込むときは必須
    pub ros_name: Option<String>,
    /// ROS の型 (`pkg/srv/Name`)。取り込むときは必須。出すときに省けば Process の型から作る (§17.4)
    pub ros_type: Option<String>,
    /// 応答の待ち時間 (取り込むときだけ)。無ければブローカーの timeout_ms
    pub timeout: Option<std::time::Duration>,
}

/// `ros2:` の全体
#[derive(Clone, Debug)]
pub struct Ros2Conf {
    pub export: Export,
    /// 出す topic の ROS 名の頭 (`/` か `/a/b`)
    pub ros_namespace: String,
    pub node_name: Option<String>,
    pub generic_value: bool,
    /// 型の名前から schema を返すサービス /juiz/get_schema を出す (§8.3、既定 true)
    pub schema_service: bool,
    /// ノードの型記述サービス ~/get_type_description を出す (§7.7、既定 true)
    pub type_description_service: bool,
    pub from_juiz: bool,
    pub msg_paths: Vec<PathBuf>,
    pub type_maps: Vec<PathBuf>,
    pub qos: QosProfile,
    pub topics: Vec<TopicEntry>,
    /// 出す Process の決まり方 (§17.3、既定 listed)
    pub export_services: Export,
    pub services: Vec<ServiceEntry>,
}

const KEYS: [&str; 13] = [
    "export_services",
    "services",
    "export",
    "ros_namespace",
    "node_name",
    "generic_value",
    "schema_service",
    "type_description_service",
    "from_juiz",
    "msg_paths",
    "type_maps",
    "qos",
    "topics",
];
const TOPIC_KEYS: [&str; 6] = ["juiz", "direction", "ros_name", "type", "qos", "frame_id"];
const SERVICE_KEYS: [&str; 5] = ["juiz", "direction", "ros_name", "type", "timeout_ms"];
const QOS_KEYS: [&str; 5] = ["profile", "reliability", "durability", "history", "depth"];

fn err(message: impl Into<String>) -> BrokerError {
    BrokerError::error(format!("ros2: {}", message.into()))
}

fn warn_unknown(obj: &Map<String, Value>, known: &[&str], at: &str) {
    for k in obj.keys() {
        if !known.contains(&k.as_str()) {
            log::warn!("juiz_ros2_broker: unknown key '{k}' in {at} is ignored");
        }
    }
}

fn get_str<'a>(obj: &'a Map<String, Value>, key: &str, at: &str) -> Result<Option<&'a str>, BrokerError> {
    match obj.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::String(s)) => Ok(Some(s)),
        Some(v) => Err(err(format!("{at}.{key} must be a string ({v})"))),
    }
}

fn get_bool(obj: &Map<String, Value>, key: &str, at: &str) -> Result<bool, BrokerError> {
    match obj.get(key) {
        None | Some(Value::Null) => Ok(false),
        Some(Value::Bool(b)) => Ok(*b),
        Some(v) => Err(err(format!("{at}.{key} must be true or false ({v})"))),
    }
}

fn get_paths(obj: &Map<String, Value>, key: &str, base: &Path) -> Result<Vec<PathBuf>, BrokerError> {
    let items = match obj.get(key) {
        None | Some(Value::Null) => return Ok(Vec::new()),
        Some(Value::String(s)) => vec![Value::String(s.clone())],
        Some(Value::Array(a)) => a.clone(),
        Some(v) => return Err(err(format!("ros2.{key} must be a list of paths ({v})"))),
    };
    items
        .iter()
        .map(|i| match i {
            Value::String(s) => Ok(base.join(s)),
            v => Err(err(format!("ros2.{key} must be a list of paths ({v})"))),
        })
        .collect()
}

/// `qos` を `base` に重ねる (§5.4。`profile` を先に当て、個別の項目で上書きする)
pub fn apply_qos(base: QosProfile, qos: &Value, at: &str) -> Result<QosProfile, BrokerError> {
    let Value::Object(obj) = qos else {
        return Err(err(format!("{at} must be a map ({qos})")));
    };
    warn_unknown(obj, &QOS_KEYS, at);
    let mut q = match get_str(obj, "profile", at)? {
        Some(p) => QosProfile::from_name(p).map_err(|e| err(format!("{at}.profile: {e}")))?,
        None => base,
    };
    match get_str(obj, "reliability", at)? {
        Some("reliable") => q.reliable = true,
        Some("best_effort") => q.reliable = false,
        Some(v) => return Err(err(format!("{at}.reliability must be reliable or best_effort ({v})"))),
        None => {}
    }
    match get_str(obj, "durability", at)? {
        Some("volatile") => q.transient_local = false,
        Some("transient_local") => q.transient_local = true,
        Some(v) => return Err(err(format!("{at}.durability must be volatile or transient_local ({v})"))),
        None => {}
    }
    match get_str(obj, "history", at)? {
        Some("keep_all") => q.depth = None,
        Some("keep_last") => q.depth = Some(q.depth.unwrap_or(10)),
        Some(v) => return Err(err(format!("{at}.history must be keep_last or keep_all ({v})"))),
        None => {}
    }
    match obj.get("depth") {
        None | Some(Value::Null) => {}
        Some(d) => match d.as_u64() {
            Some(d) if d > 0 => q.depth = Some(d as usize),
            _ => return Err(err(format!("{at}.depth must be a positive integer ({d})"))),
        },
    }
    Ok(q)
}

/// ROS 名を `/` で始まる形にする
pub fn absolute_ros_name(name: &str) -> String {
    if name.starts_with('/') {
        name.to_owned()
    } else {
        format!("/{name}")
    }
}

impl Ros2Conf {
    /// manifest (サーバーの conf の項目) から読む。`ros2:` が無ければ既定
    pub fn from_manifest(manifest: &Value) -> Result<Ros2Conf, BrokerError> {
        let base = match manifest.get("conf_dir").and_then(Value::as_str) {
            Some(d) => PathBuf::from(d),
            None => std::env::current_dir().unwrap_or_else(|_| PathBuf::from(".")),
        };
        let empty = Map::new();
        let obj = match manifest.get("ros2") {
            None | Some(Value::Null) => &empty,
            Some(Value::Object(o)) => o,
            Some(v) => return Err(err(format!("ros2 must be a map ({v})"))),
        };
        warn_unknown(obj, &KEYS, "ros2");
        let export = match get_str(obj, "export", "ros2")? {
            None | Some("typed") => Export::Typed,
            Some("listed") => Export::Listed,
            Some("none") => Export::None,
            Some(v) => return Err(err(format!("ros2.export must be typed, listed or none ({v})"))),
        };
        let ros_namespace = match get_str(obj, "ros_namespace", "ros2")? {
            None | Some("") | Some("/") => "/".to_owned(),
            Some(ns) => {
                let ns = absolute_ros_name(ns.trim_end_matches('/'));
                rustorb_dds_ros2::names::validate_namespace(&ns)
                    .map_err(|e| err(format!("ros2.ros_namespace '{ns}': {e}")))?;
                ns
            }
        };
        let node_name = get_str(obj, "node_name", "ros2")?.map(str::to_owned);
        if let Some(n) = &node_name {
            rustorb_dds_ros2::names::validate_node_name(n).map_err(|e| err(format!("ros2.node_name '{n}': {e}")))?;
        }
        let qos = match obj.get("qos") {
            None | Some(Value::Null) => QosProfile::DEFAULT,
            Some(q) => apply_qos(QosProfile::DEFAULT, q, "ros2.qos")?,
        };
        let topics = match obj.get("topics") {
            None | Some(Value::Null) => Vec::new(),
            Some(Value::Array(a)) => a
                .iter()
                .enumerate()
                .map(|(i, t)| topic_entry(t, &format!("ros2.topics[{i}]"), &qos))
                .collect::<Result<Vec<_>, _>>()?,
            Some(v) => return Err(err(format!("ros2.topics must be a list ({v})"))),
        };
        let mut juiz_names = HashSet::new();
        let mut ros_names = HashSet::new();
        for t in topics.iter() {
            if !juiz_names.insert(t.juiz.clone()) {
                return Err(err(format!("the juiz topic '{}' is written twice in ros2.topics", t.juiz)));
            }
            if let Some(r) = &t.ros_name {
                if !ros_names.insert(r.clone()) {
                    return Err(err(format!("the ROS 2 topic '{r}' is written twice in ros2.topics")));
                }
            }
        }
        let export_services = match get_str(obj, "export_services", "ros2")? {
            Some("typed") => Export::Typed,
            None | Some("listed") => Export::Listed,
            Some("none") => Export::None,
            Some(v) => return Err(err(format!("ros2.export_services must be typed, listed or none ({v})"))),
        };
        let services = match obj.get("services") {
            None | Some(Value::Null) => Vec::new(),
            Some(Value::Array(a)) => a
                .iter()
                .enumerate()
                .map(|(i, t)| service_entry(t, &format!("ros2.services[{i}]")))
                .collect::<Result<Vec<_>, _>>()?,
            Some(v) => return Err(err(format!("ros2.services must be a list ({v})"))),
        };
        let mut juiz_names = HashSet::new();
        let mut ros_names = HashSet::new();
        for t in services.iter() {
            if !juiz_names.insert(t.juiz.clone()) {
                return Err(err(format!("the juiz process '{}' is written twice in ros2.services", t.juiz)));
            }
            if let Some(r) = &t.ros_name {
                if !ros_names.insert(r.clone()) {
                    return Err(err(format!("the ROS 2 service '{r}' is written twice in ros2.services")));
                }
            }
        }
        Ok(Ros2Conf {
            export_services,
            services,
            export,
            ros_namespace,
            node_name,
            generic_value: get_bool(obj, "generic_value", "ros2")?,
            schema_service: match obj.get("schema_service") {
                None | Some(Value::Null) => true,
                _ => get_bool(obj, "schema_service", "ros2")?,
            },
            type_description_service: match obj.get("type_description_service") {
                None | Some(Value::Null) => true,
                _ => get_bool(obj, "type_description_service", "ros2")?,
            },
            from_juiz: get_bool(obj, "from_juiz", "ros2")?,
            msg_paths: get_paths(obj, "msg_paths", &base)?,
            type_maps: get_paths(obj, "type_maps", &base)?,
            qos,
            topics,
        })
    }

    /// juiz の Topic の名前の項目
    pub fn topic(&self, juiz_name: &str) -> Option<&TopicEntry> {
        self.topics.iter().find(|t| t.juiz == juiz_name)
    }

    /// 項目の QoS (全体の上に項目のものを重ねる)
    pub fn qos_of(&self, entry: Option<&TopicEntry>) -> Result<QosProfile, BrokerError> {
        match entry.and_then(|e| e.qos.as_ref()) {
            Some(q) => apply_qos(self.qos, q, &format!("the qos of '{}'", entry.unwrap().juiz)),
            None => Ok(self.qos),
        }
    }
}

fn service_entry(t: &Value, at: &str) -> Result<ServiceEntry, BrokerError> {
    let Value::Object(obj) = t else {
        return Err(err(format!("{at} must be a map ({t})")));
    };
    warn_unknown(obj, &SERVICE_KEYS, at);
    let direction = match get_str(obj, "direction", at)? {
        None | Some("to_ros") => ServiceDirection::ToRos,
        Some("from_ros") => ServiceDirection::FromRos,
        Some("none") => ServiceDirection::None,
        Some(v) => return Err(err(format!("{at}.direction must be to_ros, from_ros or none ({v})"))),
    };
    let ros_name = get_str(obj, "ros_name", at)?.map(absolute_ros_name);
    if let Some(r) = &ros_name {
        rustorb_dds_ros2::names::validate_full_topic_name(r).map_err(|e| err(format!("{at}.ros_name '{r}': {e}")))?;
    }
    let ros_type = get_str(obj, "type", at)?.map(str::to_owned);
    if let Some(t) = &ros_type {
        let n = rustorb_dds_ros2::names::TypeName::parse(t).map_err(|e| err(format!("{at}.type '{t}': {e}")))?;
        if n.kind.as_str() != "srv" {
            return Err(err(format!("{at}.type '{t}' is not a service type (<package>/srv/<Name>)")));
        }
    }
    let juiz = match get_str(obj, "juiz", at)? {
        Some(j) if !j.is_empty() => j.to_owned(),
        _ => match (&ros_name, direction) {
            (Some(r), ServiceDirection::FromRos) => r.trim_start_matches('/').to_owned(),
            _ => return Err(err(format!("{at} needs juiz"))),
        },
    };
    if direction == ServiceDirection::FromRos {
        if ros_name.is_none() {
            return Err(err(format!("{at}: ros_name is needed to call a ROS 2 service")));
        }
        if ros_type.is_none() {
            return Err(err(format!("{at}: type (<package>/srv/<Name>) is needed to call a ROS 2 service")));
        }
    }
    let timeout = match obj.get("timeout_ms") {
        None | Some(Value::Null) => None,
        Some(_) => Some(crate::millis(&Value::Object(obj.clone()), "timeout_ms", crate::DEFAULT_TIMEOUT).map_err(|e| err(format!("{at}: {}", e.message())))?),
    };
    Ok(ServiceEntry { juiz, direction, ros_name, ros_type, timeout })
}

fn topic_entry(t: &Value, at: &str, qos: &QosProfile) -> Result<TopicEntry, BrokerError> {
    let Value::Object(obj) = t else {
        return Err(err(format!("{at} must be a map ({t})")));
    };
    warn_unknown(obj, &TOPIC_KEYS, at);
    let direction = match get_str(obj, "direction", at)? {
        None | Some("to_ros") => Direction::ToRos,
        Some("from_ros") => Direction::FromRos,
        Some("both") => Direction::Both,
        Some("none") => Direction::None,
        Some(v) => return Err(err(format!("{at}.direction must be to_ros, from_ros, both or none ({v})"))),
    };
    let ros_name = get_str(obj, "ros_name", at)?.map(absolute_ros_name);
    if let Some(r) = &ros_name {
        rustorb_dds_ros2::names::validate_full_topic_name(r).map_err(|e| err(format!("{at}.ros_name '{r}': {e}")))?;
    }
    let ros_type = get_str(obj, "type", at)?.map(str::to_owned);
    if let Some(t) = &ros_type {
        rustorb_dds_ros2::names::TypeName::parse(t).map_err(|e| err(format!("{at}.type '{t}': {e}")))?;
    }
    let juiz = match get_str(obj, "juiz", at)? {
        Some(j) if !j.is_empty() => j.to_owned(),
        _ => match &ros_name {
            // 取り込みで juiz を省けば ROS 名から頭の / を除いたもの (§5.3)
            Some(r) => r.trim_start_matches('/').to_owned(),
            None => return Err(err(format!("{at} needs juiz or ros_name"))),
        },
    };
    if direction.from_ros() && ros_name.is_none() {
        return Err(err(format!("{at}: ros_name is needed to take a ROS 2 topic in (direction {direction:?})")));
    }
    let qos_v = obj.get("qos").filter(|q| !q.is_null()).cloned();
    if let Some(q) = &qos_v {
        // 起動の時に形を確かめる
        apply_qos(*qos, q, &format!("{at}.qos"))?;
    }
    let frame_id = get_str(obj, "frame_id", at)?.unwrap_or_default().to_owned();
    Ok(TopicEntry { juiz, direction, ros_name, ros_type, qos: qos_v, frame_id })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn defaults() {
        let c = Ros2Conf::from_manifest(&json!({"name": "a:0"})).unwrap();
        assert_eq!(c.export, Export::Typed);
        assert_eq!(c.ros_namespace, "/");
        assert_eq!(c.qos, QosProfile::DEFAULT);
        assert!(c.topics.is_empty());
        assert!(!c.from_juiz);
    }

    #[test]
    fn full_conf() {
        let c = Ros2Conf::from_manifest(&json!({
            "conf_dir": "/etc/app",
            "ros2": {
                "export": "listed",
                "ros_namespace": "robot1/",
                "node_name": "juiz_r1",
                "from_juiz": true,
                "msg_paths": ["./msg", "/abs"],
                "type_maps": "maps.yaml",
                "qos": {"profile": "sensor_data"},
                "topics": [
                    {"juiz": "cmd_vel", "direction": "to_ros", "ros_name": "turtle1/cmd_vel"},
                    {"ros_name": "/scan", "direction": "from_ros", "type": "sensor_msgs/msg/LaserScan"},
                    {"ros_name": "/map", "juiz": "map", "direction": "from_ros", "type": "nav_msgs/msg/OccupancyGrid",
                     "qos": {"durability": "transient_local", "depth": 1, "reliability": "reliable"}}
                ]
            }
        }))
        .unwrap();
        assert_eq!(c.export, Export::Listed);
        assert_eq!(c.ros_namespace, "/robot1");
        assert_eq!(c.msg_paths, [PathBuf::from("/etc/app/./msg"), PathBuf::from("/abs")]);
        assert_eq!(c.type_maps, [PathBuf::from("/etc/app/maps.yaml")]);
        assert_eq!(c.qos, QosProfile::SENSOR_DATA);
        assert_eq!(c.topics[0].ros_name.as_deref(), Some("/turtle1/cmd_vel"));
        assert_eq!(c.topics[1].juiz, "scan");
        let map = c.topic("map").unwrap();
        let q = c.qos_of(Some(map)).unwrap();
        assert!(q.reliable && q.transient_local);
        assert_eq!(q.depth, Some(1));
        assert_eq!(c.qos_of(c.topic("scan")).unwrap(), QosProfile::SENSOR_DATA);
    }

    #[test]
    fn errors() {
        let e = |r: Value| Ros2Conf::from_manifest(&json!({ "ros2": r })).unwrap_err().to_string();
        assert!(e(json!({"export": "all"})).contains("typed, listed or none"));
        // type は省ける (型記述サービスから取る、§7.7)
        let c = Ros2Conf::from_manifest(&json!({ "ros2": {"topics": [{"ros_name": "/a", "direction": "from_ros"}]} })).unwrap();
        assert_eq!(c.topics[0].ros_type, None);
        assert!(c.type_description_service);
        assert!(e(json!({"topics": [{"juiz": "a", "direction": "from_ros", "type": "std_msgs/msg/String"}]})).contains("ros_name"));
        assert!(e(json!({"topics": [{"juiz": "a"}, {"juiz": "a", "ros_name": "/b"}]})).contains("twice"));
        assert!(e(json!({"topics": [{"juiz": "a", "ros_name": "/x"}, {"juiz": "b", "ros_name": "x"}]})).contains("twice"));
        assert!(e(json!({"qos": {"profile": "nothing"}})).contains("profile"));
        assert!(e(json!({"qos": {"depth": 0}})).contains("depth"));
        assert!(e(json!({"topics": [{"juiz": "a", "ros_name": "/bad name"}]})).contains("ros_name"));
        assert!(e(json!({"node_name": "bad name"})).contains("node_name"));
    }

    #[test]
    fn services() {
        let c = Ros2Conf::from_manifest(&json!({"ros2": {"services": [
            {"ros_name": "add_two_ints", "direction": "from_ros", "type": "example_interfaces/srv/AddTwoInts", "timeout_ms": 500},
            {"juiz": "math/add", "ros_name": "/juiz/add"},
            {"juiz": "secret", "direction": "none"}
        ]}}))
        .unwrap();
        assert_eq!(c.export_services, Export::Listed);
        assert_eq!(c.services[0].juiz, "add_two_ints");
        assert_eq!(c.services[0].ros_name.as_deref(), Some("/add_two_ints"));
        assert_eq!(c.services[0].timeout, Some(std::time::Duration::from_millis(500)));
        assert_eq!(c.services[1].direction, ServiceDirection::ToRos);
        assert_eq!(c.services[1].ros_type, None);
        assert_eq!(c.services[2].direction, ServiceDirection::None);
        let e = |r: Value| Ros2Conf::from_manifest(&json!({ "ros2": r })).unwrap_err().to_string();
        assert!(e(json!({"export_services": "all"})).contains("export_services"));
        assert!(e(json!({"services": [{"ros_name": "/a", "direction": "from_ros"}]})).contains("type"));
        assert!(e(json!({"services": [{"juiz": "a", "direction": "from_ros", "type": "a/srv/B"}]})).contains("ros_name"));
        assert!(e(json!({"services": [{"juiz": "a", "type": "a/msg/B"}]})).contains("service type"));
        assert!(e(json!({"services": [{"juiz": "a", "direction": "both"}]})).contains("direction"));
        assert!(e(json!({"services": [{"juiz": "a"}, {"juiz": "a"}]})).contains("twice"));
        assert!(e(json!({"services": [{"ros_name": "/a"}]})).contains("needs juiz"));
    }
}
