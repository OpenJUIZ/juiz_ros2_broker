//! ROS 2 の Topic の層 (ros2-broker.md §5〜§9)
//!
//! broker-plugin-abi.md §16 の Topic の口で、juiz の Topic を ROS 2 の topic として書き (出す)、conf に並べた
//! ROS 2 の topic を juiz の Topic に届ける (取り込む)。ブローカーは ROS 2 のノード 1 つとして告知する (§5.5)。
//!
//! - 型: 出すときは Topic の schema から juiz_idl の `ros2::export_ros2` で ROS の型の記述を作り、rustorb-dds-ros2 の
//!   TypeLibrary で DynamicType と RIHS01 にする。取り込むときは ROS の型を juiz_idl の `ros2::import_message` で
//!   juiz の型にする (`juiz idl import-ros2` と同じ指紋)。値はフィールド名で対応させる ([`crate::convert`])。
//! - 二重配送 (§9): 書き手の USER_DATA に `juiz=<System の UUID>;` を載せ、その印のある書き手の標本は
//!   `from_juiz: true` でなければ取り込まない。自分の participant の書いた標本は取り込まない。

use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

use juiz_idl::ros2::{
    export_ros2, import_message, std_ros_type, Ros2ExportOptions, Ros2ImportOptions, STD_MAP,
};
use juiz_sdk::broker_cabi::{BrokerError, TopicDecl, TopicInfo, TopicPublisher, TopicSink, TopicSubscriber};
use juiz_sdk::log;
use juiz_types::{read_value, DataType, TypeSchema};
use rustorb_dds_ros2::{MessageType, Node, QosProfile, RosPublisher, TypeLibrary, UserData};
use serde_json::Value;

use crate::conf::{Direction, Export, Ros2Conf, TopicEntry};
use crate::convert;
use crate::participant::SharedParticipant;
use crate::std_msgs;
use crate::type_map::TypeMap;

/// 書き手の USER_DATA の、juiz の書いたものの印 (§9.2)
pub const JUIZ_USER_DATA_KEY: &str = "juiz";

/// 取り込みのスレッドが止める知らせを確かめる間隔
const TAKE_POLL: Duration = Duration::from_millis(200);

/// juiz の型が ROS の型のどれにもならない基本型の Topic を出すときの型 (ROS 2 の std_msgs のフィールド 1 つの型)
fn primitive_ros_type(t: &DataType) -> Option<&'static str> {
    Some(match t {
        DataType::Boolean => "std_msgs/msg/Bool",
        DataType::Int => "std_msgs/msg/Int32",
        DataType::Long => "std_msgs/msg/Int64",
        DataType::Float => "std_msgs/msg/Float32",
        DataType::Double => "std_msgs/msg/Float64",
        DataType::String | DataType::Enum(_) => "std_msgs/msg/String",
        _ => return None,
    })
}

/// juiz の Topic の名前から ROS 名を作る (§5.3 の 2)
pub fn default_ros_name(ros_namespace: &str, juiz_name: &str) -> String {
    let mut parts: Vec<String> = ros_namespace.split('/').filter(|p| !p.is_empty()).map(str::to_owned).collect();
    for part in juiz_name.split('/') {
        let mut s = String::new();
        for c in part.chars() {
            let c = if c.is_ascii_alphanumeric() || c == '_' { c } else { '_' };
            if c == '_' && s.ends_with('_') {
                continue;
            }
            s.push(c);
        }
        if s.is_empty() || s == "_" {
            continue;
        }
        if s.starts_with(|c: char| c.is_ascii_digit()) {
            s.insert(0, '_');
        }
        parts.push(s);
    }
    format!("/{}", parts.join("/"))
}

/// 既定のノード名 (§5.5): `juiz_` + instance の使えない字を `_` にしたもの
pub fn default_node_name(instance: &str) -> String {
    let mut s = String::from("juiz_");
    for c in instance.chars() {
        let c = if c.is_ascii_alphanumeric() || c == '_' { c } else { '_' };
        if c == '_' && s.ends_with('_') {
            continue;
        }
        s.push(c);
    }
    s.trim_end_matches('_').to_owned()
}

/// Topic ごとに 1 回だけ出すログ
#[derive(Default)]
struct Once(Mutex<HashSet<String>>);

impl Once {
    fn first(&self, key: &str) -> bool {
        self.0.lock().unwrap_or_else(|e| e.into_inner()).insert(key.to_owned())
    }
}

/// 取り込む用意のできた Topic
struct Import {
    entry: TopicEntry,
    ros_name: String,
    message: MessageType,
    juiz_type: DataType,
    schema: Value,
    qos: QosProfile,
}

struct Inner {
    conf: Ros2Conf,
    maps: TypeMap,
    system_uuid: String,
    participant: Arc<SharedParticipant>,
    node: Node,
    library: Mutex<TypeLibrary>,
    /// 出すときに文を足した ROS の型 → 元の juiz の型
    exported_types: Mutex<HashMap<String, String>>,
    /// 使っている ROS 名 → juiz の Topic の名前 (出す側)
    published_names: Mutex<HashMap<String, String>>,
    /// 対応表の juiz の型 → ROS の型のうち、.msg のあるもの (文を作らない) と無いもの (名前だけ変える)
    export_names: HashMap<String, String>,
    export_renames: HashMap<String, String>,
    imports: Vec<Import>,
    once: Once,
}

/// ROS 2 の Topic の層。サーバーが 1 つ持つ
pub struct TopicLayer {
    inner: Arc<Inner>,
}

/// juiz_std の組み込みの型 (対応表で ROS の型を juiz_std の型に取り込むとき)
fn juiz_std_type(full: &str) -> Option<DataType> {
    let files: Vec<&str> = STD_MAP.iter().map(|(_, _, f, _)| *f).collect::<HashSet<_>>().into_iter().collect();
    let model = juiz_idl::load_files(&files).ok()?;
    model.get_type(full).cloned()
}

impl TopicLayer {
    /// conf を読み、ノードを作り、取り込む Topic の型を決める (server_start の中で呼ぶ)
    pub fn start(
        manifest: &Value,
        instance: &str,
        participant: Arc<SharedParticipant>,
    ) -> Result<TopicLayer, BrokerError> {
        let conf = Ros2Conf::from_manifest(manifest)?;
        let maps = TypeMap::load(&conf.type_maps)?;
        let system_uuid = manifest.get("system_uuid").and_then(Value::as_str).unwrap_or_default().to_owned();
        let node_name = conf.node_name.clone().unwrap_or_else(|| default_node_name(instance));
        let node = participant
            .ros()
            .create_node(&conf.ros_namespace, &node_name)
            .map_err(|e| BrokerError::error(format!("ros2: can not create the node '{node_name}'. {e}")))?;
        log::info!(
            "juiz_ros2_broker: ROS 2 node '{}' (namespace '{}', export {:?}, {} topic entries)",
            node_name,
            conf.ros_namespace,
            conf.export,
            conf.topics.len()
        );
        // .msg の探し先 (§7.6): conf の msg_paths → AMENT_PREFIX_PATH の share → 同梱の標準メッセージ
        let mut library = TypeLibrary::with_dirs(conf.msg_paths.iter());
        for (name, text) in std_msgs::BUNDLED {
            library.add_text(name, text).expect("the bundled messages have valid names");
        }
        let mut export_names = HashMap::new();
        let mut export_renames = HashMap::new();
        for (juiz, ros) in maps.juiz_to_ros.iter() {
            if library.message(ros).is_ok() {
                export_names.insert(juiz.clone(), ros.clone());
            } else {
                log::info!(
                    "juiz_ros2_broker: no .msg of '{ros}' is found, so '{juiz}' is sent as '{ros}' made from the juiz type"
                );
                export_renames.insert(juiz.clone(), ros.clone());
            }
        }
        // 既定の置き換え (STD_MAP) のうち対応表で std_map: false にしたものは使わない
        for (p, n, _, full) in STD_MAP.iter() {
            let ros = format!("{p}/msg/{n}");
            if !maps.no_std_map.contains(&ros) {
                export_names.entry(full.to_string()).or_insert(ros);
            }
        }
        let mut inner = Inner {
            conf,
            maps,
            system_uuid,
            participant,
            node,
            library: Mutex::new(library),
            exported_types: Mutex::default(),
            published_names: Mutex::default(),
            export_names,
            export_renames,
            imports: Vec::new(),
            once: Once::default(),
        };
        inner.imports = inner.prepare_imports();
        Ok(TopicLayer { inner: Arc::new(inner) })
    }

    pub fn imports(&self) -> Vec<TopicDecl> {
        self.inner
            .imports
            .iter()
            .map(|i| TopicDecl { name: i.entry.juiz.clone(), schema: Some(i.schema.clone()) })
            .collect()
    }

    pub fn publish(&self, topic: TopicInfo) -> Result<Option<Box<dyn TopicPublisher>>, BrokerError> {
        Ok(Inner::publish(&self.inner, topic).map(|p| Box::new(p) as Box<dyn TopicPublisher>))
    }

    pub fn subscribe(&self, topic: TopicInfo, sink: TopicSink) -> Result<Option<Box<dyn TopicSubscriber>>, BrokerError> {
        Inner::subscribe(&self.inner, topic, sink).map(|s| s.map(|s| Box::new(s) as Box<dyn TopicSubscriber>))
    }
}

impl Inner {
    fn import_options(&self) -> Ros2ImportOptions {
        let mut o = Ros2ImportOptions {
            search_dirs: self.conf.msg_paths.clone(),
            no_std_map: self.maps.no_std_map.clone(),
            ..Default::default()
        }
        .with_ament_prefix_path();
        for (name, text) in std_msgs::BUNDLED {
            o.texts.insert(name.to_string(), text.to_string());
        }
        o
    }

    /// conf の from_ros・both の項目から、取り込む Topic の型を決める (§5.2 の 1)。決められないものは warn で除く
    fn prepare_imports(&self) -> Vec<Import> {
        let options = self.import_options();
        let mut out = Vec::new();
        for entry in self.conf.topics.iter().filter(|t| t.direction.from_ros()) {
            let (Some(ros_name), Some(ros_type)) = (&entry.ros_name, &entry.ros_type) else { continue };
            let ros_type = crate::type_map::full_ros_type(ros_type);
            let r = (|| -> Result<Import, String> {
                let message = self
                    .library
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .message(&ros_type)
                    .map_err(|e| format!("{e}"))?;
                let juiz_type = match self.maps.ros_to_juiz.get(&ros_type) {
                    Some(j) => match juiz_std_type(j) {
                        Some(t) => t,
                        None => {
                            log::warn!(
                                "juiz_ros2_broker: the type map maps '{ros_type}' to '{j}', but the broker knows only \
                                 the juiz_std types; '{ros_type}' is taken in as made from its .msg"
                            );
                            import_message(&ros_type, &options).map_err(|e| e.to_string())?
                        }
                    },
                    None => import_message(&ros_type, &options).map_err(|e| e.to_string())?,
                };
                let schema = TypeSchema::from_data_type(&juiz_type).map_err(|e| e.to_string())?;
                let qos = self.conf.qos_of(Some(entry)).map_err(|e| e.to_string())?;
                Ok(Import {
                    entry: entry.clone(),
                    ros_name: ros_name.clone(),
                    message,
                    juiz_type,
                    schema: serde_json::to_value(schema).map_err(|e| e.to_string())?,
                    qos,
                })
            })();
            match r {
                Ok(i) => {
                    log::info!(
                        "juiz_ros2_broker: takes the ROS 2 topic '{}' ({ros_type}) in as the juiz topic '{}' ({})",
                        i.ros_name,
                        i.entry.juiz,
                        i.juiz_type.display_name()
                    );
                    out.push(i)
                }
                Err(e) => log::warn!(
                    "juiz_ros2_broker: the ROS 2 topic '{ros_name}' is not taken in: {e} (searched {:?}, AMENT_PREFIX_PATH, the bundled messages)",
                    self.conf.msg_paths
                ),
            }
        }
        out
    }

    /// 出すかどうか (§5.1 の表)
    fn exports(&self, entry: Option<&TopicEntry>) -> bool {
        match (self.conf.export, entry.map(|e| e.direction)) {
            (Export::None, _) => false,
            (Export::Listed, Some(d)) => d.to_ros(),
            (Export::Listed, None) => false,
            (Export::Typed, Some(Direction::None | Direction::FromRos)) => false,
            (Export::Typed, _) => true,
        }
    }

    fn publish(this: &Arc<Inner>, topic: TopicInfo) -> Option<Publisher> {
        let entry = this.conf.topic(&topic.name);
        if !this.exports(entry) {
            log::debug!("juiz_ros2_broker: topic '{}' is not exported to ROS 2 (conf)", topic.name);
            return None;
        }
        let not_exported = |why: &str, warn: bool| {
            if warn {
                log::warn!("juiz_ros2_broker: topic '{}' is not exported to ROS 2: {why}", topic.name);
            } else {
                log::debug!("juiz_ros2_broker: topic '{}' is not exported to ROS 2: {why}", topic.name);
            }
            None
        };
        let Some(schema) = topic.schema.clone() else {
            if this.conf.generic_value && this.once.first(&format!("generic:{}", topic.name)) {
                log::warn!(
                    "juiz_ros2_broker: topic '{}' has no type; generic_value (juiz_msgs/msg/Value) is not supported yet (#670)",
                    topic.name
                );
            }
            return not_exported("it has no type", false);
        };
        let juiz_type = match serde_json::from_value::<TypeSchema>(schema).map_err(|e| e.to_string()).and_then(|s| s.data_type().map_err(|e| e.to_string())) {
            Ok(t) => t,
            Err(e) => return not_exported(&format!("its type can not be read ({e})"), true),
        };
        match &juiz_type {
            DataType::Any => return not_exported("its type is any", false),
            DataType::Image => return not_exported("image topics are not supported yet", false),
            _ => {}
        }
        let message = match this.ros_type_of(&topic.name, &juiz_type, entry) {
            Ok(m) => m,
            Err(e) => return not_exported(&e, true),
        };
        let ros_name = match entry.and_then(|e| e.ros_name.clone()) {
            Some(n) => n,
            None => {
                let n = default_ros_name(&this.conf.ros_namespace, &topic.name);
                if n.trim_start_matches('/') != topic.name && this.conf.ros_namespace == "/" {
                    log::info!("juiz_ros2_broker: topic '{}' is '{n}' in ROS 2", topic.name);
                }
                n
            }
        };
        {
            let mut names = this.published_names.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(other) = names.get(&ros_name) {
                log::error!(
                    "juiz_ros2_broker: topic '{}' is not exported: '{other}' is already '{ros_name}' in ROS 2. Give it another ros_name in ros2.topics",
                    topic.name
                );
                return None;
            }
            names.insert(ros_name.clone(), topic.name.clone());
        }
        let qos = match this.conf.qos_of(entry) {
            Ok(q) => q,
            Err(e) => return not_exported(&e.to_string(), true),
        };
        let mut ud = UserData::new();
        ud.set(JUIZ_USER_DATA_KEY, if this.system_uuid.is_empty() { "-" } else { &this.system_uuid });
        let publisher = match this.node.create_publisher(&ros_name, &message, &qos, &ud) {
            Ok(p) => p,
            Err(e) => {
                this.published_names.lock().unwrap_or_else(|e| e.into_inner()).remove(&ros_name);
                return not_exported(&format!("{e}"), true);
            }
        };
        log::info!(
            "juiz_ros2_broker: exports topic '{}' ({}) as the ROS 2 topic '{ros_name}' ({})",
            topic.name,
            juiz_type.display_name(),
            message.name()
        );
        Some(Publisher {
            inner: this.clone(),
            juiz_name: topic.name,
            ros_name,
            juiz_type,
            publisher,
            warned_value: AtomicBool::new(false),
            warned_qos: AtomicBool::new(false),
        })
    }

    /// Topic の型の ROS の型 (§7.1)
    fn ros_type_of(&self, topic: &str, t: &DataType, entry: Option<&TopicEntry>) -> Result<MessageType, String> {
        let library = self.library.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(ros_type) = entry.and_then(|e| e.ros_type.as_ref()) {
            return library.message(ros_type).map_err(|e| e.to_string());
        }
        if let Some(p) = primitive_ros_type(t) {
            return library.message(p).map_err(|e| e.to_string());
        }
        let DataType::Record(_) = t else {
            return Err(format!("'{}' has no ROS 2 type (only records and basic types can be)", t.display_name()));
        };
        let mut options = Ros2ExportOptions {
            std_map: false,
            names: self.export_names.clone(),
            renames: self.export_renames.clone(),
        };
        // 対応表で指紋まで書いた型は、指紋が合うときだけ対応させる
        let mut records = Vec::new();
        collect_records(t, &mut records);
        for r in records {
            let full = r.full_name().unwrap_or_default();
            if let Some(f) = self.maps.fingerprints.get(&full) {
                if &r.fingerprint() != f {
                    if self.once.first(&format!("fingerprint:{topic}:{full}")) {
                        log::warn!(
                            "juiz_ros2_broker: the type map pins '{full}' to {f}, but topic '{topic}' has {}; the map is not used",
                            r.fingerprint()
                        );
                    }
                    options.names.remove(&full);
                    options.renames.remove(&full);
                }
            }
        }
        let ex = export_ros2(t, &options).map_err(|e| e.to_string())?;
        drop(library);
        let mut library = self.library.lock().unwrap_or_else(|e| e.into_inner());
        let mut owners = self.exported_types.lock().unwrap_or_else(|e| e.into_inner());
        for m in ex.messages.iter() {
            match owners.get(&m.ros_type) {
                Some(j) if j == &m.juiz_type => continue,
                Some(j) => {
                    return Err(format!(
                        "'{}' and '{j}' are both '{}' in ROS 2. Map one of them in a type map",
                        m.juiz_type, m.ros_type
                    ))
                }
                None => {}
            }
            if std_ros_type(&m.juiz_type).is_none()
                && library.find_file(&rustorb_dds_ros2::names::TypeName::parse(&m.ros_type).map_err(|e| e.to_string())?).is_some()
            {
                log::debug!("juiz_ros2_broker: '{}' is read from its .msg file", m.ros_type);
            }
            library.add_text(&m.ros_type, &m.text).map_err(|e| e.to_string())?;
            owners.insert(m.ros_type.clone(), m.juiz_type.clone());
        }
        library.message(&ex.ros_type).map_err(|e| e.to_string())
    }

    fn subscribe(this: &Arc<Inner>, topic: TopicInfo, sink: TopicSink) -> Result<Option<Subscriber>, BrokerError> {
        let Some(import) = this.imports.iter().position(|i| i.entry.juiz == topic.name) else {
            return Ok(None);
        };
        let i = &this.imports[import];
        let mut ud = UserData::new();
        ud.set(JUIZ_USER_DATA_KEY, if this.system_uuid.is_empty() { "-" } else { &this.system_uuid });
        let subscription = this
            .node
            .create_subscription(&i.ros_name, &i.message, &i.qos, &ud)
            .map_err(|e| BrokerError::error(format!("ros2: can not subscribe to '{}'. {e}", i.ros_name)))?;
        let stop = Arc::new(AtomicBool::new(false));
        let thread = {
            let stop = stop.clone();
            let inner = this.clone();
            std::thread::Builder::new()
                .name("ros2_broker_topic".to_owned())
                .spawn(move || take_loop(&inner, import, subscription, sink, &stop))?
        };
        Ok(Some(Subscriber { stop, thread: Some(thread) }))
    }
}

fn collect_records<'a>(t: &'a DataType, out: &mut Vec<&'a DataType>) {
    match t {
        DataType::Record(r) => {
            if out.iter().any(|x| x == &t) {
                return;
            }
            out.push(t);
            for f in r.fields.iter() {
                collect_records(&f.data_type, out);
            }
        }
        DataType::Array(i) | DataType::Map(i) => collect_records(i, out),
        DataType::Optional { inner, .. } => collect_records(inner, out),
        _ => {}
    }
}

/// 取り込みのスレッド。標本を順に juiz の値にして sink に渡す (broker-plugin-abi.md §16.5)
fn take_loop(
    inner: &Inner,
    import: usize,
    subscription: rustorb_dds_ros2::RosSubscription,
    sink: TopicSink,
    stop: &AtomicBool,
) {
    let i = &inner.imports[import];
    let own = inner.participant.participant().guid().prefix;
    let mut warned_value = false;
    let mut warned_qos = false;
    while !stop.load(Ordering::SeqCst) {
        let reader = subscription.reader();
        if !reader.wait_for_data(TAKE_POLL) {
            if !warned_qos && reader.requested_incompatible_qos_status().total_count > 0 {
                warned_qos = true;
                log::warn!(
                    "juiz_ros2_broker: a writer of the ROS 2 topic '{}' has QoS that does not match ({:?}); its messages are not received",
                    i.ros_name,
                    i.qos
                );
            }
            continue;
        }
        for sample in reader.take() {
            let Some(data) = sample.data else { continue };
            // 自分の participant の書いたもの (§9.1)
            if sample.info.writer.prefix == own {
                continue;
            }
            // juiz の書いたもの (§9.2)
            if !inner.conf.from_juiz {
                if let Some(w) = inner.participant.ros().writer_of(&sample.info) {
                    if UserData::parse(&w.user_data).get(JUIZ_USER_DATA_KEY).is_some() {
                        log::trace!("juiz_ros2_broker: a message of '{}' written by juiz is skipped", i.ros_name);
                        continue;
                    }
                }
            }
            let value = i
                .message
                .from_data(&data)
                .map_err(|e| e.to_string())
                .and_then(|v| convert::from_ros(&v, &i.message, &i.juiz_type, &inner.maps))
                .and_then(|v| read_value(&i.juiz_type, &v, "").map_err(|e| e.to_string()))
                .and_then(|v| rmp_serde::to_vec(&v).map_err(|e| e.to_string()));
            let bytes = match value {
                Ok(b) => b,
                Err(e) => {
                    if !warned_value {
                        warned_value = true;
                        log::warn!("juiz_ros2_broker: a message of the ROS 2 topic '{}' is dropped: {e}", i.ros_name);
                    } else {
                        log::debug!("juiz_ros2_broker: a message of the ROS 2 topic '{}' is dropped: {e}", i.ros_name);
                    }
                    continue;
                }
            };
            if let Err(e) = sink.deliver(&bytes) {
                log::debug!("juiz_ros2_broker: the host refused a message of '{}': {e}", i.ros_name);
            }
        }
    }
    log::debug!("juiz_ros2_broker: stopped taking '{}'", i.ros_name);
}

/// 出している Topic 1 つ
pub struct Publisher {
    inner: Arc<Inner>,
    juiz_name: String,
    ros_name: String,
    juiz_type: DataType,
    publisher: RosPublisher,
    warned_value: AtomicBool,
    warned_qos: AtomicBool,
}

impl TopicPublisher for Publisher {
    fn write(&self, value: &[u8]) -> Result<(), BrokerError> {
        let r = rmp_serde::from_slice::<Value>(value)
            .map_err(|e| format!("not MessagePack ({e})"))
            .and_then(|v| read_value(&self.juiz_type, &v, "").map_err(|e| e.to_string()))
            .and_then(|v| convert::to_ros(&v, self.publisher.message_type(), &self.inner.maps))
            .and_then(|v| self.publisher.publish(&v).map_err(|e| e.to_string()));
        if let Err(e) = r {
            // 送れない値があっても送り手を止めない (§7.3)。最初の 1 回は warn、以後は debug
            if !self.warned_value.swap(true, Ordering::Relaxed) {
                log::warn!(
                    "juiz_ros2_broker: a value of topic '{}' is not written to '{}': {e}",
                    self.juiz_name,
                    self.ros_name
                );
            } else {
                log::debug!("juiz_ros2_broker: a value of topic '{}' is not written: {e}", self.juiz_name);
            }
        }
        if !self.warned_qos.load(Ordering::Relaxed)
            && self.publisher.writer().offered_incompatible_qos_status().total_count > 0
            && !self.warned_qos.swap(true, Ordering::Relaxed)
        {
            log::warn!(
                "juiz_ros2_broker: a reader of the ROS 2 topic '{}' has QoS that does not match; it does not receive the messages",
                self.ros_name
            );
        }
        Ok(())
    }
}

impl Drop for Publisher {
    fn drop(&mut self) {
        self.inner.published_names.lock().unwrap_or_else(|e| e.into_inner()).remove(&self.ros_name);
        log::debug!("juiz_ros2_broker: stopped exporting '{}'", self.juiz_name);
    }
}

/// 取り込んでいる Topic 1 つ。落とすとスレッドを止めて待つ (処理中の deliver が戻るまで、§16.5)
pub struct Subscriber {
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl TopicSubscriber for Subscriber {}

impl Drop for Subscriber {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ros_names_of_topics() {
        assert_eq!(default_ros_name("/", "cmd_vel"), "/cmd_vel");
        assert_eq!(default_ros_name("/", "robot1/cmd_vel"), "/robot1/cmd_vel");
        assert_eq!(default_ros_name("/r1", "camera-1/image"), "/r1/camera_1/image");
        assert_eq!(default_ros_name("/", "a--b__c/2d"), "/a_b_c/_2d");
        assert_eq!(default_ros_name("/", "x_/-/y"), "/x_/y");
        assert_eq!(default_node_name("robot1"), "juiz_robot1");
        assert_eq!(default_node_name("juiz_host-1_23"), "juiz_juiz_host_1_23");
    }

    /// ROS → juiz → ROS で型ハッシュ (RIHS01) が元の .msg と同じになる (幅・長さ・定数を属性から書き戻す)
    #[test]
    fn exported_types_have_the_hash_of_the_original() {
        let all = "uint8 MODE_A=1\nstring NAME=\"x\"\nbool b\nbyte by\nchar c\nint8 i8\nuint8 u8\nint16 i16\nuint16 u16\n\
                   int32 i32\nuint32 u32\nint64 i64\nuint64 u64\nfloat32 f32\nfloat64 f64\nstring s\nstring<=5 bs\nwstring ws\n\
                   uint8[] blob\nbyte[4] fixed_bytes\nint16[<=3] bounded\nfloat64[2] pair\nInner[] inners\nInner one\n\
                   std_msgs/Header header\ngeometry_msgs/Twist twist\n";
        let mut original = TypeLibrary::new();
        let mut options = Ros2ImportOptions::default();
        for (n, t) in std_msgs::BUNDLED.iter().copied().chain([("demo_msgs/msg/All", all), ("demo_msgs/msg/Inner", "int32 x\n")]) {
            original.add_text(n, t).unwrap();
            options.texts.insert(n.to_owned(), t.to_owned());
        }
        let juiz = import_message("demo_msgs/msg/All", &options).unwrap();
        let ex = export_ros2(&juiz, &Ros2ExportOptions::default()).unwrap();
        assert_eq!(ex.ros_type, "demo_msgs/msg/All");
        let mut exported = TypeLibrary::new();
        for (n, t) in std_msgs::BUNDLED {
            exported.add_text(n, t).unwrap();
        }
        for m in ex.messages.iter() {
            exported.add_text(&m.ros_type, &m.text).unwrap();
        }
        assert_eq!(
            exported.message("demo_msgs/msg/All").unwrap().type_hash(),
            original.message("demo_msgs/msg/All").unwrap().type_hash()
        );
    }

    /// 同梱した標準メッセージの型ハッシュは ROS 2 Jazzy のもの (ros2 interface show などで見る値)
    #[test]
    fn bundled_messages_have_the_jazzy_hashes() {
        let mut l = TypeLibrary::new();
        for (n, t) in std_msgs::BUNDLED {
            l.add_text(n, t).unwrap();
        }
        for (n, _) in std_msgs::BUNDLED {
            l.message(n).unwrap();
        }
        assert_eq!(
            l.message("std_msgs/msg/String").unwrap().type_hash().to_string(),
            "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18"
        );
    }

    #[test]
    fn primitive_types() {
        assert_eq!(primitive_ros_type(&DataType::String), Some("std_msgs/msg/String"));
        assert_eq!(primitive_ros_type(&DataType::Double), Some("std_msgs/msg/Float64"));
        assert_eq!(primitive_ros_type(&DataType::Bytes), None);
    }
}
