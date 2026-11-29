//! ROS 2 の Topic の層 (ros2-broker.md §5〜§9)
//!
//! broker-plugin-abi.md §16 の Topic の口で、juiz の Topic を ROS 2 の topic として書き (出す)、conf に並べた
//! ROS 2 の topic を juiz の Topic に届ける (取り込む)。ブローカーは ROS 2 のノード 1 つとして告知する (§5.5)。
//!
//! - 型: 出すときは Topic の schema から juiz_idl の `ros2::export_ros2` で ROS の型の記述を作り、rustorb-dds-ros2 の
//!   TypeLibrary で DynamicType と RIHS01 にする。取り込むときは ROS の型を juiz_idl の `ros2::import_message` で
//!   juiz の型にする (`juiz idl import-ros2` と同じ指紋)。値はフィールド名で対応させる ([`crate::convert`])。
//! - 汎用の型 (§8): 型の無い Topic や ROS の型に組めない型の Topic は、`generic_value: true` のとき (と
//!   `topics[].type: juiz_msgs/msg/Value` と書いたとき) `juiz_msgs/msg/Value` に MessagePack のまま入れて出す。
//!   出す・取り込む Topic の名前付き型は覚えておき、`/juiz/get_schema` (crate::schema_service) で答える。
//! - 二重配送 (§9): 書き手の USER_DATA に `juiz=<System の UUID>;` を載せ、その印のある書き手の標本は
//!   `from_juiz: true` でなければ取り込まない。自分の participant の書いた標本は取り込まない。
//! - 型記述サービス (§7.7、[`crate::type_description`]): 取り込む topic の `type` を省いたときと、その .msg が
//!   見つからないときは、取り込みを待たせておき ([`TopicLayer::start_resolver`])、書き手が見えたら書き手の型を
//!   その型記述サービスから取って取り込む (ホストに一覧が変わったことを知らせる、broker-plugin-abi.md §16.10)。
//!   ブローカーのノードも、出す・取り込む Topic の ROS の型を `~/get_type_description` で答える。

use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use juiz_idl::ros2::{
    export_ros2, import_message, std_ros_type, Ros2ExportOptions, Ros2ImportOptions, STD_MAP,
};
use juiz_sdk::broker_cabi::{
    host_accepts_topic_bodies, BrokerError, ServerHost, TopicDecl, TopicInfo, TopicPublisher, TopicSink, TopicSubscriber,
};
use juiz_sdk::frame::BodyDesc;
use juiz_sdk::log;
use juiz_types::{read_value, DataType, TypeSchema};
use rustorb_dds_ros2::{
    MessageType, Node, QosProfile, RosPublisher, ServiceType, TypeLibrary, UserData, Value as RosValue,
};
use serde_json::Value;

use crate::conf::{Direction, Export, Ros2Conf, TopicEntry};
use crate::convert;
use crate::image;
use crate::participant::SharedParticipant;
use crate::std_msgs;
use crate::type_description::{self, FetchError};
use crate::type_map::TypeMap;

/// 書き手の USER_DATA の、juiz の書いたものの印 (§9.2)
pub const JUIZ_USER_DATA_KEY: &str = "juiz";

/// 取り込みのスレッドが止める知らせを確かめる間隔
const TAKE_POLL: Duration = Duration::from_millis(200);
/// 型記述サービスを待つ取り込みを見直す間隔 (§7.7)
const RESOLVE_POLL: Duration = Duration::from_millis(500);
/// 型記述サービスに問い合わせて取れなかった取り込みを、次に試すまでの時間
const RESOLVE_RETRY: Duration = Duration::from_secs(5);
/// 型記述サービスの応答を待つ時間
const RESOLVE_TIMEOUT: Duration = Duration::from_secs(3);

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
    /// juiz の型。汎用の型 (juiz_msgs/msg/Value) で取り込む Topic は None (型なし、§8.2)。
    /// sensor_msgs/msg/Image を画像として取り込むときは DataType::Image (§7.10)
    juiz_type: Option<DataType>,
    schema: Option<Value>,
    qos: QosProfile,
}

/// 型記述サービスから型を取るのを待っている取り込み (§7.7)
#[derive(Clone)]
struct Pending {
    entry: TopicEntry,
    ros_name: String,
    /// conf の type (書いてあれば。その .msg が見つからなかった)
    want: Option<String>,
    next_try: Instant,
    /// 取れなかった理由を warn で出したか (2 回目からは debug)
    warned: bool,
}

struct Inner {
    conf: Ros2Conf,
    maps: TypeMap,
    system_uuid: String,
    /// ホストが本体 (画像、broker-plugin-abi.md §16.11) を受け取れるか
    host_bodies: bool,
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
    imports: Mutex<Vec<Arc<Import>>>,
    /// 型記述サービスから型を取るのを待っている取り込み (§7.7)
    pending: Mutex<Vec<Pending>>,
    /// 出す・取り込む Topic の名前付き型 (覚えた順、§8.3)
    known: Mutex<Vec<DataType>>,
    /// 出す・取り込む Topic の ROS の型 (型ハッシュ → 型)。型記述サービスで答える (§7.7)
    served: Mutex<HashMap<String, MessageType>>,
    /// 知っている .msg の文 (ROS の型 → 文)。同梱・出すときに作った・型記述サービスから取ったもの
    texts: Mutex<HashMap<String, String>>,
    /// 型記述サービスの型 (type_description_interfaces/srv/GetTypeDescription)
    type_description: ServiceType,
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
        let host_bodies = host_accepts_topic_bodies(manifest);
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
        let mut texts = HashMap::new();
        for (name, text) in std_msgs::BUNDLED
            .iter()
            .chain(std_msgs::JUIZ_MSGS)
            .chain(std_msgs::JUIZ_SRVS)
            .chain(std_msgs::TYPE_DESCRIPTION)
        {
            library.add_text(name, text).expect("the bundled messages have valid names");
            texts.insert(name.to_string(), text.to_string());
        }
        let type_description = library
            .service(type_description::SRV_TYPE)
            .map_err(|e| BrokerError::error(format!("ros2: the type {} can not be made. {e}", type_description::SRV_TYPE)))?;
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
            host_bodies,
            participant,
            node,
            library: Mutex::new(library),
            exported_types: Mutex::default(),
            published_names: Mutex::default(),
            export_names,
            export_renames,
            imports: Mutex::default(),
            pending: Mutex::default(),
            known: Mutex::default(),
            served: Mutex::default(),
            texts: Mutex::new(texts),
            type_description,
            once: Once::default(),
        };
        let (imports, pending) = inner.prepare_imports();
        for i in imports.iter() {
            inner.taken_in(i);
        }
        inner.imports = Mutex::new(imports.into_iter().map(Arc::new).collect());
        inner.pending = Mutex::new(pending);
        Ok(TopicLayer { inner: Arc::new(inner) })
    }

    pub fn imports(&self) -> Vec<TopicDecl> {
        self.inner
            .imports
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .iter()
            .map(|i| TopicDecl { name: i.entry.juiz.clone(), schema: i.schema.clone() })
            .collect()
    }

    /// 型記述サービスを待つ取り込みがあれば、それを見直すスレッドを始める (§7.7)。型が取れて取り込めるように
    /// なったら一覧に足し、ホストに知らせる (broker-plugin-abi.md §16.10)
    pub fn start_resolver(&self, host: ServerHost) -> Result<Option<Resolver>, BrokerError> {
        if self.inner.pending.lock().unwrap_or_else(|e| e.into_inner()).is_empty() {
            return Ok(None);
        }
        let stop = Arc::new(AtomicBool::new(false));
        let inner = self.inner.clone();
        let thread = {
            let stop = stop.clone();
            std::thread::Builder::new()
                .name("ros2_broker_resolve".to_owned())
                .spawn(move || resolve_loop(&inner, host, &stop))?
        };
        Ok(Some(Resolver { stop, thread: Some(thread) }))
    }

    /// 型記述サービス (§7.7) で答える型: 型ハッシュ (空なら名前) が合う、出す・取り込む Topic の ROS の型と、
    /// 知っている .msg の文
    pub fn served_type(&self, type_name: &str, type_hash: &str) -> Option<(MessageType, Vec<(String, String)>)> {
        let served = self.inner.served.lock().unwrap_or_else(|e| e.into_inner());
        let m = if type_hash.is_empty() {
            served.values().find(|m| m.name().to_string() == type_name)
        } else {
            served.get(type_hash).filter(|m| m.name().to_string() == type_name)
        }?
        .clone();
        drop(served);
        let desc = m.type_description();
        let texts = self.inner.texts.lock().unwrap_or_else(|e| e.into_inner());
        let library = self.inner.library.lock().unwrap_or_else(|e| e.into_inner());
        let mut sources = Vec::new();
        for t in std::iter::once(&desc.type_description).chain(desc.referenced_type_descriptions.iter()) {
            let text = rustorb_dds_ros2::names::TypeName::parse(&t.type_name)
                .ok()
                .and_then(|n| library.find_file(&n))
                .and_then(|p| std::fs::read_to_string(p).ok())
                .or_else(|| texts.get(&t.type_name).cloned());
            if let Some(text) = text {
                sources.push((t.type_name.clone(), text));
            }
        }
        Some((m, sources))
    }

    /// 型記述サービスを出すか (conf の type_description_service)
    pub fn type_description_service(&self) -> bool {
        self.inner.conf.type_description_service
    }

    /// 型記述サービスの型
    pub fn type_description_type(&self) -> ServiceType {
        self.inner.type_description.clone()
    }

    /// Topic の層のノード
    pub fn node(&self) -> &Node {
        &self.inner.node
    }

    /// 覚えている名前付き型から、`type_name` (完全名か識別子) と `fingerprint` (空なら問わない) に合う型 (§8.3)
    pub fn find_type(&self, type_name: &str, fingerprint: &str) -> Option<DataType> {
        self.inner.find_type(type_name, fingerprint)
    }

    /// 型の名前から schema を引くサービスを出すか (conf の schema_service)
    pub fn schema_service(&self) -> bool {
        self.inner.conf.schema_service
    }

    /// Topic の層のノード (サービスを出すため)
    pub fn library(&self) -> std::sync::MutexGuard<'_, TypeLibrary> {
        self.inner.library.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// conf の ros2: (service の層が読む、§17)
    pub fn conf(&self) -> &Ros2Conf {
        &self.inner.conf
    }

    /// 対応表 (§7.4)
    pub fn maps(&self) -> &TypeMap {
        &self.inner.maps
    }

    /// .msg・.srv を juiz の型にするときの探し先 (§7.6)
    pub fn import_options(&self) -> Ros2ImportOptions {
        self.inner.import_options()
    }

    /// juiz の型を ROS の型にするときの名前の対応 (§7.4・§7.8)
    pub fn export_options(&self) -> Ros2ExportOptions {
        Ros2ExportOptions { std_map: false, names: self.inner.export_names.clone(), renames: self.inner.export_renames.clone() }
    }

    /// juiz の型から作った .msg (と .srv) を型の一覧に足す。同じ ROS の型に別の juiz の型が来たらエラー (§7.8)
    pub fn add_exported(&self, messages: &[juiz_idl::ros2::Ros2Message], service: Option<(&str, &str)>) -> Result<(), String> {
        let mut library = self.inner.library.lock().unwrap_or_else(|e| e.into_inner());
        let mut owners = self.inner.exported_types.lock().unwrap_or_else(|e| e.into_inner());
        for m in messages.iter() {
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
            library.add_text(&m.ros_type, &m.text).map_err(|e| e.to_string())?;
            self.inner.texts.lock().unwrap_or_else(|e| e.into_inner()).insert(m.ros_type.clone(), m.text.clone());
            owners.insert(m.ros_type.clone(), m.juiz_type.clone());
        }
        if let Some((ros_type, text)) = service {
            library.add_text(ros_type, text).map_err(|e| e.to_string())?;
            self.inner.texts.lock().unwrap_or_else(|e| e.into_inner()).insert(ros_type.to_owned(), text.to_owned());
        }
        Ok(())
    }

    /// 型記述サービス (§7.7) で答える型に足す
    pub fn serve_type(&self, m: &MessageType) {
        self.inner.serve_type(m);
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
        for (name, text) in std_msgs::BUNDLED.iter().chain(std_msgs::JUIZ_MSGS) {
            o.texts.insert(name.to_string(), text.to_string());
        }
        o
    }

    /// 名前付き型を覚える (中の名前付き型も、§8.3)
    fn remember(&self, t: &DataType) {
        let mut named = Vec::new();
        collect_named(t, &mut named);
        let mut known = self.known.lock().unwrap_or_else(|e| e.into_inner());
        for n in named {
            if !known.iter().any(|k| k == n) {
                known.push(n.clone());
            }
        }
    }

    fn find_type(&self, type_name: &str, fingerprint: &str) -> Option<DataType> {
        let (full, pinned) = match type_name.split_once('@') {
            Some((f, p)) => (f, Some(p)),
            None => (type_name, None),
        };
        let fingerprint = pinned.or(if fingerprint.is_empty() { None } else { Some(fingerprint) });
        let known = self.known.lock().unwrap_or_else(|e| e.into_inner());
        known
            .iter()
            .find(|t| t.full_name().as_deref() == Some(full) && fingerprint.is_none_or(|f| t.fingerprint() == f))
            .cloned()
    }

    /// 取り込んだ Topic の型を覚える (§8.3 の名前付き型、§7.7 の ROS の型)
    fn taken_in(&self, i: &Import) {
        if let Some(t) = &i.juiz_type {
            self.remember(t);
        }
        self.serve_type(&i.message);
    }

    /// 型記述サービスで答える ROS の型に足す
    fn serve_type(&self, m: &MessageType) {
        self.served.lock().unwrap_or_else(|e| e.into_inner()).insert(m.type_hash().to_string(), m.clone());
    }

    /// conf の from_ros・both の項目から、取り込む Topic の型を決める (§5.2 の 1)。決められないものは warn で除く。
    /// type を省いたものと、type の .msg が見つからないものは、型記述サービスを待つ (§7.7)
    fn prepare_imports(&self) -> (Vec<Import>, Vec<Pending>) {
        let mut out = Vec::new();
        let mut pending = Vec::new();
        for entry in self.conf.topics.iter().filter(|t| t.direction.from_ros()) {
            let Some(ros_name) = &entry.ros_name else { continue };
            let wait = |want: Option<String>| Pending {
                entry: entry.clone(),
                ros_name: ros_name.clone(),
                want,
                next_try: Instant::now(),
                warned: false,
            };
            let Some(ros_type) = &entry.ros_type else {
                log::info!(
                    "juiz_ros2_broker: the ROS 2 topic '{ros_name}' has no type in the conf; it is taken in when its writer \
                     is seen and the writer's node tells the type (type description service)"
                );
                pending.push(wait(None));
                continue;
            };
            let ros_type = crate::type_map::full_ros_type(ros_type);
            let found = self.library.lock().unwrap_or_else(|e| e.into_inner()).message(&ros_type);
            if let Err(rustorb_dds_ros2::Error::NotFound(e)) = &found {
                if ros_type != std_msgs::VALUE {
                    log::info!(
                        "juiz_ros2_broker: no .msg of '{ros_type}' is found ({e}); the ROS 2 topic '{ros_name}' is taken in \
                         when its writer's node tells the type (type description service)"
                    );
                    pending.push(wait(Some(ros_type)));
                    continue;
                }
            }
            match self.make_import(entry, ros_name, &ros_type, &[]) {
                Ok(i) => out.push(i),
                Err(e) => log::warn!(
                    "juiz_ros2_broker: the ROS 2 topic '{ros_name}' is not taken in: {e} (searched {:?}, AMENT_PREFIX_PATH, the bundled messages)",
                    self.conf.msg_paths
                ),
            }
        }
        (out, pending)
    }

    /// 取り込む Topic 1 つの型を決める。`extra` は型記述サービスから取った .msg の文 (ROS の型 → 文)
    fn make_import(&self, entry: &TopicEntry, ros_name: &str, ros_type: &str, extra: &[(String, String)]) -> Result<Import, String> {
        let mut options = self.import_options();
        for (name, text) in extra {
            options.texts.insert(name.clone(), text.clone());
        }
        let qos = self.conf.qos_of(Some(entry)).map_err(|e| e.to_string())?;
        let message = {
            let mut library = self.library.lock().unwrap_or_else(|e| e.into_inner());
            for (name, text) in extra {
                library.add_text(name, text).map_err(|e| e.to_string())?;
            }
            library.message(ros_type).map_err(|e| format!("{e}"))?
        };
        let as_image = ros_type == image::IMAGE && !self.maps.no_std_map.contains(image::IMAGE);
        if as_image && !self.host_bodies && self.once.first(&format!("old-host:{ros_name}")) {
            log::info!(
                "juiz_ros2_broker: this juiz does not take images from brokers (broker-plugin-abi.md §16.11); \
                 '{ros_name}' is taken in as the record ros2.sensor_msgs.msg.Image. Update juiz to take it in as an image"
            );
        }
        let i = if ros_type == std_msgs::VALUE {
            Import { entry: entry.clone(), ros_name: ros_name.to_owned(), message, juiz_type: None, schema: None, qos }
        } else if as_image && self.host_bodies {
            // 画像として取り込む (§7.10)。header は捨てる。record のまま取り込むには対応表で std_map: false
            let schema = TypeSchema::from_data_type(&DataType::Image).map_err(|e| e.to_string())?;
            Import {
                entry: entry.clone(),
                ros_name: ros_name.to_owned(),
                message,
                juiz_type: Some(DataType::Image),
                schema: Some(serde_json::to_value(schema).map_err(|e| e.to_string())?),
                qos,
            }
        } else {
            let juiz_type = match self.maps.ros_to_juiz.get(ros_type) {
                Some(j) => match juiz_std_type(j) {
                    Some(t) => t,
                    None => {
                        log::warn!(
                            "juiz_ros2_broker: the type map maps '{ros_type}' to '{j}', but the broker knows only \
                             the juiz_std types; '{ros_type}' is taken in as made from its .msg"
                        );
                        import_message(ros_type, &options).map_err(|e| e.to_string())?
                    }
                },
                None => import_message(ros_type, &options).map_err(|e| e.to_string())?,
            };
            let schema = TypeSchema::from_data_type(&juiz_type).map_err(|e| e.to_string())?;
            Import {
                entry: entry.clone(),
                ros_name: ros_name.to_owned(),
                message,
                juiz_type: Some(juiz_type),
                schema: Some(serde_json::to_value(schema).map_err(|e| e.to_string())?),
                qos,
            }
        };
        log::info!(
            "juiz_ros2_broker: takes the ROS 2 topic '{}' ({ros_type}) in as the juiz topic '{}' ({})",
            i.ros_name,
            i.entry.juiz,
            i.juiz_type.as_ref().map(DataType::display_name).unwrap_or_else(|| "no type".to_owned())
        );
        Ok(i)
    }

    /// 待っている取り込み 1 つの型を決めようとする (§7.7)。決まれば Import
    fn resolve(&self, p: &Pending) -> Result<Import, FetchError> {
        let dds_topic = rustorb_dds_ros2::names::topic_to_dds(&p.ros_name).map_err(|e| FetchError::Failed(e.to_string()))?;
        let dp = self.participant.participant();
        let own = dp.guid().prefix;
        // type を省いたときは、書き手の型の .msg が手元にあり型ハッシュが合えば、それを使う
        if p.want.is_none() {
            let writers = type_description::writer_types(dp, &dds_topic, None, own);
            if writers.is_empty() {
                return Err(FetchError::NotYet(format!("no writer of '{}' is seen yet", p.ros_name)));
            }
            for w in writers.iter() {
                let local = self.library.lock().unwrap_or_else(|e| e.into_inner()).message(&w.ros_type);
                if let Ok(m) = local {
                    if w.hash.is_none_or(|h| h == m.type_hash()) {
                        log::info!("juiz_ros2_broker: the writer of '{}' writes {}; its .msg is here", p.ros_name, w.ros_type);
                        return self.make_import(&p.entry, &p.ros_name, &w.ros_type, &[]).map_err(FetchError::Failed);
                    }
                }
            }
        }
        let base: Vec<std::path::PathBuf> = self.conf.msg_paths.clone();
        let fetched = {
            // 標準の型は同梱の文と探し先から (型記述の応答の文が参照する)
            let texts: Vec<(String, String)> =
                self.texts.lock().unwrap_or_else(|e| e.into_inner()).iter().map(|(k, v)| (k.clone(), v.clone())).collect();
            let mut f = type_description::fetch(
                dp,
                &self.type_description,
                &dds_topic,
                p.want.as_deref(),
                own,
                &base,
                &texts,
                RESOLVE_TIMEOUT,
            )?;
            f.texts.retain(|(n, _)| !texts.iter().any(|(k, _)| k == n));
            f
        };
        log::info!(
            "juiz_ros2_broker: {} told the type of '{}': {} ({})",
            fetched.service,
            p.ros_name,
            fetched.ros_type,
            fetched.hash
        );
        {
            let mut texts = self.texts.lock().unwrap_or_else(|e| e.into_inner());
            for (n, t) in fetched.texts.iter() {
                texts.entry(n.clone()).or_insert_with(|| t.clone());
            }
        }
        self.make_import(&p.entry, &p.ros_name, &fetched.ros_type, &fetched.texts).map_err(FetchError::Failed)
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
        let juiz_type = match topic.schema.clone() {
            None => None,
            Some(schema) => match serde_json::from_value::<TypeSchema>(schema)
                .map_err(|e| e.to_string())
                .and_then(|s| s.data_type().map_err(|e| e.to_string()))
            {
                Ok(t) => Some(t),
                Err(e) => return not_exported(&format!("its type can not be read ({e})"), true),
            },
        };
        // 汎用の型 (§8.2) で出すときの type_name・fingerprint
        let generic_of = |t: Option<&DataType>| {
            Some(GenericMeta {
                type_name: t.map(DataType::display_name).unwrap_or_default(),
                fingerprint: t.map(DataType::fingerprint).unwrap_or_default(),
            })
        };
        let value_message = || this.library.lock().unwrap_or_else(|e| e.into_inner()).message(std_msgs::VALUE);
        let forced = entry
            .and_then(|e| e.ros_type.as_deref())
            .is_some_and(|t| crate::type_map::full_ros_type(t) == std_msgs::VALUE);
        let generic_value = this.conf.generic_value;
        let (message, generic) = match &juiz_type {
            // 画像の Topic は sensor_msgs/msg/Image (§7.10)。値は本体で来る (write_body)
            Some(DataType::Image) => match entry.and_then(|e| e.ros_type.as_deref()).map(crate::type_map::full_ros_type) {
                Some(t) if t != image::IMAGE => {
                    return not_exported(&format!("an image topic is sent only as {}, not as {t}", image::IMAGE), true)
                }
                _ => match this.library.lock().unwrap_or_else(|e| e.into_inner()).message(image::IMAGE) {
                    Ok(m) => (m, None),
                    Err(e) => return not_exported(&e.to_string(), true),
                },
            },
            t if forced => match value_message() {
                Ok(m) => (m, generic_of(t.as_ref())),
                Err(e) => return not_exported(&e.to_string(), true),
            },
            None if !generic_value => return not_exported("it has no type", false),
            Some(DataType::Any) if !generic_value => return not_exported("its type is any", false),
            None | Some(DataType::Any) => match value_message() {
                Ok(m) => (m, generic_of(juiz_type.as_ref())),
                Err(e) => return not_exported(&e.to_string(), true),
            },
            Some(t) => match this.ros_type_of(&topic.name, t, entry) {
                Ok(m) => (m, None),
                Err(e) if generic_value => {
                    log::info!(
                        "juiz_ros2_broker: topic '{}' is exported as {} ({e})",
                        topic.name,
                        std_msgs::VALUE
                    );
                    match value_message() {
                        Ok(m) => (m, generic_of(Some(t))),
                        Err(e) => return not_exported(&e.to_string(), true),
                    }
                }
                Err(e) => return not_exported(&e, true),
            },
        };
        if let Some(t) = &juiz_type {
            this.remember(t);
        }
        this.serve_type(&message);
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
            juiz_type.as_ref().map(DataType::display_name).unwrap_or_else(|| "no type".to_owned()),
            message.name()
        );
        Some(Publisher {
            inner: this.clone(),
            juiz_name: topic.name,
            ros_name,
            frame_id: entry.map(|e| e.frame_id.clone()).unwrap_or_default(),
            juiz_type,
            generic,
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
            self.texts.lock().unwrap_or_else(|e| e.into_inner()).insert(m.ros_type.clone(), m.text.clone());
            owners.insert(m.ros_type.clone(), m.juiz_type.clone());
        }
        library.message(&ex.ros_type).map_err(|e| e.to_string())
    }

    fn subscribe(this: &Arc<Inner>, topic: TopicInfo, sink: TopicSink) -> Result<Option<Subscriber>, BrokerError> {
        let found = this
            .imports
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .iter()
            .find(|i| i.entry.juiz == topic.name)
            .cloned();
        let Some(import) = found else {
            return Ok(None);
        };
        let i = &import;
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

/// 名前付き型 (レコードと enum) を集める
fn collect_named<'a>(t: &'a DataType, out: &mut Vec<&'a DataType>) {
    match t {
        DataType::Record(r) => {
            if out.iter().any(|x| x == &t) {
                return;
            }
            out.push(t);
            for f in r.fields.iter() {
                collect_named(&f.data_type, out);
            }
        }
        DataType::Enum(_) => {
            if !out.iter().any(|x| x == &t) {
                out.push(t);
            }
        }
        DataType::Array(i) | DataType::Map(i) => collect_named(i, out),
        DataType::Optional { inner, .. } => collect_named(inner, out),
        _ => {}
    }
}

/// 汎用の型の標本の中身を、ホストに渡す MessagePack にする (§8.2)
pub fn generic_to_msgpack(v: &RosValue) -> Result<Vec<u8>, String> {
    let encoding = match v.get("encoding") {
        Some(RosValue::String(s)) => s.as_str(),
        _ => "",
    };
    let data: Vec<u8> = match v.get("data") {
        Some(RosValue::Bytes(b)) => b.clone(),
        Some(RosValue::List(l)) => l
            .iter()
            .map(|x| match x {
                RosValue::UInt(u) if *u <= 255 => Ok(*u as u8),
                RosValue::Int(i) if (0..=255).contains(i) => Ok(*i as u8),
                _ => Err("data is not bytes".to_owned()),
            })
            .collect::<Result<_, _>>()?,
        _ => return Err("the message has no data".to_owned()),
    };
    match encoding {
        "" | "msgpack" => {
            rmp_serde::from_slice::<Value>(&data).map_err(|e| format!("data is not MessagePack ({e})"))?;
            Ok(data)
        }
        "json" => {
            let v: Value = serde_json::from_slice(&data).map_err(|e| format!("data is not JSON ({e})"))?;
            rmp_serde::to_vec(&v).map_err(|e| e.to_string())
        }
        other => Err(format!("unknown encoding '{other}' (msgpack or json)")),
    }
}

/// 取り込みのスレッド。標本を順に juiz の値にして sink に渡す (broker-plugin-abi.md §16.5)
fn take_loop(
    inner: &Inner,
    import: Arc<Import>,
    subscription: rustorb_dds_ros2::RosSubscription,
    sink: TopicSink,
    stop: &AtomicBool,
) {
    let i = &import;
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
            // 画像 (§7.10) は本体で渡す
            if matches!(i.juiz_type, Some(DataType::Image)) {
                let r = i.message.from_data(&data).map_err(|e| e.to_string()).and_then(|v| {
                    let (desc, body) = image::from_ros(&v)?;
                    sink.deliver_body(&desc, &body).map_err(|e| format!("the host refused it: {e}"))
                });
                if let Err(e) = r {
                    if !warned_value {
                        warned_value = true;
                        log::warn!("juiz_ros2_broker: an image of the ROS 2 topic '{}' is dropped: {e}", i.ros_name);
                    } else {
                        log::debug!("juiz_ros2_broker: an image of the ROS 2 topic '{}' is dropped: {e}", i.ros_name);
                    }
                }
                continue;
            }
            let value = i.message.from_data(&data).map_err(|e| e.to_string()).and_then(|v| match &i.juiz_type {
                None => generic_to_msgpack(&v),
                Some(t) => convert::from_ros(&v, &i.message, t, &inner.maps)
                    .and_then(|v| read_value(t, &v, "").map_err(|e| e.to_string()))
                    .and_then(|v| rmp_serde::to_vec(&v).map_err(|e| e.to_string())),
            });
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

/// 型記述サービスを待つ取り込みを見直すスレッド (§7.7)。落とすと止めて待つ
pub struct Resolver {
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Drop for Resolver {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

fn resolve_loop(inner: &Inner, host: ServerHost, stop: &AtomicBool) {
    let mut warned_host = false;
    while !stop.load(Ordering::SeqCst) {
        let now = Instant::now();
        let due: Vec<usize> = {
            let pending = inner.pending.lock().unwrap_or_else(|e| e.into_inner());
            if pending.is_empty() {
                break;
            }
            pending.iter().enumerate().filter(|(_, p)| p.next_try <= now).map(|(i, _)| i).collect()
        };
        let mut added = false;
        // 後ろから見る (決まったものを取り除くため)
        for idx in due.into_iter().rev() {
            if stop.load(Ordering::SeqCst) {
                return;
            }
            let p = inner.pending.lock().unwrap_or_else(|e| e.into_inner())[idx].clone();
            match inner.resolve(&p) {
                Ok(import) => {
                    inner.taken_in(&import);
                    inner.imports.lock().unwrap_or_else(|e| e.into_inner()).push(Arc::new(import));
                    inner.pending.lock().unwrap_or_else(|e| e.into_inner()).remove(idx);
                    added = true;
                }
                Err(FetchError::NotYet(why)) => {
                    log::trace!("juiz_ros2_broker: '{}': {why}", p.ros_name);
                    inner.pending.lock().unwrap_or_else(|e| e.into_inner())[idx].next_try = now + RESOLVE_POLL;
                }
                Err(FetchError::Failed(why)) => {
                    let mut pending = inner.pending.lock().unwrap_or_else(|e| e.into_inner());
                    let q = &mut pending[idx];
                    if q.warned {
                        log::debug!("juiz_ros2_broker: the type of the ROS 2 topic '{}' is not known yet: {why}", q.ros_name);
                    } else {
                        q.warned = true;
                        log::warn!(
                            "juiz_ros2_broker: the type of the ROS 2 topic '{}' can not be taken from its writer yet: {why}. \
                             Tried again every {} s",
                            q.ros_name,
                            RESOLVE_RETRY.as_secs()
                        );
                    }
                    q.next_try = now + RESOLVE_RETRY;
                }
            }
        }
        if added && !host.topic_imports_changed() && !warned_host {
            warned_host = true;
            log::warn!(
                "juiz_ros2_broker: this juiz is too old to take in topics found after the start (broker-plugin-abi.md §16.10); \
                 update juiz, or give the type's .msg in msg_paths"
            );
        }
        let deadline = Instant::now() + RESOLVE_POLL;
        while Instant::now() < deadline && !stop.load(Ordering::SeqCst) {
            std::thread::sleep(Duration::from_millis(50));
        }
    }
    log::debug!("juiz_ros2_broker: stopped waiting for type descriptions");
}

/// 出している Topic 1 つ
pub struct Publisher {
    inner: Arc<Inner>,
    juiz_name: String,
    ros_name: String,
    /// Topic の型 (型なしは None)
    juiz_type: Option<DataType>,
    /// 汎用の型で出すとき (§8.2)
    generic: Option<GenericMeta>,
    /// 画像の Topic の header.frame_id (§7.10)
    frame_id: String,
    publisher: RosPublisher,
    warned_value: AtomicBool,
    warned_qos: AtomicBool,
}

/// 汎用の型の標本の type_name・fingerprint
#[derive(Clone, Debug)]
struct GenericMeta {
    type_name: String,
    fingerprint: String,
}

/// 汎用の型の標本 (§8.1)。data はホストの MessagePack をそのまま入れる
fn generic_value(meta: &GenericMeta, msgpack: &[u8]) -> RosValue {
    RosValue::Struct(vec![
        ("type_name".to_owned(), RosValue::String(meta.type_name.clone())),
        ("fingerprint".to_owned(), RosValue::String(meta.fingerprint.clone())),
        ("encoding".to_owned(), RosValue::String("msgpack".to_owned())),
        ("data".to_owned(), RosValue::Bytes(msgpack.to_vec())),
    ])
}

impl TopicPublisher for Publisher {
    fn write(&self, value: &[u8]) -> Result<(), BrokerError> {
        let r = match (&self.generic, &self.juiz_type) {
            (_, Some(DataType::Image)) => Err("an image topic takes images, not values".to_owned()),
            (Some(meta), _) => self.publisher.publish(&generic_value(meta, value)).map_err(|e| e.to_string()),
            (None, Some(t)) => rmp_serde::from_slice::<Value>(value)
                .map_err(|e| format!("not MessagePack ({e})"))
                .and_then(|v| read_value(t, &v, "").map_err(|e| e.to_string()))
                .and_then(|v| convert::to_ros(&v, self.publisher.message_type(), &self.inner.maps))
                .and_then(|v| self.publisher.publish(&v).map_err(|e| e.to_string())),
            (None, None) => Err("the topic has no type".to_owned()),
        };
        self.done(r);
        Ok(())
    }

    /// 画像 (§7.10)。本体を sensor_msgs/msg/Image にして書く
    fn write_body(&self, desc: &BodyDesc, body: &[u8]) -> Result<(), BrokerError> {
        let r = match &self.juiz_type {
            Some(DataType::Image) => image::to_ros(desc, body, &self.frame_id)
                .and_then(|v| self.publisher.publish(&v).map_err(|e| e.to_string())),
            _ => Err("the topic is not an image topic".to_owned()),
        };
        self.done(r);
        Ok(())
    }
}

impl Publisher {
    /// 書いた結果のログと QoS の確かめ
    fn done(&self, r: Result<(), String>) {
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

    /// `juiz idl export-ros2` で書いたパッケージを rustorb-dds-ros2 で読んだ型ハッシュは、ブローカーが同じ型の Topic に
    /// 付けるもの (export_ros2 の文を add_text したもの) と同じ (ros2-broker.md §7.9、#670)
    #[test]
    fn exported_packages_have_the_hash_of_the_broker() {
        let dir = std::env::temp_dir().join(format!("juiz_ros2_export_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(
            dir.join("robot.jidl"),
            "namespace acme.robot;\nimport idl \"juiz_std/geometry.jidl\";\nenum Mode { Idle, Run } = Idle;\n\
             record Wheel { double speed = 0.0; int id = 0; }\n\
             record Status { string name = \"\"; Mode mode = \"Idle\"; array<Wheel> wheels = []; bytes blob = \"\"; \
             double? limit = null; juiz_std.geometry.Twist twist; }\n",
        )
        .unwrap();
        let model = juiz_idl::load_files(&[dir.join("robot.jidl")]).unwrap();
        let packages =
            juiz_idl::ros2::export_ros2_packages(&model.types, &juiz_idl::ros2::Ros2PackageOptions::default(), false)
                .unwrap();
        let out = dir.join("out");
        juiz_idl::write_files(&packages.files, &out).unwrap();
        let mut from_files = TypeLibrary::with_dirs([&out]);
        let mut broker = TypeLibrary::new();
        for (n, t) in std_msgs::BUNDLED {
            from_files.add_text(n, t).unwrap();
            broker.add_text(n, t).unwrap();
        }
        let status = model.get_type("acme.robot.Status").unwrap();
        let ex = export_ros2(status, &Ros2ExportOptions::default()).unwrap();
        for m in ex.messages.iter() {
            broker.add_text(&m.ros_type, &m.text).unwrap();
        }
        for name in ["acme_robot_msgs/msg/Status", "acme_robot_msgs/msg/Wheel"] {
            assert!(from_files.find_file(&rustorb_dds_ros2::names::TypeName::parse(name).unwrap()).is_some(), "{name}");
            assert_eq!(
                from_files.message(name).unwrap().type_hash(),
                broker.message(name).unwrap().type_hash(),
                "{name}"
            );
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn generic_values_to_msgpack() {
        let msg = |enc: &str, data: Vec<u8>| {
            RosValue::Struct(vec![
                ("encoding".into(), RosValue::String(enc.into())),
                ("data".into(), RosValue::Bytes(data)),
            ])
        };
        let mp = rmp_serde::to_vec(&serde_json::json!({"a": 1})).unwrap();
        assert_eq!(generic_to_msgpack(&msg("msgpack", mp.clone())).unwrap(), mp);
        assert_eq!(generic_to_msgpack(&msg("", mp.clone())).unwrap(), mp);
        let from_json = generic_to_msgpack(&msg("json", b"{\"a\": 1}".to_vec())).unwrap();
        assert_eq!(rmp_serde::from_slice::<Value>(&from_json).unwrap(), serde_json::json!({"a": 1}));
        assert!(generic_to_msgpack(&msg("json", b"{".to_vec())).is_err());
        assert!(generic_to_msgpack(&msg("cbor", mp.clone())).is_err());
        assert!(generic_to_msgpack(&msg("msgpack", vec![0xc1])).is_err());
        let list = RosValue::Struct(vec![
            ("encoding".into(), RosValue::String("msgpack".into())),
            ("data".into(), RosValue::List(mp.iter().map(|b| RosValue::UInt(*b as u64)).collect())),
        ]);
        assert_eq!(generic_to_msgpack(&list).unwrap(), mp);
    }

    #[test]
    fn primitive_types() {
        assert_eq!(primitive_ros_type(&DataType::String), Some("std_msgs/msg/String"));
        assert_eq!(primitive_ros_type(&DataType::Double), Some("std_msgs/msg/Float64"));
        assert_eq!(primitive_ros_type(&DataType::Bytes), None);
    }
}
