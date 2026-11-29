//! ROS 2 の型記述サービス (REP-2016、`type_description_interfaces/srv/GetTypeDescription`、ros2-broker.md §7.7)
//!
//! - 取る側 ([`fetch`]): 取り込む ROS 2 の topic の書き手のノードの `<node>/get_type_description` に、書き手の
//!   型の名前と型ハッシュ (USER_DATA の `typehash=RIHS01_…;`) で型の記述を問い合わせ、.msg の文にする。
//!   書き手のノードは発見 (SEDP) から探す: 書き手と同じ participant にある `rq/…/get_type_descriptionRequest` の
//!   読み手を順に試す (1 つのプロセスに ROS 2 のノードがいくつもあっても、どれかが型を知っている)。
//!   作った .msg の文から型を組み直し、RIHS01 が書き手のものと同じことを確かめる。
//! - 出す側 ([`serve`]): ブローカーのノードの `~/get_type_description` で、出している・取り込んでいる Topic の
//!   ROS の型の記述 (と、知っていれば .msg の文) を答える。知らない型には `successful: false` で答える。
//!
//! サービスの型は ROS 2 Jazzy の type_description_interfaces の .msg・.srv (ros2_msgs/ に同梱) から作る。

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::JoinHandle;
use std::time::Duration;

use juiz_sdk::broker_cabi::BrokerError;
use juiz_sdk::log;
use rustorb_dds::rpc::{Replier, Requester, RpcConfig};
use rustorb_dds::{DomainParticipant, DynamicData, History};
use rustorb_dds_ros2::names::{topic_from_dds, DdsTopic, TypeName};
use rustorb_dds_ros2::type_description::{
    field_type, Field, FieldType, IndividualTypeDescription, TypeDescription,
};
use rustorb_dds_ros2::{MessageType, ServiceType, TypeHash, TypeLibrary, UserData, Value as RosValue};

/// サービスの型
pub const SRV_TYPE: &str = "type_description_interfaces/srv/GetTypeDescription";
/// ノードの中のサービスの名前 (rclcpp・rclpy と同じ)
pub const SERVICE_NAME: &str = "~/get_type_description";
/// ROS 2 の services の QoS の深さ
const DEPTH: usize = 10;
/// 受け取りのスレッドが止める知らせを確かめる間隔
const RECV_POLL: Duration = Duration::from_millis(200);
/// type_sources の encoding (.msg の文)
const ENCODING_MSG: &str = "msg";

/// サービスの要求・応答の QoS と型ハッシュ (ROS 2 の services の既定、examples/ros2_service と同じ)
fn rpc_config(service: &ServiceType, request_topic: &str, reply_topic: &str, client: bool) -> RpcConfig {
    let mut c = RpcConfig::with_topics(request_topic, reply_topic);
    c.writer_qos.history = History::KeepLast(DEPTH);
    c.reader_qos.history = History::KeepLast(DEPTH);
    let hash = |m: &MessageType| {
        let mut u = UserData::new();
        u.set_type_hash(&m.type_hash());
        u.to_bytes()
    };
    let (w, r) = if client { (service.request(), service.response()) } else { (service.response(), service.request()) };
    c.writer_qos.user_data = hash(w);
    c.reader_qos.user_data = hash(r);
    c
}

// ---- 型の記述と値・.msg の文 ----

fn s(v: &str) -> RosValue {
    RosValue::String(v.to_owned())
}

fn individual_value(d: &IndividualTypeDescription) -> RosValue {
    RosValue::Struct(vec![
        ("type_name".into(), s(&d.type_name)),
        (
            "fields".into(),
            RosValue::List(
                d.fields
                    .iter()
                    .map(|f| {
                        RosValue::Struct(vec![
                            ("name".into(), s(&f.name)),
                            (
                                "type".into(),
                                RosValue::Struct(vec![
                                    ("type_id".into(), RosValue::UInt(f.field_type.type_id.into())),
                                    ("capacity".into(), RosValue::UInt(f.field_type.capacity)),
                                    ("string_capacity".into(), RosValue::UInt(f.field_type.string_capacity)),
                                    ("nested_type_name".into(), s(&f.field_type.nested_type_name)),
                                ]),
                            ),
                            ("default_value".into(), s(&f.default_value)),
                        ])
                    })
                    .collect(),
            ),
        ),
    ])
}

/// `type_description_interfaces/msg/TypeDescription` の値
pub fn description_value(d: &TypeDescription) -> RosValue {
    RosValue::Struct(vec![
        ("type_description".into(), individual_value(&d.type_description)),
        (
            "referenced_type_descriptions".into(),
            RosValue::List(d.referenced_type_descriptions.iter().map(individual_value).collect()),
        ),
    ])
}

fn get<'a>(v: &'a RosValue, name: &str) -> Result<&'a RosValue, String> {
    v.get(name).ok_or_else(|| format!("the type description has no '{name}'"))
}

fn get_str(v: &RosValue, name: &str) -> Result<String, String> {
    match get(v, name)? {
        RosValue::String(s) => Ok(s.clone()),
        other => Err(format!("'{name}' is not a string ({other:?})")),
    }
}

fn get_uint(v: &RosValue, name: &str) -> Result<u64, String> {
    match get(v, name)? {
        RosValue::UInt(u) => Ok(*u),
        RosValue::Int(i) if *i >= 0 => Ok(*i as u64),
        other => Err(format!("'{name}' is not an unsigned integer ({other:?})")),
    }
}

fn get_list<'a>(v: &'a RosValue, name: &str) -> Result<&'a [RosValue], String> {
    match get(v, name)? {
        RosValue::List(l) => Ok(l),
        other => Err(format!("'{name}' is not a list ({other:?})")),
    }
}

fn individual_of(v: &RosValue) -> Result<IndividualTypeDescription, String> {
    let fields = get_list(v, "fields")?
        .iter()
        .map(|f| {
            let t = get(f, "type")?;
            Ok(Field {
                name: get_str(f, "name")?,
                field_type: FieldType {
                    type_id: u8::try_from(get_uint(t, "type_id")?).map_err(|e| e.to_string())?,
                    capacity: get_uint(t, "capacity")?,
                    string_capacity: get_uint(t, "string_capacity")?,
                    nested_type_name: get_str(t, "nested_type_name")?,
                },
                default_value: get_str(f, "default_value")?,
            })
        })
        .collect::<Result<Vec<_>, String>>()?;
    Ok(IndividualTypeDescription { type_name: get_str(v, "type_name")?, fields })
}

/// `type_description_interfaces/msg/TypeDescription` の値を読む
pub fn description_of(v: &RosValue) -> Result<TypeDescription, String> {
    Ok(TypeDescription {
        type_description: individual_of(get(v, "type_description")?)?,
        referenced_type_descriptions: get_list(v, "referenced_type_descriptions")?
            .iter()
            .map(individual_of)
            .collect::<Result<Vec<_>, String>>()?,
    })
}

/// 型の ID の要素の型 (配列の印を除いたもの) の .msg の書き方
fn base_type(t: &FieldType) -> Result<String, String> {
    let id = t.type_id;
    let base = match id {
        0 => return Err("a field has no type (FIELD_TYPE_NOT_SET)".to_owned()),
        1..=22 => id,
        49..=70 => id - field_type::ARRAY_OFFSET,
        97..=118 => id - field_type::BOUNDED_SEQUENCE_OFFSET,
        145..=166 => id - field_type::UNBOUNDED_SEQUENCE_OFFSET,
        _ => return Err(format!("unknown field type id {id}")),
    };
    Ok(match base {
        field_type::NESTED_TYPE => {
            let n = TypeName::parse(&t.nested_type_name)
                .map_err(|e| format!("nested type '{}': {e}", t.nested_type_name))?;
            format!("{}/{}", n.package, n.name)
        }
        field_type::INT8 => "int8".into(),
        field_type::UINT8 => "uint8".into(),
        field_type::INT16 => "int16".into(),
        field_type::UINT16 => "uint16".into(),
        field_type::INT32 => "int32".into(),
        field_type::UINT32 => "uint32".into(),
        field_type::INT64 => "int64".into(),
        field_type::UINT64 => "uint64".into(),
        field_type::FLOAT => "float32".into(),
        field_type::DOUBLE => "float64".into(),
        field_type::BOOLEAN => "bool".into(),
        field_type::BYTE => "byte".into(),
        field_type::STRING => "string".into(),
        field_type::WSTRING => "wstring".into(),
        field_type::BOUNDED_STRING => format!("string<={}", t.string_capacity),
        field_type::BOUNDED_WSTRING => format!("wstring<={}", t.string_capacity),
        // .msg に書き方の無い型 (.idl だけのもの)
        field_type::LONG_DOUBLE => return Err("long double has no .msg form".into()),
        field_type::CHAR => return Err("char (of .idl) has no .msg form".into()),
        field_type::WCHAR => return Err("wchar has no .msg form".into()),
        field_type::FIXED_STRING | field_type::FIXED_WSTRING => return Err("fixed strings have no .msg form".into()),
        _ => return Err(format!("unknown field type id {id}")),
    })
}

/// フィールド 1 つの .msg の行
fn field_line(f: &Field, with_default: bool) -> Result<String, String> {
    let t = &f.field_type;
    let base = base_type(t)?;
    let ty = match t.type_id {
        49..=70 => format!("{base}[{}]", t.capacity),
        97..=118 => format!("{base}[<={}]", t.capacity),
        145..=166 => format!("{base}[]"),
        _ => base,
    };
    if with_default && !f.default_value.is_empty() {
        Ok(format!("{ty} {} {}", f.name, f.default_value))
    } else {
        Ok(format!("{ty} {}", f.name))
    }
}

/// 型の記述の各メッセージ (本体と参照している型) の .msg の文。`with_default` なら既定値も書く
/// (既定値は RIHS01 に入らないので、書いても書かなくても型ハッシュは同じ)
pub fn msg_texts(d: &TypeDescription, with_default: bool) -> Result<Vec<(String, String)>, String> {
    std::iter::once(&d.type_description)
        .chain(d.referenced_type_descriptions.iter())
        .map(|t| {
            let lines = t
                .fields
                .iter()
                .map(|f| field_line(f, with_default).map_err(|e| format!("{}.{}: {e}", t.type_name, f.name)))
                .collect::<Result<Vec<_>, String>>()?;
            let mut text = format!("# {} from the ROS 2 type description service (juiz_ros2_broker)\n", t.type_name);
            for l in lines {
                text.push_str(&l);
                text.push('\n');
            }
            Ok((t.type_name.clone(), text))
        })
        .collect()
}

/// .msg の文の組から `ros_type` を組み、型ハッシュを返す。参照している型で `texts` に無いものは、
/// 探し先 `base` と、知っている文 `known` から
fn hash_of_texts(
    base: &[std::path::PathBuf],
    known: &[(String, String)],
    ros_type: &str,
    texts: &[(String, String)],
) -> Result<TypeHash, String> {
    let mut lib = TypeLibrary::with_dirs(base.iter());
    for (name, text) in known.iter().chain(texts) {
        lib.add_text(name, text).map_err(|e| e.to_string())?;
    }
    lib.message(ros_type).map(|m| m.type_hash()).map_err(|e| e.to_string())
}

// ---- 取る側 ----

/// 取れた型
#[derive(Debug, Clone)]
pub struct Fetched {
    /// 書き手の型 (`pkg/msg/Name`)
    pub ros_type: String,
    /// 書き手の型ハッシュ
    pub hash: TypeHash,
    /// 型と参照している型の .msg の文 (型 → 文)
    pub texts: Vec<(String, String)>,
    /// 答えたサービス (`/ns/node/get_type_description`)
    pub service: String,
}

/// 取れなかった理由
#[derive(Debug, Clone, PartialEq)]
pub enum FetchError {
    /// まだ書き手か、そのサービスが見えない (待てば取れるかもしれない)
    NotYet(String),
    /// 書き手は見えたが取れなかった
    Failed(String),
}

impl std::fmt::Display for FetchError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            FetchError::NotYet(m) | FetchError::Failed(m) => f.write_str(m),
        }
    }
}

/// 書き手 1 つの、型の名前と型ハッシュ
#[derive(Debug, Clone, PartialEq)]
pub struct WriterType {
    pub ros_type: String,
    pub hash: Option<TypeHash>,
    pub participant: rustorb_dds::GuidPrefix,
}

/// DDS の topic `dds_topic` (`rt/…`) の、ほかの participant の書き手の型 (`own` の participant のものと、
/// ROS 2 の型の名前でないものを除く)。`want` があればその型のものだけ
pub fn writer_types(
    dp: &DomainParticipant,
    dds_topic: &str,
    want: Option<&str>,
    own: rustorb_dds::GuidPrefix,
) -> Vec<WriterType> {
    let mut out: Vec<WriterType> = Vec::new();
    for w in dp.discovered_publications(Some(dds_topic)) {
        if w.participant_guid.prefix == own {
            continue;
        }
        let Some(name) = TypeName::from_dds_name(&w.type_name) else { continue };
        let ros_type = name.to_string();
        if want.is_some_and(|t| t != ros_type) {
            continue;
        }
        let t = WriterType { ros_type, hash: UserData::parse(&w.user_data).type_hash(), participant: w.participant_guid.prefix };
        if !out.contains(&t) {
            out.push(t);
        }
    }
    out
}

/// participant `prefix` にある型記述サービス (`/ns/node/get_type_description`) の名前と、要求・応答の DDS の topic
fn services_of(dp: &DomainParticipant, prefix: rustorb_dds::GuidPrefix) -> Vec<(String, String, String)> {
    let mut out = Vec::new();
    for r in dp.discovered_subscriptions(None) {
        if r.participant_guid.prefix != prefix {
            continue;
        }
        let Some(DdsTopic::Request(name)) = topic_from_dds(&r.topic_name) else { continue };
        if !name.ends_with("/get_type_description") {
            continue;
        }
        let Ok((rq, rr)) = rustorb_dds_ros2::names::service_to_dds(&name) else { continue };
        if !out.iter().any(|(n, _, _)| n == &name) {
            out.push((name, rq, rr));
        }
    }
    out
}

/// サービス 1 つに問い合わせる
fn ask(
    dp: &DomainParticipant,
    service: &ServiceType,
    (name, rq, rr): &(String, String, String),
    writer: &WriterType,
    hash: &TypeHash,
    timeout: Duration,
) -> Result<RosValue, String> {
    let request_topic = dp.create_dynamic_topic(rq, service.request().dynamic_type()).map_err(|e| e.to_string())?;
    let reply_topic = dp.create_dynamic_topic(rr, service.response().dynamic_type()).map_err(|e| e.to_string())?;
    let config = rpc_config(service, rq, rr, true);
    let requester = Requester::<DynamicData, DynamicData>::with_topics(dp, &request_topic, &reply_topic, &config)
        .map_err(|e| e.to_string())?;
    if !requester.wait_for_service(timeout) {
        return Err(format!("{name} is not reachable"));
    }
    let request = service
        .request()
        .to_data(&RosValue::Struct(vec![
            ("type_name".into(), s(&writer.ros_type)),
            ("type_hash".into(), s(&hash.to_string())),
            ("include_type_sources".into(), RosValue::Bool(true)),
        ]))
        .map_err(|e| e.to_string())?;
    let reply = requester.request(&request, timeout).map_err(|e| format!("{name}: {e}"))?;
    service.response().from_data(&reply).map_err(|e| format!("{name}: {e}"))
}

/// 応答から .msg の文を作り、型ハッシュを確かめる。`base`・`known` は標準の型の探し先と文
fn texts_of_reply(
    reply: &RosValue,
    writer: &WriterType,
    hash: &TypeHash,
    base: &[std::path::PathBuf],
    known: &[(String, String)],
) -> Result<Vec<(String, String)>, String> {
    if !matches!(reply.get("successful"), Some(RosValue::Bool(true))) {
        let why = reply.get("failure_reason").and_then(|v| match v {
            RosValue::String(s) => Some(s.clone()),
            _ => None,
        });
        return Err(format!("it answered that it can not ({})", why.unwrap_or_default()));
    }
    let desc = description_of(get(reply, "type_description")?)?;
    if desc.type_description.type_name != writer.ros_type {
        return Err(format!("it answered the type '{}'", desc.type_description.type_name));
    }
    if &desc.hash() != hash {
        return Err(format!("the description has the hash {}, not {hash}", desc.hash()));
    }
    // 元の .msg の文 (type_sources) があればそれを使う (定数とコメントが残る)。無い型は記述から書く
    let mut sources: BTreeMap<String, String> = BTreeMap::new();
    if let Ok(list) = get_list(reply, "type_sources") {
        for src in list {
            if let (Ok(n), Ok(e), Ok(t)) =
                (get_str(src, "type_name"), get_str(src, "encoding"), get_str(src, "raw_file_contents"))
            {
                if e == ENCODING_MSG && !t.is_empty() {
                    sources.insert(n, t);
                }
            }
        }
    }
    let mut tried = Vec::new();
    for (use_sources, with_default) in [(true, true), (false, true), (false, false)] {
        if use_sources && sources.is_empty() {
            continue;
        }
        let mut texts = msg_texts(&desc, with_default)?;
        if use_sources {
            for (n, t) in texts.iter_mut() {
                if let Some(src) = sources.get(n) {
                    *t = src.clone();
                }
            }
        }
        match hash_of_texts(base, known, &writer.ros_type, &texts) {
            Ok(h) if &h == hash => return Ok(texts),
            Ok(h) => tried.push(format!("the .msg made has the hash {h}")),
            Err(e) => tried.push(e),
        }
    }
    Err(format!("the type can not be made from the description ({})", tried.join("; ")))
}

/// DDS の topic `dds_topic` (`rt/…`) の書き手の型を、書き手のノードの型記述サービスから取る。
/// `want` は conf の `type` (書いていれば)。`base`・`known` は標準の型の探し先と文 (応答の文が参照する型を
/// 解決する)。`own` は自分の participant
#[allow(clippy::too_many_arguments)]
pub fn fetch(
    dp: &DomainParticipant,
    service: &ServiceType,
    dds_topic: &str,
    want: Option<&str>,
    own: rustorb_dds::GuidPrefix,
    base: &[std::path::PathBuf],
    known: &[(String, String)],
    timeout: Duration,
) -> Result<Fetched, FetchError> {
    let writers = writer_types(dp, dds_topic, want, own);
    if writers.is_empty() {
        return Err(FetchError::NotYet(format!("no writer of '{dds_topic}' is seen yet")));
    }
    let mut reasons = Vec::new();
    let mut any_service = false;
    for w in writers.iter() {
        let Some(hash) = w.hash else {
            reasons.push(format!(
                "the writer of {} has no type hash (ROS 2 Humble has no type description service; give the .msg in msg_paths)",
                w.ros_type
            ));
            continue;
        };
        let services = services_of(dp, w.participant);
        for svc in services.iter() {
            any_service = true;
            match ask(dp, service, svc, w, &hash, timeout).and_then(|r| texts_of_reply(&r, w, &hash, base, known)) {
                Ok(texts) => {
                    return Ok(Fetched { ros_type: w.ros_type.clone(), hash, texts, service: svc.0.clone() })
                }
                Err(e) => {
                    log::debug!("juiz_ros2_broker: {}: {e}", svc.0);
                    reasons.push(format!("{}: {e}", svc.0));
                }
            }
        }
    }
    if !any_service && reasons.is_empty() {
        return Err(FetchError::NotYet(format!(
            "the writer of '{dds_topic}' ({}) has no type description service seen yet",
            writers.iter().map(|w| w.ros_type.as_str()).collect::<Vec<_>>().join(", ")
        )));
    }
    Err(FetchError::Failed(reasons.join("; ")))
}

// ---- 出す側 ----

/// 型を引く口: (要求の型の名前, 型ハッシュ) → (型, 知っている .msg の文 (型 → 文))
pub type Lookup = dyn Fn(&str, &str) -> Option<(MessageType, Vec<(String, String)>)> + Send + Sync;

/// 応答の値
pub fn answer(found: Option<(MessageType, Vec<(String, String)>)>, include_sources: bool) -> RosValue {
    match found {
        None => RosValue::Struct(vec![
            ("successful".into(), RosValue::Bool(false)),
            ("failure_reason".into(), s("Type not currently in use by this node")),
        ]),
        Some((m, texts)) => {
            let desc = m.type_description();
            let sources = if include_sources {
                texts
                    .iter()
                    .map(|(n, t)| {
                        RosValue::Struct(vec![
                            ("type_name".into(), s(n)),
                            ("encoding".into(), s(ENCODING_MSG)),
                            ("raw_file_contents".into(), s(t)),
                        ])
                    })
                    .collect()
            } else {
                Vec::new()
            };
            RosValue::Struct(vec![
                ("successful".into(), RosValue::Bool(true)),
                ("failure_reason".into(), s("")),
                ("type_description".into(), description_value(&desc)),
                ("type_sources".into(), RosValue::List(sources)),
                ("extra_information".into(), RosValue::List(Vec::new())),
            ])
        }
    }
}

/// 動いているサービス。落とすと受け取りのスレッドを止めて待つ
pub struct Provider {
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Drop for Provider {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// サービス `service_name` (`/ns/node/get_type_description`) を出す。`keep` は participant を
/// Replier より後まで生かしておくためのもの (受け取りのスレッドが持つ)
pub fn serve<K: Send + 'static>(
    dp: &DomainParticipant,
    keep: K,
    service: &ServiceType,
    service_name: &str,
    lookup: Arc<Lookup>,
) -> Result<Provider, BrokerError> {
    let (rq, rr) =
        rustorb_dds_ros2::names::service_to_dds(service_name).map_err(|e| BrokerError::error(format!("ros2: {e}")))?;
    let fail = |e: rustorb_dds::Error| BrokerError::error(format!("ros2: can not serve {service_name}. {e}"));
    let request_topic = dp.create_dynamic_topic(&rq, service.request().dynamic_type()).map_err(fail)?;
    let reply_topic = dp.create_dynamic_topic(&rr, service.response().dynamic_type()).map_err(fail)?;
    let config = rpc_config(service, &rq, &rr, false);
    let replier =
        Replier::<DynamicData, DynamicData>::with_topics(dp, &request_topic, &reply_topic, &config).map_err(fail)?;
    log::info!("juiz_ros2_broker: serving the ROS 2 service {service_name} ({SRV_TYPE})");
    let stop = Arc::new(AtomicBool::new(false));
    let thread = {
        let stop = stop.clone();
        let service = service.clone();
        let name = service_name.to_owned();
        std::thread::Builder::new().name("ros2_broker_type_desc".to_owned()).spawn(move || {
            let _keep = keep;
            while !stop.load(Ordering::SeqCst) {
                let requests = match replier.receive_requests(RECV_POLL) {
                    Ok(r) => r,
                    Err(e) => {
                        log::error!("juiz_ros2_broker: receiving {name} requests failed. {e}");
                        std::thread::sleep(RECV_POLL);
                        continue;
                    }
                };
                for r in requests {
                    let req = match service.request().from_data(&r.data) {
                        Ok(v) => v,
                        Err(e) => {
                            log::debug!("juiz_ros2_broker: {name}: a request can not be read. {e}");
                            continue;
                        }
                    };
                    let field = |k: &str| match req.get(k) {
                        Some(RosValue::String(s)) => s.clone(),
                        _ => String::new(),
                    };
                    let (type_name, type_hash) = (field("type_name"), field("type_hash"));
                    let include = matches!(req.get("include_type_sources"), Some(RosValue::Bool(true)));
                    let found = lookup(&type_name, &type_hash);
                    log::debug!(
                        "juiz_ros2_broker: {name}: '{type_name}' ({type_hash}) is {}",
                        if found.is_some() { "answered" } else { "not known here" }
                    );
                    let reply = match service.response().to_data(&answer(found, include)) {
                        Ok(d) => d,
                        Err(e) => {
                            log::warn!("juiz_ros2_broker: {name}: the reply can not be made. {e}");
                            continue;
                        }
                    };
                    if let Err(e) = replier.send_reply(&reply, &r.id) {
                        log::warn!("juiz_ros2_broker: {name}: sending the reply failed. {e}");
                    }
                }
            }
            log::debug!("juiz_ros2_broker: stopped {name}");
        })?
    };
    Ok(Provider { stop, thread: Some(thread) })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::std_msgs;

    fn bundled() -> Vec<(String, String)> {
        std_msgs::BUNDLED.iter().map(|(n, t)| (n.to_string(), t.to_string())).collect()
    }

    fn library() -> TypeLibrary {
        let mut lib = TypeLibrary::new();
        for (name, text) in std_msgs::BUNDLED.iter().chain(std_msgs::TYPE_DESCRIPTION) {
            lib.add_text(name, text).unwrap();
        }
        lib
    }

    /// 記述 → 値 → 記述、記述 → .msg → 同じ型ハッシュ
    #[test]
    fn descriptions_round_trip_and_make_the_same_type() {
        let mut lib = library();
        lib.add_text(
            "demo_msgs/msg/Probe",
            "std_msgs/Header header\nint32[3] a\nstring<=8 name \"x\"\nfloat64[] values\ngeometry_msgs/Twist[<=2] twists\nbyte b\nuint8[] data\nbool ok true\n",
        )
        .unwrap();
        let m = lib.message("demo_msgs/msg/Probe").unwrap();
        let desc = m.type_description();
        assert_eq!(description_of(&description_value(&desc)).unwrap(), desc);
        for with_default in [true, false] {
            let texts = msg_texts(&desc, with_default).unwrap();
            assert_eq!(texts[0].0, "demo_msgs/msg/Probe");
            assert_eq!(hash_of_texts(&[], &bundled(), "demo_msgs/msg/Probe", &texts).unwrap(), m.type_hash());
        }
        let texts = msg_texts(&desc, false).unwrap();
        assert!(texts[0].1.contains("int32[3] a\nstring<=8 name\nfloat64[] values\ngeometry_msgs/Twist[<=2] twists\n"), "{}", texts[0].1);
    }

    /// サービスの型は ROS 2 Jazzy の型ハッシュ (ros2 interface の .json と同じ値)
    #[test]
    fn the_service_type_is_made() {
        let lib = library();
        let srv = lib.service(SRV_TYPE).unwrap();
        assert_eq!(srv.request().name().to_string(), "type_description_interfaces/srv/GetTypeDescription_Request");
        let reply = srv.response().to_data(&answer(Some((lib.message("std_msgs/msg/String").unwrap(), vec![])), true)).unwrap();
        let v = srv.response().from_data(&reply).unwrap();
        let w = WriterType {
            ros_type: "std_msgs/msg/String".into(),
            hash: None,
            participant: rustorb_dds::GuidPrefix([0; 12]),
        };
        let hash = lib.message("std_msgs/msg/String").unwrap().type_hash();
        let texts = texts_of_reply(&v, &w, &hash, &[], &[]).unwrap();
        assert_eq!(texts, vec![("std_msgs/msg/String".to_owned(), "# std_msgs/msg/String from the ROS 2 type description service (juiz_ros2_broker)\nstring data\n".to_owned())]);
        let none = srv.response().to_data(&answer(None, true)).unwrap();
        let e = texts_of_reply(&srv.response().from_data(&none).unwrap(), &w, &hash, &[], &[]).unwrap_err();
        assert!(e.contains("Type not currently in use"), "{e}");
    }
}
