//! ROS 2 の service と juiz の Process (ros2-broker.md §17、Step 8 #673)
//!
//! broker-plugin-abi.md §17 の Process の口で、
//!
//! - 取り込む ([`ServiceLayer::imports`]・[`ServiceLayer::open`]): conf の `services` の `from_ros` の項目を、
//!   juiz の Process (型 `ros2.<pkg>.srv.<Name>`) としてホストに知らせる。Process を呼ぶと DDS-RPC の Requester で
//!   ROS 2 の service を呼ぶ。引数は Request のフィールド、戻り値は Response のレコード。
//! - 出す ([`ServiceLayer::export`]): ホストが渡す System の Process のうち conf (`export_services`) で選んだものを、
//!   DDS-RPC の Replier で ROS 2 の service として出す。サービスの型は conf の `type`、無ければ Process の型から作る
//!   (juiz_idl の `export_ros2_service`、§17.4)。
//!
//! 値の行き来は Topic と同じ規則 ([`crate::convert`]、§7.3)。

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

use juiz_idl::ros2::{export_ros2_service, import_service, Ros2ServiceSpec, RESULT_FIELD};
use juiz_sdk::broker_cabi::{
    BrokerError, ProcessInfo, ServiceArgument, ServiceClient, ServiceDecl, ServiceExport, ServiceHandler,
};
use juiz_sdk::log;
use juiz_types::{read_value, DataType, RecordField, RecordType, TypeSchema};
use rustorb_dds::rpc::{Replier, Requester, RpcConfig};
use rustorb_dds::{DynamicData, History};
use rustorb_dds_ros2::{MessageType, ServiceType, UserData};
use serde_json::{Map, Value};

use crate::conf::{Export, ServiceDirection, ServiceEntry};
use crate::convert;
use crate::participant::SharedParticipant;
use crate::topics::{default_ros_name, TopicLayer};

/// 受け取りのスレッドが止める知らせを確かめる間隔
const RECV_POLL: Duration = Duration::from_millis(200);
/// ROS 2 の services の既定の QoS の深さ (KEEP_LAST 10)
const DEPTH: usize = 10;
/// 出すときの Request の juiz の型 (仮のレコード) の名前空間
const TMP_NAMESPACE: &str = "juiz_srv_tmp";

/// サービスの要求・応答の QoS と型ハッシュ (ROS 2 の services の既定、RELIABLE・VOLATILE・KEEP_LAST 10)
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

fn err(m: impl Into<String>) -> BrokerError {
    BrokerError::error(format!("ros2: {}", m.into()))
}

/// 型の JSON の型参照
fn schema_value(t: &DataType) -> Result<Value, String> {
    let s = TypeSchema::from_data_type(t).map_err(|e| e.to_string())?;
    serde_json::to_value(s).map_err(|e| e.to_string())
}

/// 取り込んだ service 1 つ (§17.2)
struct Imported {
    decl: ServiceDecl,
    ros_name: String,
    service: ServiceType,
    request: DataType,
    response: DataType,
    timeout: Duration,
}

/// Process の口の層
pub struct ServiceLayer {
    topics: Arc<TopicLayer>,
    participant: Arc<SharedParticipant>,
    imports: Vec<Arc<Imported>>,
    connect_timeout: Duration,
    /// 出している ROS 名 → juiz の Process の名前
    exported: Arc<Mutex<HashMap<String, String>>>,
}

impl ServiceLayer {
    /// conf の `services` の取り込みの型を決める (server_start の中で呼ぶ)。決められないものは warn で除く
    pub fn start(
        topics: Arc<TopicLayer>,
        participant: Arc<SharedParticipant>,
        timeout: Duration,
        connect_timeout: Duration,
    ) -> ServiceLayer {
        let mut imports = Vec::new();
        for entry in topics.conf().services.iter().filter(|s| s.direction == ServiceDirection::FromRos) {
            match make_import(&topics, entry, timeout) {
                Ok(i) => {
                    log::info!(
                        "juiz_ros2_broker: takes the ROS 2 service '{}' ({}) in as the juiz process '{}'",
                        i.ros_name,
                        i.service.name(),
                        i.decl.name
                    );
                    imports.push(Arc::new(i));
                }
                Err(e) => log::warn!(
                    "juiz_ros2_broker: the ROS 2 service '{}' is not taken in: {e} (searched {:?}, AMENT_PREFIX_PATH)",
                    entry.ros_name.as_deref().unwrap_or_default(),
                    topics.conf().msg_paths
                ),
            }
        }
        ServiceLayer { topics, participant, imports, connect_timeout, exported: Arc::default() }
    }

    pub fn imports(&self) -> Vec<ServiceDecl> {
        self.imports.iter().map(|i| i.decl.clone()).collect()
    }

    /// 取り込んだ service の呼び出し口。Requester はここで作る
    pub fn open(&self, decl: ServiceDecl) -> Result<Option<Box<dyn ServiceClient>>, BrokerError> {
        let Some(i) = self.imports.iter().find(|i| i.decl.name == decl.name).cloned() else {
            return Ok(None);
        };
        let (rq, rr) = rustorb_dds_ros2::names::service_to_dds(&i.ros_name).map_err(|e| err(e.to_string()))?;
        let dp = self.participant.participant();
        let fail = |e: rustorb_dds::Error| err(format!("can not call {}. {e}", i.ros_name));
        let request_topic = dp.create_dynamic_topic(&rq, i.service.request().dynamic_type()).map_err(fail)?;
        let reply_topic = dp.create_dynamic_topic(&rr, i.service.response().dynamic_type()).map_err(fail)?;
        let config = rpc_config(&i.service, &rq, &rr, true);
        let requester =
            Requester::<DynamicData, DynamicData>::with_topics(dp, &request_topic, &reply_topic, &config).map_err(fail)?;
        Ok(Some(Box::new(Client {
            import: i,
            requester,
            connect_timeout: self.connect_timeout,
            topics: self.topics.clone(),
            _participant: self.participant.clone(),
        })))
    }

    /// Process を出すか決め、出すなら Replier を作る (§17.3)
    pub fn export(&self, process: ProcessInfo, handler: ServiceHandler) -> Result<Option<Box<dyn ServiceExport>>, BrokerError> {
        let conf = self.topics.conf();
        let entry = conf.services.iter().find(|s| s.juiz == process.name);
        let listed = matches!(entry, Some(e) if e.direction == ServiceDirection::ToRos);
        let selected = match conf.export_services {
            Export::None => false,
            Export::Listed => listed,
            Export::Typed => entry.is_none() || listed,
        };
        if !selected {
            return Ok(None);
        }
        let ros_name = match entry.and_then(|e| e.ros_name.clone()) {
            Some(r) => r,
            None => default_ros_name(&conf.ros_namespace, &process.name),
        };
        let types = match export_types(&self.topics, &process, entry) {
            Ok(t) => t,
            Err(e) => {
                if listed {
                    log::warn!("juiz_ros2_broker: the process '{}' is not served as a ROS 2 service: {e}", process.name);
                } else {
                    log::debug!("juiz_ros2_broker: the process '{}' is not served as a ROS 2 service: {e}", process.name);
                }
                return Ok(None);
            }
        };
        {
            let mut exported = self.exported.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(other) = exported.get(&ros_name) {
                log::error!(
                    "juiz_ros2_broker: the process '{}' is not served: '{other}' is already served as the ROS 2 service '{ros_name}'",
                    process.name
                );
                return Ok(None);
            }
            exported.insert(ros_name.clone(), process.name.clone());
        }
        match serve(self, &process, &ros_name, types, handler) {
            Ok(e) => Ok(Some(Box::new(e))),
            Err(e) => {
                self.exported.lock().unwrap_or_else(|e| e.into_inner()).remove(&ros_name);
                Err(e)
            }
        }
    }
}

fn make_import(topics: &TopicLayer, entry: &ServiceEntry, timeout: Duration) -> Result<Imported, String> {
    let ros_name = entry.ros_name.clone().ok_or("no ros_name")?;
    let ros_type = entry.ros_type.clone().ok_or("no type")?;
    let service = topics.library().service(&ros_type).map_err(|e| e.to_string())?;
    let types = import_service(&ros_type, &topics.import_options()).map_err(|e| e.to_string())?;
    let DataType::Record(req) = &types.request else {
        return Err(format!("the request of {ros_type} is not a record"));
    };
    let arguments = req
        .fields
        .iter()
        .map(|f| -> Result<ServiceArgument, String> {
            Ok(ServiceArgument {
                name: f.name.clone(),
                schema: Some(schema_value(&f.data_type)?),
                default: f.default_as_dict().unwrap_or_else(|| juiz_idl::zero_value(&f.data_type)),
                description: f.doc.clone().unwrap_or_default(),
            })
        })
        .collect::<Result<Vec<_>, _>>()?;
    let n = rustorb_dds_ros2::names::TypeName::parse(&ros_type).map_err(|e| e.to_string())?;
    topics.serve_type(service.request());
    topics.serve_type(service.response());
    Ok(Imported {
        decl: ServiceDecl {
            name: entry.juiz.clone(),
            type_name: format!("ros2.{}.srv.{}", n.package, n.name),
            description: format!("the ROS 2 service {ros_name} ({ros_type})"),
            arguments,
            output_schema: Some(schema_value(&types.response)?),
        },
        ros_name,
        service,
        request: types.request,
        response: types.response,
        timeout: entry.timeout.unwrap_or(timeout),
    })
}

/// 取り込んだ service の呼び出し口
struct Client {
    import: Arc<Imported>,
    requester: Requester<DynamicData, DynamicData>,
    connect_timeout: Duration,
    topics: Arc<TopicLayer>,
    /// participant を Requester より後まで生かす
    _participant: Arc<SharedParticipant>,
}

impl ServiceClient for Client {
    fn call(&self, args: &[u8]) -> Result<Vec<u8>, BrokerError> {
        let i = &self.import;
        let maps = self.topics.maps();
        let given: Value = rmp_serde::from_slice(args).map_err(|e| err(format!("{}: the arguments are not MessagePack ({e})", i.ros_name)))?;
        let request = read_value(&i.request, &given, "")
            .map_err(|e| e.to_string())
            .and_then(|v| convert::to_ros(&v, i.service.request(), maps))
            .and_then(|v| i.service.request().to_data(&v).map_err(|e| e.to_string()))
            .map_err(|e| err(format!("service {}: the arguments can not be a request: {e}", i.ros_name)))?;
        if !self.requester.wait_for_service(self.connect_timeout) {
            return Err(BrokerError::unavailable(format!("ros2: service {} is not available", i.ros_name)));
        }
        let id = self
            .requester
            .send_request(&request)
            .map_err(|e| err(format!("service {}: sending the request failed. {e}", i.ros_name)))?;
        let reply = match self.requester.receive_reply(&id, i.timeout) {
            Ok(r) => r,
            Err(rustorb_dds::Error::Timeout) => {
                return Err(BrokerError::timeout(format!(
                    "ros2: service {}: no response within {} ms",
                    i.ros_name,
                    i.timeout.as_millis()
                )))
            }
            Err(e) => return Err(err(format!("service {}: {e}", i.ros_name))),
        };
        i.service
            .response()
            .from_data(&reply)
            .map_err(|e| e.to_string())
            .and_then(|v| convert::from_ros(&v, i.service.response(), &i.response, maps))
            .and_then(|v| read_value(&i.response, &v, "").map_err(|e| e.to_string()))
            .and_then(|v| rmp_serde::to_vec(&v).map_err(|e| e.to_string()))
            .map_err(|e| err(format!("service {}: the response can not be read: {e}", i.ros_name)))
    }
}

/// 出す service の型と、値の読み方
struct ExportTypes {
    service: ServiceType,
    /// Request を引数の辞書に読む juiz の型 (レコード)
    request: DataType,
    /// Request から Process に渡す引数の名前 (Request にあって、ここに無いフィールドは捨てる)
    arguments: Vec<String>,
    /// 戻り値の juiz の型 (型の無い戻り値なら None)
    output: Option<DataType>,
    /// 戻り値を Response の `result` に入れる (自動の型)。false なら §7.3 の規則で Response にする
    wrap_result: bool,
}

fn data_type(schema: &Option<Value>) -> Result<Option<DataType>, String> {
    match schema {
        None | Some(Value::Null) => Ok(None),
        Some(v) => {
            let s: TypeSchema = serde_json::from_value(v.clone()).map_err(|e| e.to_string())?;
            s.validate().map(Some).map_err(|e| e.to_string())
        }
    }
}

fn has_image(t: &DataType) -> bool {
    *t == DataType::Image
}

/// 出す Process のサービスの型を決める (§17.4)
fn export_types(topics: &TopicLayer, p: &ProcessInfo, entry: Option<&ServiceEntry>) -> Result<ExportTypes, String> {
    let output = data_type(&p.output_schema)?;
    let mut args = Vec::new();
    for a in p.arguments.iter() {
        let t = data_type(&a.schema).map_err(|e| format!("argument '{}': {e}", a.name))?;
        if t.as_ref().is_some_and(has_image) {
            return Err(format!("argument '{}' is an image; images are not carried by services", a.name));
        }
        args.push((a.name.clone(), t));
    }
    if output.as_ref().is_some_and(has_image) {
        return Err("the return value is an image; images are not carried by services".to_owned());
    }
    if let Some(ros_type) = entry.and_then(|e| e.ros_type.as_ref()) {
        // conf の type (§17.4 の 1)。引数は Request のフィールドと名前で対応させる
        let service = topics.library().service(ros_type).map_err(|e| e.to_string())?;
        let types = import_service(ros_type, &topics.import_options()).map_err(|e| e.to_string())?;
        let DataType::Record(req) = &types.request else {
            return Err(format!("the request of {ros_type} is not a record"));
        };
        let arguments = args
            .iter()
            .filter(|(n, _)| req.fields.iter().any(|f| &f.name == n))
            .map(|(n, _)| n.clone())
            .collect();
        topics.serve_type(service.request());
        topics.serve_type(service.response());
        return Ok(ExportTypes { service, request: types.request, arguments, output, wrap_result: false });
    }
    // Process の型から作る (§17.4 の 2)
    let Some(output) = output else {
        return Err("the return value has no type; give the service type with 'type' in the conf".to_owned());
    };
    let mut arguments = Vec::new();
    for (n, t) in args.iter() {
        match t {
            Some(t) => arguments.push((n.clone(), t.clone())),
            None => {
                return Err(format!("argument '{n}' has no type; give the service type with 'type' in the conf"))
            }
        }
    }
    let spec = Ros2ServiceSpec { type_name: p.type_name.clone(), arguments: arguments.clone(), output: output.clone() };
    let ex = export_ros2_service(&spec, &topics.export_options()).map_err(|e| e.to_string())?;
    topics.add_exported(&ex.messages, Some((&ex.ros_type, &ex.text)))?;
    let service = topics.library().service(&ex.ros_type).map_err(|e| e.to_string())?;
    let mut request = RecordType::new(TMP_NAMESPACE, "Request");
    for (n, t) in arguments.iter() {
        request = request.field(RecordField::new(n, t.clone()));
    }
    topics.serve_type(service.request());
    topics.serve_type(service.response());
    Ok(ExportTypes {
        service,
        request: DataType::Record(request),
        arguments: arguments.into_iter().map(|(n, _)| n).collect(),
        output: Some(output),
        wrap_result: true,
    })
}

/// 出している service。落とすと受け取りのスレッドを止めて待つ (処理中の呼び出しが戻るのを待つ、
/// broker-plugin-abi.md §17.5)
struct Exported {
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
    ros_name: String,
    exported: Arc<Mutex<HashMap<String, String>>>,
}

impl ServiceExport for Exported {}

impl Drop for Exported {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
        self.exported.lock().unwrap_or_else(|e| e.into_inner()).remove(&self.ros_name);
        log::debug!("juiz_ros2_broker: stopped serving the ROS 2 service {}", self.ros_name);
    }
}

fn serve(
    layer: &ServiceLayer,
    p: &ProcessInfo,
    ros_name: &str,
    types: ExportTypes,
    handler: ServiceHandler,
) -> Result<Exported, BrokerError> {
    let (rq, rr) = rustorb_dds_ros2::names::service_to_dds(ros_name).map_err(|e| err(format!("'{ros_name}': {e}")))?;
    let dp = layer.participant.participant();
    let fail = |e: rustorb_dds::Error| err(format!("can not serve {ros_name}. {e}"));
    let request_topic = dp.create_dynamic_topic(&rq, types.service.request().dynamic_type()).map_err(fail)?;
    let reply_topic = dp.create_dynamic_topic(&rr, types.service.response().dynamic_type()).map_err(fail)?;
    let config = rpc_config(&types.service, &rq, &rr, false);
    let replier =
        Replier::<DynamicData, DynamicData>::with_topics(dp, &request_topic, &reply_topic, &config).map_err(fail)?;
    log::info!(
        "juiz_ros2_broker: serves the juiz process '{}' as the ROS 2 service {ros_name} ({})",
        p.name,
        types.service.name()
    );
    let stop = Arc::new(AtomicBool::new(false));
    let thread = {
        let stop = stop.clone();
        let name = ros_name.to_owned();
        let topics = layer.topics.clone();
        let keep = layer.participant.clone();
        std::thread::Builder::new().name("ros2_broker_service".to_owned()).spawn(move || {
            let _keep = keep;
            let mut warned = false;
            while !stop.load(Ordering::SeqCst) {
                let requests = match replier.receive_requests(RECV_POLL) {
                    Ok(r) => r,
                    Err(e) => {
                        log::error!("juiz_ros2_broker: receiving the requests of {name} failed. {e}");
                        std::thread::sleep(RECV_POLL);
                        continue;
                    }
                };
                for r in requests {
                    let reply = answer(&topics, &types, &handler, &r.data);
                    match reply {
                        Ok(reply) => {
                            if let Err(e) = replier.send_reply(&reply, &r.id) {
                                log::warn!("juiz_ros2_broker: {name}: sending the reply failed. {e}");
                            }
                        }
                        // 応答を返さない (§17.3)
                        Err(e) if !warned => {
                            warned = true;
                            log::warn!("juiz_ros2_broker: {name}: a request is not answered: {e}");
                        }
                        Err(e) => log::debug!("juiz_ros2_broker: {name}: a request is not answered: {e}"),
                    }
                }
            }
        })?
    };
    Ok(Exported { stop, thread: Some(thread), ros_name: ros_name.to_owned(), exported: layer.exported.clone() })
}

/// 要求 1 つを Process に渡し、応答を作る
fn answer(topics: &TopicLayer, t: &ExportTypes, handler: &ServiceHandler, data: &DynamicData) -> Result<DynamicData, String> {
    let maps = topics.maps();
    let req = t.service.request().from_data(data).map_err(|e| format!("the request can not be read ({e})"))?;
    let value = convert::from_ros(&req, t.service.request(), &t.request, maps)?;
    let Value::Object(given) = value else {
        return Err("the request is not a record".to_owned());
    };
    let args: Map<String, Value> = given.into_iter().filter(|(k, _)| t.arguments.contains(k)).collect();
    let args = rmp_serde::to_vec_named(&Value::Object(args)).map_err(|e| e.to_string())?;
    let ret = handler.call(&args).map_err(|e| format!("the process failed: {e}"))?;
    let ret: Value = rmp_serde::from_slice(&ret).map_err(|e| format!("the return value is not MessagePack ({e})"))?;
    let ret = match &t.output {
        Some(o) => read_value(o, &ret, "").map_err(|e| format!("the return value: {e}"))?,
        None => ret,
    };
    let ros = if t.wrap_result {
        if t.output == Some(DataType::Null) {
            // 空の Response (ROS 2 の型は仮のフィールドを持つことがあるので、0 の値で埋める)
            convert::to_ros(&Value::Object(Map::new()), t.service.response(), maps)?
        } else {
            let mut m = Map::new();
            m.insert(RESULT_FIELD.to_owned(), ret);
            convert::to_ros(&Value::Object(m), t.service.response(), maps)?
        }
    } else {
        convert::to_ros(&ret, t.service.response(), maps)?
    };
    t.service.response().to_data(&ros).map_err(|e| format!("the response can not be made ({e})"))
}
