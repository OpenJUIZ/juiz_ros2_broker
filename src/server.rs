//! ROS 2 ブローカーのサーバー (ros2-broker.md §4.2、broker-plugin-abi.md §5.3)
//!
//! DDS-RPC の Replier で受けた要求のフレームを読み口にしてホストに渡し (ホストが要求を処理する)、
//! ホストの書く応答のフレームを、要求を出した Requester にだけ返す。

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

use juiz_sdk::broker_cabi::{
    BrokerError, ProcessInfo, ServerHandle, ServerHost, ServiceClient, ServiceDecl, ServiceExport, ServiceHandler,
    TopicDecl, TopicInfo, TopicPublisher, TopicSink, TopicSubscriber,
};
use juiz_sdk::log;
use rustorb_dds::rpc::{Replier, Request, RpcConfig};
use serde_json::Value;

use crate::frame::Frame;
use crate::name::BrokerName;
use crate::participant::{self, SharedParticipant};
use crate::schema_service::{self, SchemaService};
use crate::services::ServiceLayer;
use crate::topics::TopicLayer;
use crate::crud_topics;

/// 受け取り用のスレッドが、止める知らせを確かめる間隔
const RECV_POLL: Duration = Duration::from_millis(200);

type CrudReplier = Replier<Frame, Frame>;

/// 待ち受け中のサーバー。フィールドは書いた順に落ちるので、Topic の層と Replier を participant より先に置く
pub struct Server {
    /// 型記述サービスを待つ取り込みを見直すスレッド (§7.7)。Topic の層より先に落とす
    _resolver: Option<crate::topics::Resolver>,
    /// ノードの型記述サービス (§7.7)
    _type_description: Option<crate::type_description::Provider>,
    /// 型の名前から schema を引くサービス (§8.3)。Topic の層より先に落とす
    _schema: Option<SchemaService>,
    /// ROS 2 の service の層 (§17)。Topic の層より先に落とす
    services: ServiceLayer,
    /// ROS 2 の Topic の層 (§5〜§9)
    topics: Arc<TopicLayer>,
    stop: Arc<AtomicBool>,
    recv: Option<JoinHandle<()>>,
    /// 処理中の要求のスレッド
    requests: Arc<Mutex<Vec<JoinHandle<()>>>>,
    _replier: Arc<CrudReplier>,
    participant: Arc<SharedParticipant>,
    name: BrokerName,
}

/// manifest の name。無い・空なら自動の名前 (§3)。
/// conf に name が無いとき、ホストは仮の名前として種類名 `ros2` を入れて渡す (default_port が無いため、
/// broker-plugin-abi.md §5.3) ので、`ros2` だけの名前も書いていないものとする (`ros2:0` と書けばその名前になる)
fn server_name(manifest: &Value) -> Result<BrokerName, BrokerError> {
    match manifest.get("name") {
        None | Some(Value::Null) => Ok(BrokerName::automatic()),
        Some(Value::String(s)) if s.is_empty() || s == crate::TYPE_NAME => Ok(BrokerName::automatic()),
        Some(Value::String(s)) => BrokerName::parse(s),
        Some(v) => Err(BrokerError::error(format!("the ros2 broker name must be a string ({v})"))),
    }
}

/// 待ち受けを始める。実際の名前 `<instance>:<domain_id>` と一緒に返す
pub(crate) fn start(manifest: &Value, host: ServerHost) -> Result<(Server, String), BrokerError> {
    log::info!("juiz_ros2_broker: start(manifest='{manifest}')");
    let name = server_name(manifest)?;
    let participant = participant::get(name.domain_id)?;
    // conf の ros2: を先に読む (読めなければ起動しない、§10)
    let topics = Arc::new(TopicLayer::start(manifest, &name.instance, participant.clone())?);
    let schema = if topics.schema_service() {
        Some(schema_service::start(&participant, topics.clone())?)
    } else {
        None
    };
    let type_description = if topics.type_description_service() {
        let service_name = topics
            .node()
            .expand(crate::type_description::SERVICE_NAME)
            .map_err(|e| BrokerError::error(format!("ros2: {e}")))?;
        let layer = topics.clone();
        let lookup: Arc<crate::type_description::Lookup> = Arc::new(move |n: &str, h: &str| layer.served_type(n, h));
        Some(crate::type_description::serve(
            participant.participant(),
            participant.clone(),
            &topics.type_description_type(),
            &service_name,
            lookup,
        )?)
    } else {
        None
    };
    let resolver = topics.start_resolver(host)?;
    let services = ServiceLayer::start(
        topics.clone(),
        participant.clone(),
        crate::millis(manifest, "timeout_ms", crate::DEFAULT_TIMEOUT)?,
        crate::millis(manifest, "connect_timeout_ms", crate::DEFAULT_CONNECT_TIMEOUT)?,
    );
    let (request_topic, reply_topic) = crud_topics(&name.instance);
    let replier = {
        let dp = participant.participant();
        let request = dp
            .create_topic::<Frame>(&request_topic)
            .map_err(|e| BrokerError::error(format!("can not create the topic '{request_topic}'. {e}")))?;
        let reply = dp
            .create_topic::<Frame>(&reply_topic)
            .map_err(|e| BrokerError::error(format!("can not create the topic '{reply_topic}'. {e}")))?;
        let config = RpcConfig::with_topics(&request_topic, &reply_topic);
        Replier::with_topics(dp, &request, &reply, &config)
            .map_err(|e| BrokerError::error(format!("can not create the replier of ros2://{name}. {e}")))?
    };
    let replier = Arc::new(replier);
    log::info!("juiz_ros2_broker: serving ros2://{name} on the topics '{request_topic}' and '{reply_topic}'");

    let stop = Arc::new(AtomicBool::new(false));
    let requests: Arc<Mutex<Vec<JoinHandle<()>>>> = Arc::default();
    // 受け取りは普通のスレッドで。ホストの handle は Process の実行が終わるまで戻らないので、
    // 要求ごとにスレッドを作る (§4.2、Zenoh と同じ)
    let recv = {
        let stop = stop.clone();
        let requests = requests.clone();
        let replier = replier.clone();
        let participant = participant.clone();
        let name = name.clone();
        std::thread::Builder::new()
            .name("ros2_broker_recv".to_owned())
            .spawn(move || {
                let mut warned = false;
                while !stop.load(Ordering::SeqCst) {
                    if !warned {
                        warned = warn_if_another_server(&participant, &name, &reply_topic);
                    }
                    let taken = match replier.receive_requests(RECV_POLL) {
                        Ok(taken) => taken,
                        Err(e) => {
                            log::error!("juiz_ros2_broker: receiving requests failed. {e}");
                            std::thread::sleep(RECV_POLL);
                            continue;
                        }
                    };
                    for request in taken {
                        let replier = replier.clone();
                        let spawned = std::thread::Builder::new()
                            .name("ros2_broker_request".to_owned())
                            .spawn(move || serve_request(request, host, &replier));
                        match spawned {
                            Ok(t) => {
                                let mut r = requests.lock().unwrap_or_else(|e| e.into_inner());
                                r.retain(|t| !t.is_finished());
                                r.push(t);
                            }
                            Err(e) => log::error!("juiz_ros2_broker: can not start a thread for a request. {e}"),
                        }
                    }
                }
                log::debug!("juiz_ros2_broker: stopped receiving");
            })?
    };
    let actual = name.to_string();
    Ok((Server { _resolver: resolver, _type_description: type_description, _schema: schema, services, topics, stop, recv: Some(recv), requests, _replier: replier, participant, name }, actual))
}

/// 同じドメインに同じ instance のサーバーがいたら警告を 1 回出す (§4.2)。出したら true
fn warn_if_another_server(participant: &SharedParticipant, name: &BrokerName, reply_topic: &str) -> bool {
    // 応答のトピックに書くのは Replier だけ。ほかの participant の書き手は、ほかのサーバー
    if participant.participant().discovered_publications(Some(reply_topic)).is_empty() {
        return false;
    }
    log::warn!(
        "juiz_ros2_broker: another juiz ros2 broker named '{}' is on domain {}",
        name.instance,
        name.domain_id
    );
    true
}

/// 要求を 1 つホストに処理させ、応答を返す。処理用のスレッドで呼ぶ
fn serve_request(request: Request<Frame>, host: ServerHost, replier: &CrudReplier) {
    let len = request.data.data.len() as u64;
    let mut reader: &[u8] = &request.data.data;
    // DDS の要求からは相手の IP アドレスが取れないので、peer_addr は空 (§3)
    let r = host.handle("", &mut reader, Some(len), |frame| {
        let mut data = Vec::with_capacity(frame.len() as usize);
        frame.write_to(&mut data)?;
        replier
            .send_reply(&Frame { data }, &request.id)
            .map_err(|e| BrokerError::error(format!("sending the reply failed. {e}")))
    });
    if let Err(e) = r {
        log::error!("juiz_ros2_broker: {e}");
    }
}

impl ServerHandle for Server {
    const TOPICS: bool = true;
    // 画像の Topic の値を本体で受け取る (broker-plugin-abi.md §16.11、ros2-broker.md §7.10)
    const TOPIC_BODIES: bool = true;

    fn topic_imports(&self) -> Result<Vec<TopicDecl>, BrokerError> {
        Ok(self.topics.imports())
    }

    fn topic_publish(&self, topic: TopicInfo) -> Result<Option<Box<dyn TopicPublisher>>, BrokerError> {
        self.topics.publish(topic)
    }

    fn topic_subscribe(&self, topic: TopicInfo, sink: TopicSink) -> Result<Option<Box<dyn TopicSubscriber>>, BrokerError> {
        self.topics.subscribe(topic, sink)
    }

    // ROS 2 の service と Process (§17)
    const SERVICES: bool = true;

    fn service_imports(&self) -> Result<Vec<ServiceDecl>, BrokerError> {
        Ok(self.services.imports())
    }

    fn service_open(&self, service: ServiceDecl) -> Result<Option<Box<dyn ServiceClient>>, BrokerError> {
        self.services.open(service)
    }

    fn service_export(&self, process: ProcessInfo, handler: ServiceHandler) -> Result<Option<Box<dyn ServiceExport>>, BrokerError> {
        self.services.export(process, handler)
    }

    fn stop(mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.recv.take() {
            let _ = t.join();
        }
        // 処理中の要求が終わるまで待つ (broker-plugin-abi.md §5.3)
        let requests = std::mem::take(&mut *self.requests.lock().unwrap_or_else(|e| e.into_inner()));
        for t in requests {
            let _ = t.join();
        }
        log::debug!(
            "juiz_ros2_broker: stopped ros2://{} (domain {})",
            self.name,
            self.participant.domain_id()
        );
        // この後 Replier、participant の順に落ちる
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn names_of_servers() {
        assert_eq!(server_name(&json!({"name": "r1:2"})).unwrap().to_string(), "r1:2");
        assert!(server_name(&json!({})).unwrap().instance.starts_with("juiz_"));
        assert!(server_name(&json!({"name": ""})).unwrap().instance.starts_with("juiz_"));
        assert!(server_name(&json!({"name": "ros2"})).unwrap().instance.starts_with("juiz_"));
        assert_eq!(server_name(&json!({"name": "ros2:0"})).unwrap().instance, "ros2");
        assert!(server_name(&json!({"name": "127.0.0.1:8080"})).is_err());
        assert!(server_name(&json!({"name": 3})).is_err());
    }
}
