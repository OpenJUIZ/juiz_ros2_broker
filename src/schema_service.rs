//! 型の名前から schema を引く ROS 2 のサービス `/juiz/get_schema` (型 `juiz_msgs/srv/GetSchema`、ros2-broker.md §8.3)
//!
//! Topic の層が出す・取り込む Topic の名前付き型だけに答える。知らない型の要求には答えない (同じドメインの juiz が
//! みな同じ名前の server になるので、知っている juiz だけが答える)。
//!
//! 要求・応答の DDS の型 (`juiz_msgs::srv::dds_::GetSchema_Request_`・`_Response_`) は、rustorb-idl の生成するコードと
//! 同じ形を手で書く (文字列だけの 2 つの構造体。frame.rs と同じ考え)。型ハッシュ (USER_DATA の `typehash=…;`) は、
//! 同梱した GetSchema.srv から rustorb-dds-ros2 で計算する。

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::JoinHandle;
use std::time::Duration;

use juiz_sdk::broker_cabi::BrokerError;
use juiz_sdk::log;
use juiz_types::{DataType, TypeSchema};
use rustorb_dds::rpc::{Replier, RpcConfig};
use rustorb_dds::History;
use rustorb_dds_ros2::names::service_to_dds;
use rustorb_dds_ros2::UserData;
use rustorb_typesupport::{aggregate, Decoder, Encoder, Extensibility, Str, TopicType, TypeSupport};

use crate::participant::SharedParticipant;
use crate::std_msgs;
use crate::topics::TopicLayer;

/// サービスの名前 (ros_namespace によらない)
pub const SERVICE_NAME: &str = "/juiz/get_schema";

/// 受け取りのスレッドが止める知らせを確かめる間隔
const RECV_POLL: Duration = Duration::from_millis(200);

/// ROS 2 のサービスの QoS (services プロファイル) の深さ
const DEPTH: usize = 10;

macro_rules! string_struct {
    ($name:ident, $type_name:literal, $($field:ident),+) => {
        #[derive(Debug, Clone, PartialEq, Eq, Default)]
        pub struct $name {
            $(pub $field: String,)+
        }

        impl TypeSupport for $name {
            type Rust = $name;

            fn write(v: &$name, enc: &mut Encoder) -> rustorb_typesupport::Result<()> {
                let s = aggregate::begin(enc, Extensibility::Appendable);
                $(<Str as TypeSupport>::write(&v.$field, enc)?;)+
                aggregate::end(enc, s)
            }

            fn read(dec: &mut Decoder<'_>) -> rustorb_typesupport::Result<$name> {
                let s = aggregate::begin_read(dec, Extensibility::Appendable)?;
                let v = $name {
                    $($field: if aggregate::has_more(dec, &s) {
                        <Str as TypeSupport>::read(dec)?
                    } else {
                        String::new()
                    },)+
                };
                aggregate::end_read(dec, s)?;
                Ok(v)
            }

            fn max_key_end(_offset: usize) -> Option<usize> {
                None
            }
        }

        impl TopicType for $name {
            const TYPE_NAME: &'static str = $type_name;
            const EXTENSIBILITY: Extensibility = Extensibility::Appendable;
            const KEYED: bool = false;
        }
    };
}

string_struct!(GetSchemaRequest, "juiz_msgs::srv::dds_::GetSchema_Request_", type_name, fingerprint);
string_struct!(GetSchemaResponse, "juiz_msgs::srv::dds_::GetSchema_Response_", identifier, schema, jidl);

/// 型の応答を作る
pub fn answer(t: &DataType) -> Result<GetSchemaResponse, String> {
    let full = t.full_name().ok_or_else(|| "the type has no name".to_owned())?;
    let schema = TypeSchema::from_data_type(t).map_err(|e| e.to_string())?;
    Ok(GetSchemaResponse {
        identifier: format!("{full}@{}", t.fingerprint()),
        schema: serde_json::to_string(&schema).map_err(|e| e.to_string())?,
        jidl: juiz_idl::to_jidl(t),
    })
}

/// 動いているサービス。落とすと受け取りのスレッドを止めて待つ
pub struct SchemaService {
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Drop for SchemaService {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// サービスを始める。`topics` は Topic の層 (覚えている型を引く)
pub fn start(participant: &Arc<SharedParticipant>, topics: Arc<TopicLayer>) -> Result<SchemaService, BrokerError> {
    let service = topics
        .library()
        .service(std_msgs::GET_SCHEMA)
        .map_err(|e| BrokerError::error(format!("ros2: the type {} can not be made. {e}", std_msgs::GET_SCHEMA)))?;
    let (request_topic, reply_topic) =
        service_to_dds(SERVICE_NAME).map_err(|e| BrokerError::error(format!("ros2: {e}")))?;
    let mut config = RpcConfig::with_topics(&request_topic, &reply_topic);
    config.writer_qos.history = History::KeepLast(DEPTH);
    config.reader_qos.history = History::KeepLast(DEPTH);
    let hash = |m: &rustorb_dds_ros2::MessageType| {
        let mut u = UserData::new();
        u.set_type_hash(&m.type_hash());
        u.to_bytes()
    };
    config.writer_qos.user_data = hash(service.response());
    config.reader_qos.user_data = hash(service.request());
    let replier = Replier::<GetSchemaRequest, GetSchemaResponse>::with_config(participant.participant(), &config)
        .map_err(|e| BrokerError::error(format!("ros2: can not serve {SERVICE_NAME}. {e}")))?;
    log::info!("juiz_ros2_broker: serving the ROS 2 service {SERVICE_NAME} ({})", std_msgs::GET_SCHEMA);
    let stop = Arc::new(AtomicBool::new(false));
    let thread = {
        let stop = stop.clone();
        let participant = participant.clone();
        std::thread::Builder::new().name("ros2_broker_schema".to_owned()).spawn(move || {
            // participant は Replier より後に落とす
            let _participant = participant;
            while !stop.load(Ordering::SeqCst) {
                let requests = match replier.receive_requests(RECV_POLL) {
                    Ok(r) => r,
                    Err(e) => {
                        log::error!("juiz_ros2_broker: receiving {SERVICE_NAME} requests failed. {e}");
                        std::thread::sleep(RECV_POLL);
                        continue;
                    }
                };
                for r in requests {
                    let Some(t) = topics.find_type(&r.data.type_name, &r.data.fingerprint) else {
                        log::debug!(
                            "juiz_ros2_broker: {SERVICE_NAME}: '{}' is not known here; no answer",
                            r.data.type_name
                        );
                        continue;
                    };
                    match answer(&t) {
                        Ok(reply) => {
                            if let Err(e) = replier.send_reply(&reply, &r.id) {
                                log::warn!("juiz_ros2_broker: {SERVICE_NAME}: sending the reply failed. {e}");
                            }
                        }
                        Err(e) => log::warn!("juiz_ros2_broker: {SERVICE_NAME}: '{}': {e}", r.data.type_name),
                    }
                }
            }
            log::debug!("juiz_ros2_broker: stopped {SERVICE_NAME}");
        })?
    };
    Ok(SchemaService { stop, thread: Some(thread) })
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustorb_typesupport::{ByteOrder, Encoding};

    #[test]
    fn round_trip() {
        let r = GetSchemaRequest { type_name: "acme.robot.Status".into(), fingerprint: String::new() };
        let p = r.to_payload(Encoding::Xcdr1, ByteOrder::Little).unwrap();
        assert_eq!(GetSchemaRequest::from_payload(&p).unwrap(), r);
        let a = GetSchemaResponse { identifier: "a@sha256:00".into(), schema: "{}".into(), jidl: "x".into() };
        let p = a.to_payload(Encoding::Xcdr2, ByteOrder::Big).unwrap();
        assert_eq!(GetSchemaResponse::from_payload(&p).unwrap(), a);
    }

    /// 手で書いた DDS の型の名前とフィールドは、GetSchema.srv から作った型と同じ
    #[test]
    fn types_match_the_srv() {
        let mut l = rustorb_dds_ros2::TypeLibrary::new();
        for (n, t) in std_msgs::JUIZ_SRVS {
            l.add_text(n, t).unwrap();
        }
        let s = l.service(std_msgs::GET_SCHEMA).unwrap();
        let names = |m: &rustorb_dds_ros2::MessageType| m.fields().iter().map(|f| f.name.clone()).collect::<Vec<_>>();
        assert_eq!(names(s.request()), vec!["type_name", "fingerprint"]);
        assert_eq!(names(s.response()), vec!["identifier", "schema", "jidl"]);
        assert_eq!(
            rustorb_dds_ros2::names::TypeName::parse(std_msgs::GET_SCHEMA).unwrap().with_suffix("_Request").dds_name(),
            GetSchemaRequest::TYPE_NAME
        );
    }
}
