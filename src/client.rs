//! ROS 2 ブローカーのクライアント (ros2-broker.md §4.3、broker-plugin-abi.md §5.4)
//!
//! ホストの書く要求のフレームを DDS-RPC の要求で送り、最初の応答のフレームを読み口にしてホストに渡す。
//! id の照合・エラー応答の扱い・max_frame_bytes を超える要求を送らないことは、ホストがする。

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use juiz_sdk::broker_cabi::{BrokerError, ClientHandle, FrameReceiver, FrameSource};
use juiz_sdk::log;
use rustorb_dds::rpc::{Requester, RpcConfig};
use serde_json::Value;

use crate::frame::Frame;
use crate::name::BrokerName;
use crate::participant::{self, SharedParticipant};
use crate::{crud_topics, millis, DEFAULT_CONNECT_TIMEOUT, DEFAULT_TIMEOUT};

/// ROS 2 ブローカーのクライアント。同じ値で同時にいくつ request を呼んでもよい
/// (要求の SampleIdentity で応答を見分ける)。フィールドは書いた順に落ちるので、Requester を participant より先に置く
pub struct Client {
    requester: Requester<Frame, Frame>,
    _participant: Arc<SharedParticipant>,
    name: BrokerName,
    timeout: Duration,
    connect_timeout: Duration,
    /// 2 つ目の応答の警告を出したか (§4.3)
    warned_duplicate: AtomicBool,
}

impl Client {
    pub(crate) fn connect(manifest: &Value) -> Result<Self, BrokerError> {
        log::trace!("juiz_ros2_broker: connect('{manifest}')");
        let name = manifest
            .get("name")
            .and_then(|v| v.as_str())
            .ok_or_else(|| BrokerError::error("the manifest has no 'name' (<instance>:<domain_id>)"))?;
        let name = BrokerName::parse(name)?;
        let timeout = millis(manifest, "timeout_ms", DEFAULT_TIMEOUT)?;
        let connect_timeout = millis(manifest, "connect_timeout_ms", DEFAULT_CONNECT_TIMEOUT)?;
        let participant = participant::get(name.domain_id)?;
        let (request_topic, reply_topic) = crud_topics(&name.instance);
        let requester = {
            let dp = participant.participant();
            let request = dp
                .create_topic::<Frame>(&request_topic)
                .map_err(|e| BrokerError::error(format!("can not create the topic '{request_topic}'. {e}")))?;
            let reply = dp
                .create_topic::<Frame>(&reply_topic)
                .map_err(|e| BrokerError::error(format!("can not create the topic '{reply_topic}'. {e}")))?;
            let config = RpcConfig::with_topics(&request_topic, &reply_topic);
            Requester::with_topics(dp, &request, &reply, &config)
                .map_err(|e| BrokerError::error(format!("can not create the requester of ros2://{name}. {e}")))?
        };
        // 相手の発見は待たない。最初の request で待つ (§4.3)
        Ok(Client {
            requester,
            _participant: participant,
            name,
            timeout,
            connect_timeout,
            warned_duplicate: AtomicBool::new(false),
        })
    }

    fn unavailable(&self) -> BrokerError {
        BrokerError::unavailable(format!(
            "ros2://{}: no juiz ros2 broker '{}' on domain {}",
            self.name, self.name.instance, self.name.domain_id
        ))
    }
}

impl ClientHandle for Client {
    fn request(&self, request: FrameSource<'_>, response: FrameReceiver<'_>) -> Result<(), BrokerError> {
        // 相手が見えていなければ connect_timeout_ms まで待つ。最初の要求のほか、相手が落ちて
        // 起動し直したときも、見えるまで待ってから送る (VOLATILE なので、見える前に書いた要求は届かない)
        if !self.requester.is_service_matched() && !self.requester.wait_for_service(self.connect_timeout) {
            return Err(self.unavailable());
        }
        let mut data = Vec::with_capacity(request.len() as usize);
        request.write_to(&mut data)?;
        let id = self
            .requester
            .send_request(&Frame { data })
            .map_err(|e| BrokerError::unavailable(format!("ros2://{}: sending a request failed. {e}", self.name)))?;
        let reply = match self.requester.receive_reply(&id, self.timeout) {
            Ok(reply) => reply,
            Err(rustorb_dds::Error::Timeout) => {
                return Err(BrokerError::timeout(format!(
                    "no response within {} ms",
                    self.timeout.as_millis()
                )))
            }
            Err(e) => {
                return Err(BrokerError::unavailable(format!(
                    "ros2://{}: receiving the reply failed. {e}",
                    self.name
                )))
            }
        };
        // 同じ要求へのほかの応答 (同じ instance のサーバーが 2 つある) は捨てる。来ていれば警告を 1 回 (§4.2)
        if let Ok(more) = self.requester.take_replies(&id) {
            if !more.is_empty() && !self.warned_duplicate.swap(true, Ordering::SeqCst) {
                log::warn!(
                    "juiz_ros2_broker: another juiz ros2 broker named '{}' is on domain {}",
                    self.name.instance,
                    self.name.domain_id
                );
            }
        }
        let len = reply.data.len() as u64;
        response.receive(&mut reply.data.as_slice(), Some(len))
    }
}
