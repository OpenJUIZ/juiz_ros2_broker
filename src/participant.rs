//! ドメインごとに 1 つだけ作る DomainParticipant (ros2-broker.md §4.4)
//!
//! そのドメインのサーバー・クライアント (と Step 4 の Topic の層) で共有し、最後の使い手が落としたら消す。
//! participant は rustorb-dds-ros2 の [`RosParticipant`] で作る (USER_DATA に `enclave=/;`、`ros_discovery_info` の
//! 書き手を持つ)。ROS 2 のノードとして告知するのは Topic の層が作るノードだけで、juiz 同士の通り道はノードを作らない。
//!
//! 発見の範囲は ROS 2 と同じ環境変数で決める。`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (Jazzy 以降) か
//! `ROS_LOCALHOST_ONLY=1` (Humble) のとき、ループバックのインタフェースだけを使う。

use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock, Weak};

use juiz_sdk::broker_cabi::BrokerError;
use juiz_sdk::log;
use rustorb_dds::{DomainParticipant, ParticipantConfig};
use rustorb_dds_ros2::RosParticipant;

/// 共有の participant。落とすと、ほかに使い手がいなければ participant が消える
pub struct SharedParticipant {
    ros: RosParticipant,
    domain_id: u32,
}

impl SharedParticipant {
    pub fn participant(&self) -> &DomainParticipant {
        self.ros.participant()
    }

    pub fn ros(&self) -> &RosParticipant {
        &self.ros
    }

    pub fn domain_id(&self) -> u32 {
        self.domain_id
    }
}

impl Drop for SharedParticipant {
    fn drop(&mut self) {
        log::debug!("juiz_ros2_broker: closing the participant of domain {}", self.domain_id);
    }
}

fn registry() -> &'static Mutex<HashMap<u32, Weak<SharedParticipant>>> {
    static REGISTRY: OnceLock<Mutex<HashMap<u32, Weak<SharedParticipant>>>> = OnceLock::new();
    REGISTRY.get_or_init(Default::default)
}

/// 環境変数から、ループバックだけで発見するか
pub(crate) fn localhost_only_from(range: Option<&str>, localhost_only: Option<&str>) -> bool {
    match range.map(|r| r.trim().to_ascii_uppercase()) {
        Some(r) if r == "LOCALHOST" => true,
        // SUBNET・SYSTEM_DEFAULT などは既定のまま。Jazzy では ROS_LOCALHOST_ONLY より ROS_AUTOMATIC_DISCOVERY_RANGE が優先
        Some(r) if !r.is_empty() => false,
        _ => localhost_only.is_some_and(|v| v.trim() == "1"),
    }
}

fn localhost_only() -> bool {
    localhost_only_from(
        std::env::var("ROS_AUTOMATIC_DISCOVERY_RANGE").ok().as_deref(),
        std::env::var("ROS_LOCALHOST_ONLY").ok().as_deref(),
    )
}

/// ドメインの participant を得る。無ければ作る
pub fn get(domain_id: u32) -> Result<Arc<SharedParticipant>, BrokerError> {
    let mut reg = registry().lock().unwrap_or_else(|e| e.into_inner());
    if let Some(p) = reg.get(&domain_id).and_then(Weak::upgrade) {
        return Ok(p);
    }
    let local = localhost_only();
    let config = if local {
        ParticipantConfig::localhost(domain_id)
    } else {
        ParticipantConfig::new(domain_id)
    };
    let ros = RosParticipant::with_config(config).map_err(|e| {
        BrokerError::error(format!("can not create a DDS participant on domain {domain_id}. {e}"))
    })?;
    log::debug!(
        "juiz_ros2_broker: created the participant of domain {domain_id}{}",
        if local { " (localhost only)" } else { "" }
    );
    let p = Arc::new(SharedParticipant { ros, domain_id });
    reg.retain(|_, w| w.strong_count() > 0);
    reg.insert(domain_id, Arc::downgrade(&p));
    Ok(p)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn discovery_range() {
        assert!(!localhost_only_from(None, None));
        assert!(localhost_only_from(Some("LOCALHOST"), None));
        assert!(localhost_only_from(Some("localhost"), Some("0")));
        assert!(!localhost_only_from(Some("SUBNET"), Some("1")));
        assert!(localhost_only_from(None, Some("1")));
        assert!(localhost_only_from(Some(""), Some("1")));
        assert!(!localhost_only_from(None, Some("0")));
    }
}
