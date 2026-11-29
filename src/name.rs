//! ブローカーの名前 `<instance>:<domain_id>` (ros2-broker.md §3)

use std::fmt;

use juiz_sdk::broker_cabi::BrokerError;

/// DDS の既定のポートの割り当てで使えるドメインの上限 (§3)
pub const MAX_DOMAIN_ID: u32 = 232;
/// instance の長さの上限 (§3)
pub const MAX_INSTANCE_LEN: usize = 64;

/// ブローカーの名前。ID `ros2://<instance>:<domain_id>` の住所の部分
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BrokerName {
    pub instance: String,
    pub domain_id: u32,
}

impl fmt::Display for BrokerName {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}:{}", self.instance, self.domain_id)
    }
}

fn instance_char_ok(c: char) -> bool {
    c.is_ascii_alphanumeric() || c == '_' || c == '-'
}

impl BrokerName {
    /// `<instance>:<domain_id>` か `<instance>` (ドメイン 0) を読む
    pub fn parse(name: &str) -> Result<BrokerName, BrokerError> {
        let (instance, domain) = match name.rsplit_once(':') {
            Some((i, d)) => {
                let domain_id = d.parse::<u32>().ok().filter(|d| *d <= MAX_DOMAIN_ID).ok_or_else(|| {
                    BrokerError::error(format!(
                        "the domain id of ros2 broker name '{name}' must be an integer from 0 to {MAX_DOMAIN_ID}"
                    ))
                })?;
                (i, domain_id)
            }
            None => (name, 0),
        };
        if instance.is_empty() || instance.len() > MAX_INSTANCE_LEN || !instance.chars().all(instance_char_ok) {
            return Err(BrokerError::error(format!(
                "the instance of ros2 broker name '{name}' must be 1 to {MAX_INSTANCE_LEN} characters of \
                 letters, digits, '_' and '-' (<instance>:<domain_id>)"
            )));
        }
        Ok(BrokerName { instance: instance.to_owned(), domain_id: domain })
    }

    /// conf に name が無いときの名前 `juiz_<ホスト名>_<pid>:0` (§3)。ホスト名の使えない字は `_` に直す
    pub fn automatic() -> BrokerName {
        let host = gethostname::gethostname().to_string_lossy().into_owned();
        BrokerName::automatic_of(&host, std::process::id())
    }

    fn automatic_of(host: &str, pid: u32) -> BrokerName {
        let host: String = host.chars().map(|c| if instance_char_ok(c) { c } else { '_' }).collect();
        let mut instance = format!("juiz_{host}_{pid}");
        if instance.len() > MAX_INSTANCE_LEN {
            // pid を残して、ホスト名のほうを詰める (すべて ASCII なのでバイトで切ってよい)
            let tail = format!("_{pid}");
            instance = format!("{}{tail}", &instance[..MAX_INSTANCE_LEN - tail.len()]);
        }
        BrokerName { instance, domain_id: 0 }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_names() {
        let n = BrokerName::parse("robot1:3").unwrap();
        assert_eq!(n, BrokerName { instance: "robot1".into(), domain_id: 3 });
        assert_eq!(n.to_string(), "robot1:3");
        assert_eq!(BrokerName::parse("robot-1_a").unwrap().domain_id, 0);
        assert_eq!(BrokerName::parse("r:232").unwrap().domain_id, 232);
        for bad in ["", ":0", "r:233", "r:-1", "r:x", "127.0.0.1:5000", "a/b:0", "a:b:0"] {
            assert!(BrokerName::parse(bad).is_err(), "{bad}");
        }
        assert!(BrokerName::parse(&"a".repeat(64)).is_ok());
        assert!(BrokerName::parse(&"a".repeat(65)).is_err());
    }

    #[test]
    fn automatic_names() {
        let n = BrokerName::automatic_of("my.host-1", 42);
        assert_eq!(n.to_string(), "juiz_my_host-1_42:0");
        let n = BrokerName::automatic_of(&"h".repeat(100), 12345);
        assert_eq!(n.instance.len(), MAX_INSTANCE_LEN);
        assert!(n.instance.ends_with("_12345"));
        assert!(BrokerName::parse(&BrokerName::automatic().to_string()).is_ok());
    }
}
