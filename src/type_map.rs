//! 対応表 (ros2-broker.md §7.4)。juiz の型と ROS の型の対応と、フィールド名の付け替え
//!
//! conf の `ros2.type_maps` に並べた YAML を順に読み、後のものが前のものを上書きする。既定の表 (datatype.md §25.2 の
//! juiz_std の置き換え) は juiz_idl の `STD_MAP` にあり、いちばん先に当たる (`std_map: false` でやめられる)。

use std::collections::{HashMap, HashSet};
use std::path::Path;

use juiz_sdk::broker_cabi::BrokerError;
use juiz_sdk::log;
use serde_json::Value;
use yaml_rust2::{Yaml, YamlLoader};

/// 対応表を全部読んだもの
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TypeMap {
    /// juiz の型の完全名 → ROS の型 (`pkg/msg/Name`)
    pub juiz_to_ros: HashMap<String, String>,
    /// juiz の型の完全名 → 書いてあれば指紋 (`sha256:…`)
    pub fingerprints: HashMap<String, String>,
    /// ROS の型 → juiz の型の完全名
    pub ros_to_juiz: HashMap<String, String>,
    /// ROS の型 → (juiz のフィールド名, ROS のフィールド名) の並び
    pub fields: HashMap<String, Vec<(String, String)>>,
    /// juiz_std に置き換えない ROS の型
    pub no_std_map: HashSet<String>,
}

fn err(path: &Path, message: impl std::fmt::Display) -> BrokerError {
    BrokerError::error(format!("ros2: the type map {}: {message}", path.display()))
}

/// YAML を JSON の値にする (対応表を読むためだけ。数・真偽・文字列・列・辞書)
pub fn yaml_to_json(y: &Yaml) -> Value {
    match y {
        Yaml::Real(s) => s.parse::<f64>().map(Value::from).unwrap_or(Value::String(s.clone())),
        Yaml::Integer(i) => Value::from(*i),
        Yaml::String(s) => Value::String(s.clone()),
        Yaml::Boolean(b) => Value::Bool(*b),
        Yaml::Array(a) => Value::Array(a.iter().map(yaml_to_json).collect()),
        Yaml::Hash(h) => Value::Object(
            h.iter()
                .map(|(k, v)| {
                    let k = match k {
                        Yaml::String(s) => s.clone(),
                        other => yaml_to_json(other).to_string(),
                    };
                    (k, yaml_to_json(v))
                })
                .collect(),
        ),
        _ => Value::Null,
    }
}

impl TypeMap {
    /// ファイルを順に読む
    pub fn load(paths: &[impl AsRef<Path>]) -> Result<TypeMap, BrokerError> {
        let mut map = TypeMap::default();
        for p in paths {
            let p = p.as_ref();
            let text = std::fs::read_to_string(p).map_err(|e| err(p, e))?;
            map.add_text(&text, p)?;
        }
        Ok(map)
    }

    /// YAML の文を 1 つ読んで足す (`path` はエラーの文に使う)
    pub fn add_text(&mut self, text: &str, path: &Path) -> Result<(), BrokerError> {
        let docs = YamlLoader::load_from_str(text).map_err(|e| err(path, e))?;
        let doc = docs.first().map(yaml_to_json).unwrap_or(Value::Null);
        let Value::Object(obj) = &doc else {
            return Err(err(path, "the file must be a map with format: 1 and types: [...]"));
        };
        match obj.get("format") {
            Some(f) if f.as_u64() == Some(1) => {}
            Some(f) => return Err(err(path, format!("format {f} is not supported (only 1)"))),
            None => return Err(err(path, "format: 1 is missing")),
        }
        for k in obj.keys() {
            if k != "format" && k != "types" {
                log::warn!("juiz_ros2_broker: unknown key '{k}' in the type map {} is ignored", path.display());
            }
        }
        let types = match obj.get("types") {
            None | Some(Value::Null) => return Ok(()),
            Some(Value::Array(a)) => a,
            Some(v) => return Err(err(path, format!("types must be a list ({v})"))),
        };
        for (i, t) in types.iter().enumerate() {
            self.add_entry(t, path, i)?;
        }
        Ok(())
    }

    fn add_entry(&mut self, t: &Value, path: &Path, i: usize) -> Result<(), BrokerError> {
        let at = format!("types[{i}]");
        let Value::Object(obj) = t else {
            return Err(err(path, format!("{at} must be a map ({t})")));
        };
        for k in obj.keys() {
            if !["juiz", "ros", "fields", "std_map"].contains(&k.as_str()) {
                log::warn!(
                    "juiz_ros2_broker: unknown key '{k}' in {at} of the type map {} is ignored",
                    path.display()
                );
            }
        }
        let s = |k: &str| -> Result<Option<String>, BrokerError> {
            match obj.get(k) {
                None | Some(Value::Null) => Ok(None),
                Some(Value::String(s)) if !s.is_empty() => Ok(Some(s.clone())),
                Some(v) => Err(err(path, format!("{at}.{k} must be a string ({v})"))),
            }
        };
        let ros = s("ros")?;
        let juiz = s("juiz")?;
        if let Some(r) = &ros {
            rustorb_dds_ros2::names::TypeName::parse(r).map_err(|e| err(path, format!("{at}.ros '{r}': {e}")))?;
        }
        if let Some(Value::Bool(false)) = obj.get("std_map") {
            let Some(r) = &ros else {
                return Err(err(path, format!("{at}: std_map: false needs ros")));
            };
            self.no_std_map.insert(full_ros_type(r));
        }
        let (Some(juiz), Some(ros)) = (juiz, ros) else {
            if obj.contains_key("juiz") || obj.contains_key("fields") {
                return Err(err(path, format!("{at} needs both juiz and ros")));
            }
            return Ok(());
        };
        let ros = full_ros_type(&ros);
        let (juiz, fingerprint) = match juiz.split_once('@') {
            Some((n, f)) => (n.to_owned(), Some(f.to_owned())),
            None => (juiz, None),
        };
        if let Some(old) = self.juiz_to_ros.get(&juiz) {
            if old != &ros {
                log::warn!("juiz_ros2_broker: the type map {}: '{juiz}' is mapped to '{old}' and '{ros}'; '{ros}' is used", path.display());
            }
        }
        if let Some(old) = self.ros_to_juiz.get(&ros) {
            if old != &juiz {
                log::warn!("juiz_ros2_broker: the type map {}: '{ros}' is mapped to '{old}' and '{juiz}'; '{juiz}' is used", path.display());
                self.juiz_to_ros.remove(old);
            }
        }
        let fields = match obj.get("fields") {
            None | Some(Value::Null) => Vec::new(),
            Some(Value::Object(f)) => f
                .iter()
                .map(|(j, r)| match r {
                    Value::String(r) => Ok((j.clone(), r.clone())),
                    v => Err(err(path, format!("{at}.fields.{j} must be a field name ({v})"))),
                })
                .collect::<Result<_, _>>()?,
            Some(v) => return Err(err(path, format!("{at}.fields must be a map ({v})"))),
        };
        self.juiz_to_ros.insert(juiz.clone(), ros.clone());
        match fingerprint {
            Some(f) => self.fingerprints.insert(juiz.clone(), f),
            None => self.fingerprints.remove(&juiz),
        };
        self.ros_to_juiz.insert(ros.clone(), juiz);
        self.fields.insert(ros, fields);
        Ok(())
    }

    /// ROS の型のフィールドの付け替え (juiz の名前 → ROS の名前)
    pub fn ros_field<'a>(&'a self, ros_type: &str, juiz_field: &'a str) -> &'a str {
        self.fields
            .get(ros_type)
            .and_then(|f| f.iter().find(|(j, _)| j == juiz_field))
            .map(|(_, r)| r.as_str())
            .unwrap_or(juiz_field)
    }

    /// ROS の型のフィールドの付け替え (ROS の名前 → juiz の名前)
    pub fn juiz_field<'a>(&'a self, ros_type: &str, ros_field: &'a str) -> &'a str {
        self.fields
            .get(ros_type)
            .and_then(|f| f.iter().find(|(_, r)| r == ros_field))
            .map(|(j, _)| j.as_str())
            .unwrap_or(ros_field)
    }
}

/// `pkg/Name` を `pkg/msg/Name` にする
pub fn full_ros_type(t: &str) -> String {
    let parts: Vec<&str> = t.split('/').collect();
    match parts.as_slice() {
        [p, n] => format!("{p}/msg/{n}"),
        _ => t.to_owned(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const EXAMPLE: &str = r#"
format: 1
types:
  - juiz: robot.geometry.Pose2D
    ros: geometry_msgs/msg/Pose2D
    fields:
      theta: yaw
  - juiz: juiz_std.geometry.Point3D@sha256:abc
    ros: geometry_msgs/Point
  - ros: geometry_msgs/msg/Twist
    std_map: false
  - juiz: acme.robot.Status
    ros: acme_msgs/msg/RobotStatus
"#;

    #[test]
    fn reads_the_example() {
        let mut m = TypeMap::default();
        m.add_text(EXAMPLE, Path::new("x.yaml")).unwrap();
        assert_eq!(m.juiz_to_ros["robot.geometry.Pose2D"], "geometry_msgs/msg/Pose2D");
        assert_eq!(m.juiz_to_ros["juiz_std.geometry.Point3D"], "geometry_msgs/msg/Point");
        assert_eq!(m.fingerprints["juiz_std.geometry.Point3D"], "sha256:abc");
        assert_eq!(m.ros_to_juiz["acme_msgs/msg/RobotStatus"], "acme.robot.Status");
        assert!(m.no_std_map.contains("geometry_msgs/msg/Twist"));
        assert_eq!(m.ros_field("geometry_msgs/msg/Pose2D", "theta"), "yaw");
        assert_eq!(m.ros_field("geometry_msgs/msg/Pose2D", "x"), "x");
        assert_eq!(m.juiz_field("geometry_msgs/msg/Pose2D", "yaw"), "theta");
    }

    #[test]
    fn later_entries_win() {
        let mut m = TypeMap::default();
        m.add_text(EXAMPLE, Path::new("a.yaml")).unwrap();
        m.add_text(
            "format: 1\ntypes:\n  - juiz: other.Pose2D\n    ros: geometry_msgs/msg/Pose2D\n",
            Path::new("b.yaml"),
        )
        .unwrap();
        assert_eq!(m.ros_to_juiz["geometry_msgs/msg/Pose2D"], "other.Pose2D");
        assert!(!m.juiz_to_ros.contains_key("robot.geometry.Pose2D"));
        assert!(m.fields["geometry_msgs/msg/Pose2D"].is_empty());
    }

    #[test]
    fn errors() {
        let e = |t: &str| TypeMap::default().add_text(t, Path::new("x.yaml")).unwrap_err().to_string();
        assert!(e("types: []").contains("format: 1"));
        assert!(e("format: 2").contains("format 2"));
        assert!(e("format: 1\ntypes:\n  - juiz: a.B\n").contains("both"));
        assert!(e("format: 1\ntypes:\n  - juiz: a.B\n    ros: bad\n").contains("ros 'bad'"));
        assert!(e("format: 1\ntypes:\n  - std_map: false\n").contains("needs ros"));
        assert!(e("format: [").contains("x.yaml"));
        assert!(TypeMap::load(&["/nonexistent/x.yaml"]).is_err());
    }
}
