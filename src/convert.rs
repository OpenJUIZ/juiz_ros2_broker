//! juiz の値 (datatype.md §4 の辞書の表し方) と ROS 2 のメッセージの値の行き来 (ros2-broker.md §7.3)
//!
//! - フィールドは名前で対応させる (対応表の付け替えの後)。juiz の値にあって ROS の型に無いフィールドは捨て、
//!   ROS の型にあって juiz の値に無いフィールドは ROS のゼロ値 (.msg の既定値) にする。
//! - 数の幅・固定長配列の長さ・長さ制限は rustorb-dds-ros2 (`MessageType::to_data`) が検査する。
//! - `bytes` は base64 の文字列、`T?` は `T[<=1]`、enum は記号の文字列。
//! - juiz の値がレコードでなく、ROS の型のフィールドが 1 つだけなら、そのフィールドに入れる
//!   (`string` の Topic → `std_msgs/msg/String` の `data`)。取り込むときも同じく 1 つのフィールドを開く。

use base64::Engine;
use juiz_types::DataType;
use rustorb_dds_ros2::library::{BaseType, FieldType};
use rustorb_dds_ros2::msg::{ArraySpec, Primitive};
use rustorb_dds_ros2::{MessageType, Value as RosValue};
use serde_json::{Map, Value};

use crate::type_map::TypeMap;

fn b64() -> base64::engine::GeneralPurpose {
    base64::engine::general_purpose::STANDARD
}

fn at(path: &str) -> &str {
    if path.is_empty() {
        "."
    } else {
        path
    }
}

fn join(path: &str, name: &str) -> String {
    if path.is_empty() {
        name.to_owned()
    } else {
        format!("{path}.{name}")
    }
}

fn is_octet(base: &BaseType) -> bool {
    matches!(base, BaseType::Primitive(Primitive::Byte | Primitive::Uint8 | Primitive::Char))
}

/// juiz の値 → ROS のメッセージの値
pub fn to_ros(v: &Value, m: &MessageType, maps: &TypeMap) -> Result<RosValue, String> {
    to_ros_struct(v, m, maps, "")
}

fn to_ros_struct(v: &Value, m: &MessageType, maps: &TypeMap, path: &str) -> Result<RosValue, String> {
    let ros_type = m.name().to_string();
    let Value::Object(obj) = v else {
        if let [f] = m.fields() {
            return Ok(RosValue::Struct(vec![(f.name.clone(), to_ros_field(v, &f.ty, maps, &join(path, &f.name))?)]));
        }
        return Err(format!("{}: {v} for the message {ros_type}", at(path)));
    };
    let mut out = Vec::new();
    for f in m.fields() {
        let key = maps.juiz_field(&ros_type, &f.name);
        let Some(value) = obj.get(key) else { continue };
        out.push((f.name.clone(), to_ros_field(value, &f.ty, maps, &join(path, key))?));
    }
    Ok(RosValue::Struct(out))
}

fn to_ros_field(v: &Value, ty: &FieldType, maps: &TypeMap, path: &str) -> Result<RosValue, String> {
    if ty.array == ArraySpec::None {
        return to_ros_element(v, &ty.base, maps, path);
    }
    match v {
        Value::String(s) if is_octet(&ty.base) => b64()
            .decode(s)
            .map(RosValue::Bytes)
            .map_err(|e| format!("{}: not base64 ({e})", at(path))),
        Value::Array(items) => items
            .iter()
            .enumerate()
            .map(|(i, x)| to_ros_element(x, &ty.base, maps, &format!("{path}[{i}]")))
            .collect::<Result<Vec<_>, _>>()
            .map(RosValue::List),
        // T? → T[<=1]
        Value::Null => Ok(RosValue::List(Vec::new())),
        other if matches!(ty.array, ArraySpec::Bounded(_)) => {
            Ok(RosValue::List(vec![to_ros_element(other, &ty.base, maps, path)?]))
        }
        other => Err(format!("{}: {other} for an array", at(path))),
    }
}

fn to_ros_element(v: &Value, base: &BaseType, maps: &TypeMap, path: &str) -> Result<RosValue, String> {
    let bad = |what: &str| format!("{}: {v} for {what}", at(path));
    match base {
        BaseType::Primitive(Primitive::Bool) => v.as_bool().map(RosValue::Bool).ok_or_else(|| bad("a bool")),
        BaseType::Primitive(Primitive::Float32 | Primitive::Float64) => {
            // "NaN"・"Infinity"・"-Infinity" も受け付ける (datatype.md §4)
            juiz_types::float_of_value(v).map(RosValue::Float).ok_or_else(|| bad("a float"))
        }
        BaseType::Primitive(p) => match v {
            Value::Number(n) if n.is_i64() => Ok(RosValue::Int(n.as_i64().unwrap())),
            Value::Number(n) if n.is_u64() => Ok(RosValue::UInt(n.as_u64().unwrap())),
            _ => Err(bad(&format!("a {}", p.name()))),
        },
        BaseType::String { .. } => v.as_str().map(|s| RosValue::String(s.to_owned())).ok_or_else(|| bad("a string")),
        BaseType::Message(m) => to_ros_struct(v, m, maps, path),
    }
}

/// ROS のメッセージの値 → juiz の値 (型 `t` で。この後 `juiz_types::read_value` で既定値を埋める)
pub fn from_ros(v: &RosValue, m: &MessageType, t: &DataType, maps: &TypeMap) -> Result<Value, String> {
    from_ros_struct(v, m, t, maps, "")
}

fn from_ros_struct(v: &RosValue, m: &MessageType, t: &DataType, maps: &TypeMap, path: &str) -> Result<Value, String> {
    let RosValue::Struct(given) = v else {
        return Err(format!("{}: not a message", at(path)));
    };
    let ros_type = m.name().to_string();
    let DataType::Record(r) = t else {
        // 1 つのフィールドのメッセージを juiz のレコードでない型に開く
        if let ([f], [(_, value)]) = (m.fields(), given.as_slice()) {
            return from_ros_field(value, &f.ty, t, maps, &join(path, &f.name));
        }
        return Err(format!("{}: the message {ros_type} for '{}'", at(path), t.display_name()));
    };
    let mut out = Map::new();
    for jf in r.fields.iter() {
        let name = maps.ros_field(&ros_type, &jf.name);
        let (Some(f), Some((_, value))) =
            (m.fields().iter().find(|f| f.name == name), given.iter().find(|(n, _)| n == name))
        else {
            continue;
        };
        out.insert(jf.name.clone(), from_ros_field(value, &f.ty, &jf.data_type, maps, &join(path, &jf.name))?);
    }
    Ok(Value::Object(out))
}

fn from_ros_field(v: &RosValue, ty: &FieldType, t: &DataType, maps: &TypeMap, path: &str) -> Result<Value, String> {
    if let DataType::Optional { inner, .. } = t {
        return match (ty.array.clone(), v) {
            (ArraySpec::None, _) => from_ros_element(v, &ty.base, inner, maps, path),
            (_, RosValue::List(l)) if l.is_empty() => Ok(Value::Null),
            (_, RosValue::Bytes(b)) if b.is_empty() => Ok(Value::Null),
            (_, RosValue::List(l)) if l.len() == 1 => from_ros_element(&l[0], &ty.base, inner, maps, path),
            (_, RosValue::Bytes(b)) if b.len() == 1 => Ok(Value::from(b[0])),
            _ => Err(format!("{}: more than one value for an optional value", at(path))),
        };
    }
    if ty.array == ArraySpec::None {
        return from_ros_element(v, &ty.base, t, maps, path);
    }
    match (t, v) {
        (DataType::Bytes, RosValue::Bytes(b)) => Ok(Value::String(b64().encode(b))),
        (DataType::Bytes, RosValue::List(l)) => {
            let bytes: Option<Vec<u8>> = l
                .iter()
                .map(|x| match x {
                    RosValue::UInt(u) => u8::try_from(*u).ok(),
                    RosValue::Int(i) => u8::try_from(*i).ok(),
                    _ => None,
                })
                .collect();
            bytes.map(|b| Value::String(b64().encode(b))).ok_or_else(|| format!("{}: not bytes", at(path)))
        }
        (DataType::Array(inner), RosValue::Bytes(b)) => {
            let _ = inner;
            Ok(Value::Array(b.iter().map(|x| Value::from(*x)).collect()))
        }
        (DataType::Array(inner), RosValue::List(l)) => l
            .iter()
            .enumerate()
            .map(|(i, x)| from_ros_element(x, &ty.base, inner, maps, &format!("{path}[{i}]")))
            .collect::<Result<Vec<_>, _>>()
            .map(Value::Array),
        (DataType::Any, _) => Ok(generic(v)),
        _ => Err(format!("{}: an array for '{}'", at(path), t.display_name())),
    }
}

fn from_ros_element(v: &RosValue, base: &BaseType, t: &DataType, maps: &TypeMap, path: &str) -> Result<Value, String> {
    if let BaseType::Message(m) = base {
        return from_ros_struct(v, m, t, maps, path);
    }
    match v {
        RosValue::Bool(b) => Ok(Value::Bool(*b)),
        RosValue::Int(i) => Ok(Value::from(*i)),
        RosValue::UInt(u) => match i64::try_from(*u) {
            Ok(i) => Ok(Value::from(i)),
            // uint64 の 2^63 以上は juiz の long に入らない (datatype.md §25.1)
            Err(_) => Err(format!("{}: {u} is out of the range of a long", at(path))),
        },
        // NaN・無限大は "NaN"・"Infinity"・"-Infinity" にする (datatype.md §4)
        RosValue::Float(f) => Ok(juiz_types::float_to_value(*f)),
        RosValue::String(s) => Ok(Value::String(s.clone())),
        other => Ok(generic(other)),
    }
}

/// 型の分からない値 (any など) の素直な形
fn generic(v: &RosValue) -> Value {
    match v {
        RosValue::Bool(b) => Value::Bool(*b),
        RosValue::Int(i) => Value::from(*i),
        RosValue::UInt(u) => Value::from(*u),
        RosValue::Float(f) => juiz_types::float_to_value(*f),
        RosValue::String(s) => Value::String(s.clone()),
        RosValue::Bytes(b) => Value::String(b64().encode(b)),
        RosValue::List(l) => Value::Array(l.iter().map(generic).collect()),
        RosValue::Struct(f) => Value::Object(f.iter().map(|(k, v)| (k.clone(), generic(v))).collect()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustorb_dds_ros2::TypeLibrary;
    use serde_json::json;
    use std::path::Path;

    fn library() -> TypeLibrary {
        let mut l = TypeLibrary::new();
        l.add_text("std_msgs/msg/String", "string data\n").unwrap();
        l.add_text(
            "demo_msgs/msg/All",
            "bool b\nint8 i8\nuint32 u32\nuint64 u64\nfloat32 f\nstring s\nstring<=3 short\nuint8[] blob\nint32[2] pair\n\
             float64[<=1] opt\nInner[] inners\nchar[] chars\n",
        )
        .unwrap();
        l.add_text("demo_msgs/msg/Inner", "int32 x\n").unwrap();
        l
    }

    #[test]
    fn wraps_a_value_in_the_one_field() {
        let l = library();
        let m = l.message("std_msgs/msg/String").unwrap();
        let maps = TypeMap::default();
        let v = to_ros(&json!("hello"), &m, &maps).unwrap();
        assert_eq!(v, RosValue::Struct(vec![("data".into(), RosValue::String("hello".into()))]));
        m.to_data(&v).unwrap();
        assert_eq!(from_ros(&v, &m, &DataType::String, &maps).unwrap(), json!("hello"));
    }

    #[test]
    fn values_both_ways() {
        let l = library();
        let m = l.message("demo_msgs/msg/All").unwrap();
        let maps = TypeMap::default();
        let j = json!({
            "b": true, "i8": -3, "u32": 7, "u64": 9, "f": 1.5, "s": "x", "short": "abc",
            "blob": b64().encode([1u8, 2, 3]), "pair": [1, 2], "opt": 2.5,
            "inners": [{"x": 1}, {"x": 2}], "chars": [65, 66], "extra": "dropped"
        });
        let v = to_ros(&j, &m, &maps).unwrap();
        let d = m.to_data(&v).unwrap();
        let back = m.from_data(&d).unwrap();
        let t = juiz_types::DataType::Record(
            juiz_types::RecordType::new("ros2.demo_msgs.msg", "All")
                .field(juiz_types::RecordField::new("b", DataType::Boolean))
                .field(juiz_types::RecordField::new("i8", DataType::Int))
                .field(juiz_types::RecordField::new("u32", DataType::Long))
                .field(juiz_types::RecordField::new("u64", DataType::Long))
                .field(juiz_types::RecordField::new("f", DataType::Float))
                .field(juiz_types::RecordField::new("s", DataType::String))
                .field(juiz_types::RecordField::new("short", DataType::String))
                .field(juiz_types::RecordField::new("blob", DataType::Bytes))
                .field(juiz_types::RecordField::new("pair", DataType::array(DataType::Int)))
                .field(juiz_types::RecordField::new("opt", DataType::optional(DataType::Double)))
                .field(juiz_types::RecordField::new(
                    "inners",
                    DataType::array(DataType::Record(
                        juiz_types::RecordType::new("ros2.demo_msgs.msg", "Inner")
                            .field(juiz_types::RecordField::new("x", DataType::Int)),
                    )),
                ))
                .field(juiz_types::RecordField::new("chars", DataType::array(DataType::Int))),
        );
        let mut expected = j.clone();
        expected.as_object_mut().unwrap().remove("extra");
        assert_eq!(from_ros(&back, &m, &t, &maps).unwrap(), expected);
        // null → 空の列 → null
        let v = to_ros(&json!({"opt": null}), &m, &maps).unwrap();
        let back = m.from_data(&m.to_data(&v).unwrap()).unwrap();
        assert_eq!(from_ros(&back, &m, &t, &maps).unwrap()["opt"], Value::Null);
    }

    #[test]
    fn values_that_do_not_fit() {
        let l = library();
        let m = l.message("demo_msgs/msg/All").unwrap();
        let maps = TypeMap::default();
        // 幅・長さは to_data が断る
        for j in [json!({"i8": 300}), json!({"short": "abcd"}), json!({"pair": [1]}), json!({"u32": -1})] {
            let v = to_ros(&j, &m, &maps).unwrap();
            assert!(m.to_data(&v).is_err(), "{j}");
        }
        assert!(to_ros(&json!({"b": 1}), &m, &maps).is_err());
        assert!(to_ros(&json!({"blob": "!!"}), &m, &maps).is_err());
        assert!(to_ros(&json!(3), &m, &maps).is_err());
        // NaN・無限大は文字列で往復する。2^63 以上は juiz の値にならない
        let t = DataType::Record(
            juiz_types::RecordType::new("a", "B")
                .field(juiz_types::RecordField::new("f", DataType::Float))
                .field(juiz_types::RecordField::new("u64", DataType::Long)),
        );
        let nan = RosValue::Struct(vec![("f".into(), RosValue::Float(f64::NAN))]);
        assert_eq!(from_ros(&nan, &m, &t, &maps).unwrap(), json!({"f": "NaN"}));
        for (f, s) in [(f64::INFINITY, "Infinity"), (f64::NEG_INFINITY, "-Infinity")] {
            let inf = RosValue::Struct(vec![("f".into(), RosValue::Float(f))]);
            assert_eq!(from_ros(&inf, &m, &t, &maps).unwrap(), json!({"f": s}));
        }
        let v = to_ros(&json!({"f": "-Infinity"}), &m, &maps).unwrap();
        assert!(matches!(&v, RosValue::Struct(f) if f.iter().any(|(k, x)| k == "f" && matches!(x, RosValue::Float(x) if *x == f64::NEG_INFINITY))));
        assert!(to_ros(&json!({"f": "inf"}), &m, &maps).is_err());
        let big = RosValue::Struct(vec![("u64".into(), RosValue::UInt(u64::MAX))]);
        assert!(from_ros(&big, &m, &t, &maps).unwrap_err().contains("range"));
    }

    #[test]
    fn renamed_fields() {
        let mut l = TypeLibrary::new();
        l.add_text("geometry_msgs/msg/Pose2D", "float64 x\nfloat64 y\nfloat64 theta\n").unwrap();
        let m = l.message("geometry_msgs/msg/Pose2D").unwrap();
        let mut maps = TypeMap::default();
        maps.add_text(
            "format: 1\ntypes:\n  - juiz: r.Pose\n    ros: geometry_msgs/msg/Pose2D\n    fields:\n      yaw: theta\n",
            Path::new("m.yaml"),
        )
        .unwrap();
        let v = to_ros(&json!({"x": 1.0, "yaw": 0.5}), &m, &maps).unwrap();
        assert_eq!(v.get("theta"), Some(&RosValue::Float(0.5)));
        let t = DataType::Record(
            juiz_types::RecordType::new("r", "Pose")
                .field(juiz_types::RecordField::new("x", DataType::Double))
                .field(juiz_types::RecordField::new("yaw", DataType::Double)),
        );
        let full = m.from_data(&m.to_data(&v).unwrap()).unwrap();
        assert_eq!(from_ros(&full, &m, &t, &maps).unwrap(), json!({"x": 1.0, "yaw": 0.5}));
    }
}
