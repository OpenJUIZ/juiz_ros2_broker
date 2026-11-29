//! 画像の Topic と sensor_msgs/msg/Image (ros2-broker.md §7.10、#672)
//!
//! juiz の `image` の Topic の値は、ホストから本体 (画素の生バイトと、その説明 large-data.md §3.4) で来る
//! (broker-plugin-abi.md §16.11)。ここではそれを sensor_msgs/msg/Image の値にし、逆に sensor_msgs/msg/Image の値を
//! 本体にする。画素は 1 つずつ変換せず、バイト列のまま運ぶ (BGR の並べ替えとビッグエンディアンの値だけは並べ直す)。

use std::borrow::Cow;
use std::time::{SystemTime, UNIX_EPOCH};

use juiz_sdk::frame::BodyDesc;
use rustorb_dds_ros2::Value as RosValue;

/// 画像の Topic の ROS の型
pub const IMAGE: &str = "sensor_msgs/msg/Image";

/// juiz の画素の形式 (large-data.md §3.4) → ROS の encoding と 1 画素のバイト数
pub fn ros_encoding(format: &str) -> Option<(&'static str, usize)> {
    Some(match format {
        "l8" => ("mono8", 1),
        "la8" => ("8UC2", 2),
        "rgb8" => ("rgb8", 3),
        "rgba8" => ("rgba8", 4),
        "l16" => ("mono16", 2),
        "la16" => ("16UC2", 4),
        "rgb16" => ("rgb16", 6),
        "rgba16" => ("rgba16", 8),
        "rgb32f" => ("32FC3", 12),
        "rgba32f" => ("32FC4", 16),
        _ => return None,
    })
}

/// ROS の encoding を juiz の形式に読むときの形
struct FromRos {
    format: &'static str,
    channels: usize,
    /// 1 チャンネルのバイト数
    channel_bytes: usize,
    /// 1 番目と 3 番目のチャンネルを入れ替える (BGR → RGB)
    swap_rb: bool,
}

/// ROS の encoding → juiz の形式。juiz に無い形式 (32FC1、bayer、yuv422 など) は None
fn juiz_format(encoding: &str) -> Option<FromRos> {
    let f = |format, channels, channel_bytes, swap_rb| FromRos { format, channels, channel_bytes, swap_rb };
    Some(match encoding {
        "mono8" | "8UC1" => f("l8", 1, 1, false),
        "8UC2" => f("la8", 2, 1, false),
        "rgb8" | "8UC3" => f("rgb8", 3, 1, false),
        "bgr8" => f("rgb8", 3, 1, true),
        "rgba8" | "8UC4" => f("rgba8", 4, 1, false),
        "bgra8" => f("rgba8", 4, 1, true),
        "mono16" | "16UC1" => f("l16", 1, 2, false),
        "16UC2" => f("la16", 2, 2, false),
        "rgb16" | "16UC3" => f("rgb16", 3, 2, false),
        "bgr16" => f("rgb16", 3, 2, true),
        "rgba16" | "16UC4" => f("rgba16", 4, 2, false),
        "bgra16" => f("rgba16", 4, 2, true),
        "32FC3" => f("rgb32f", 3, 4, false),
        "32FC4" => f("rgba32f", 4, 4, false),
        _ => return None,
    })
}

/// 今の時刻 (builtin_interfaces/msg/Time)
fn now() -> RosValue {
    let d = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default();
    RosValue::Struct(vec![
        ("sec".to_owned(), RosValue::Int(d.as_secs().min(i32::MAX as u64) as i64)),
        ("nanosec".to_owned(), RosValue::UInt(d.subsec_nanos() as u64)),
    ])
}

/// 本体 (画像) を sensor_msgs/msg/Image の値にする。header.stamp は今の時刻、frame_id は conf の値
pub fn to_ros(desc: &BodyDesc, body: &[u8], frame_id: &str) -> Result<RosValue, String> {
    let BodyDesc::Image { width, height, format, stride, shm } = desc else {
        return Err("the value is not an image".to_owned());
    };
    if shm.is_some() {
        return Err("the image is in shared memory".to_owned());
    }
    let (encoding, bpp) = ros_encoding(format).ok_or_else(|| format!("the image format '{format}' has no ROS 2 encoding"))?;
    let step = u32::try_from(*stride).map_err(|_| format!("the row of the image is too long ({stride} bytes)"))?;
    if (step as u64) < *width as u64 * bpp as u64 || body.len() as u64 != *stride * *height as u64 {
        return Err(format!(
            "the image ({width}x{height} {format}, {stride} bytes a row) does not match its {} bytes",
            body.len()
        ));
    }
    Ok(RosValue::Struct(vec![
        (
            "header".to_owned(),
            RosValue::Struct(vec![
                ("stamp".to_owned(), now()),
                ("frame_id".to_owned(), RosValue::String(frame_id.to_owned())),
            ]),
        ),
        ("height".to_owned(), RosValue::UInt(*height as u64)),
        ("width".to_owned(), RosValue::UInt(*width as u64)),
        ("encoding".to_owned(), RosValue::String(encoding.to_owned())),
        // juiz の本体はリトルエンディアン (large-data.md §3.4)
        ("is_bigendian".to_owned(), RosValue::UInt(0)),
        ("step".to_owned(), RosValue::UInt(step as u64)),
        ("data".to_owned(), RosValue::Bytes(body.to_vec())),
    ]))
}

fn uint(v: &RosValue, name: &str) -> Result<u64, String> {
    match v.get(name) {
        Some(RosValue::UInt(u)) => Ok(*u),
        Some(RosValue::Int(i)) if *i >= 0 => Ok(*i as u64),
        _ => Err(format!("the image has no '{name}'")),
    }
}

/// sensor_msgs/msg/Image の値を本体 (画像の説明と画素) にする。並べ替えの要らない画像は data を複製しない
pub fn from_ros(v: &RosValue) -> Result<(BodyDesc, Cow<'_, [u8]>), String> {
    let width = uint(v, "width")?;
    let height = uint(v, "height")?;
    let step = uint(v, "step")?;
    let big = uint(v, "is_bigendian")? != 0;
    let encoding = match v.get("encoding") {
        Some(RosValue::String(s)) => s.as_str(),
        _ => return Err("the image has no 'encoding'".to_owned()),
    };
    let data = match v.get("data") {
        Some(RosValue::Bytes(b)) => b.as_slice(),
        _ => return Err("the image has no 'data'".to_owned()),
    };
    let f = juiz_format(encoding)
        .ok_or_else(|| format!("the encoding '{encoding}' has no juiz image format (take it in as the record with std_map: false)"))?;
    let (width32, height32) = (
        u32::try_from(width).map_err(|_| "the image is too wide".to_owned())?,
        u32::try_from(height).map_err(|_| "the image is too high".to_owned())?,
    );
    let bpp = (f.channels * f.channel_bytes) as u64;
    let row = width * bpp;
    let len = step.checked_mul(height).ok_or_else(|| "the image is too large".to_owned())?;
    if step < row || (data.len() as u64) < len {
        return Err(format!(
            "the image ({width}x{height} {encoding}, step {step}) does not match its {} bytes",
            data.len()
        ));
    }
    let swap_bytes = big && f.channel_bytes > 1;
    if !f.swap_rb && !swap_bytes {
        // そのまま。行の終わりの余白はホストが取り除く (large-data.md §3.4)
        let desc = BodyDesc::Image { width: width32, height: height32, format: f.format.to_owned(), stride: step, shm: None };
        return Ok((desc, Cow::Borrowed(&data[..len as usize])));
    }
    // 並べ直す (BGR → RGB、ビッグエンディアン → リトルエンディアン)。余白は詰める
    let (cb, ch) = (f.channel_bytes, f.channels);
    let mut out = Vec::with_capacity((row * height) as usize);
    for y in 0..height as usize {
        let r = &data[y * step as usize..y * step as usize + row as usize];
        for px in r.chunks_exact(cb * ch) {
            for c in 0..ch {
                let src = if f.swap_rb && (c == 0 || c == 2) { 2 - c } else { c };
                let chan = &px[src * cb..(src + 1) * cb];
                if swap_bytes {
                    out.extend(chan.iter().rev());
                } else {
                    out.extend_from_slice(chan);
                }
            }
        }
    }
    let desc = BodyDesc::Image { width: width32, height: height32, format: f.format.to_owned(), stride: row, shm: None };
    Ok((desc, Cow::Owned(out)))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ros_image(encoding: &str, width: u64, height: u64, step: u64, big: bool, data: Vec<u8>) -> RosValue {
        RosValue::Struct(vec![
            ("height".to_owned(), RosValue::UInt(height)),
            ("width".to_owned(), RosValue::UInt(width)),
            ("encoding".to_owned(), RosValue::String(encoding.to_owned())),
            ("is_bigendian".to_owned(), RosValue::UInt(big as u64)),
            ("step".to_owned(), RosValue::UInt(step)),
            ("data".to_owned(), RosValue::Bytes(data)),
        ])
    }

    fn image_desc(width: u32, height: u32, format: &str, stride: u64) -> BodyDesc {
        BodyDesc::Image { width, height, format: format.to_owned(), stride, shm: None }
    }

    #[test]
    fn juiz_images_to_ros() {
        let v = to_ros(&image_desc(2, 1, "rgb8", 6), &[1, 2, 3, 4, 5, 6], "cam").unwrap();
        assert_eq!(v.get("encoding"), Some(&RosValue::String("rgb8".to_owned())));
        assert_eq!(v.get("step"), Some(&RosValue::UInt(6)));
        assert_eq!(v.get("data"), Some(&RosValue::Bytes(vec![1, 2, 3, 4, 5, 6])));
        assert_eq!(v.get("header").and_then(|h| h.get("frame_id")), Some(&RosValue::String("cam".to_owned())));
        let v = to_ros(&image_desc(1, 1, "l16", 2), &[1, 2], "").unwrap();
        assert_eq!(v.get("encoding"), Some(&RosValue::String("mono16".to_owned())));
        // 長さの合わない画像と、配列の本体は断る
        assert!(to_ros(&image_desc(2, 1, "rgb8", 6), &[1, 2, 3], "").is_err());
        assert!(to_ros(&BodyDesc::Array { dtype: "f64le".to_owned(), count: 1, shm: None }, &[0; 8], "").is_err());
    }

    #[test]
    fn ros_images_to_juiz() {
        // そのまま (余白も残して渡す、複製しない)
        let v = ros_image("rgb8", 1, 2, 4, false, vec![1, 2, 3, 0, 4, 5, 6, 0]);
        let (d, b) = from_ros(&v).unwrap();
        assert_eq!(d, image_desc(1, 2, "rgb8", 4));
        assert!(matches!(b, Cow::Borrowed(_)));
        assert_eq!(&*b, &[1, 2, 3, 0, 4, 5, 6, 0]);
        // BGR は RGB に並べ替え、余白を詰める
        let v = ros_image("bgr8", 1, 2, 4, false, vec![1, 2, 3, 0, 4, 5, 6, 0]);
        let (d, b) = from_ros(&v).unwrap();
        assert_eq!(d, image_desc(1, 2, "rgb8", 3));
        assert_eq!(&*b, &[3, 2, 1, 6, 5, 4]);
        // BGRA
        let v = ros_image("bgra8", 1, 1, 4, false, vec![1, 2, 3, 4]);
        assert_eq!(&*from_ros(&v).unwrap().1, &[3, 2, 1, 4]);
        // ビッグエンディアンの 16 bit はリトルエンディアンに
        let v = ros_image("mono16", 2, 1, 4, true, vec![0x01, 0x02, 0x03, 0x04]);
        let (d, b) = from_ros(&v).unwrap();
        assert_eq!(d, image_desc(2, 1, "l16", 4));
        assert_eq!(&*b, &[0x02, 0x01, 0x04, 0x03]);
        // bgr16 のビッグエンディアン
        let v = ros_image("bgr16", 1, 1, 6, true, vec![0, 1, 0, 2, 0, 3]);
        assert_eq!(&*from_ros(&v).unwrap().1, &[3, 0, 2, 0, 1, 0]);
        // 8 bit のビッグエンディアンは並べ直さない
        let v = ros_image("mono8", 2, 1, 2, true, vec![1, 2]);
        assert!(matches!(from_ros(&v).unwrap().1, Cow::Borrowed(_)));
        // juiz に無い形式と、足りない data は断る
        assert!(from_ros(&ros_image("32FC1", 1, 1, 4, false, vec![0; 4])).unwrap_err().contains("32FC1"));
        assert!(from_ros(&ros_image("rgb8", 2, 2, 6, false, vec![0; 6])).is_err());
        assert!(from_ros(&ros_image("rgb8", 2, 1, 5, false, vec![0; 6])).is_err());
    }

    #[test]
    fn every_juiz_format_goes_back() {
        for f in ["l8", "la8", "rgb8", "rgba8", "l16", "la16", "rgb16", "rgba16", "rgb32f", "rgba32f"] {
            let (e, bpp) = ros_encoding(f).unwrap();
            let back = juiz_format(e).unwrap();
            assert_eq!((back.format, back.channels * back.channel_bytes, back.swap_rb), (f, bpp, false), "{f}");
        }
    }
}
