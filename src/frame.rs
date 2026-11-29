//! DDS の標本の型 `juiz::v1::Frame { sequence<octet> data; }` (ros2-broker.md §4.1)
//!
//! rustorb-idl が生成するコードと同じ形を手で書く (1 つの構造体なので、生成の手順を持ち込まない)。
//! `data` はフレームのバイト列そのもの。プラグインはフレームの中を読まない。

use rustorb_typesupport::{aggregate, Decoder, Encoder, Extensibility, Seq, TopicType, TypeSupport};

/// juiz 同士の要求・応答の標本
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Frame {
    pub data: Vec<u8>,
}

impl TypeSupport for Frame {
    type Rust = Frame;

    fn write(v: &Frame, enc: &mut Encoder) -> rustorb_typesupport::Result<()> {
        let s = aggregate::begin(enc, Extensibility::Final);
        <Seq<u8> as TypeSupport>::write(&v.data, enc)?;
        aggregate::end(enc, s)
    }

    fn read(dec: &mut Decoder<'_>) -> rustorb_typesupport::Result<Frame> {
        let s = aggregate::begin_read(dec, Extensibility::Final)?;
        let data = <Seq<u8> as TypeSupport>::read(dec)?;
        aggregate::end_read(dec, s)?;
        Ok(Frame { data })
    }

    fn max_key_end(_offset: usize) -> Option<usize> {
        // 鍵の無い型で、列は長さに上限が無い
        None
    }
}

impl TopicType for Frame {
    const TYPE_NAME: &'static str = "juiz::v1::Frame";
    const EXTENSIBILITY: Extensibility = Extensibility::Final;
    const KEYED: bool = false;
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustorb_typesupport::{ByteOrder, Encoding};

    #[test]
    fn round_trip() {
        let f = Frame { data: b"JZF1\x00\x01\x02".to_vec() };
        for enc in [Encoding::Xcdr1, Encoding::Xcdr2] {
            let payload = f.to_payload(enc, ByteOrder::Little).unwrap();
            assert_eq!(Frame::from_payload(&payload).unwrap(), f);
        }
        let empty = Frame::default();
        let payload = empty.to_payload(Encoding::Xcdr1, ByteOrder::Big).unwrap();
        assert_eq!(Frame::from_payload(&payload).unwrap(), empty);
    }
}
