"""juiz_value: reads and writes the data of juiz_msgs/msg/Value (docs/spec/ros2-broker.md 8.4 in OpenJUIZ/juiz).

No dependencies (a small MessagePack reader and writer is built in)::

    import juiz_value
    from juiz_msgs.msg import Value

    def on_message(msg: Value):
        v = juiz_value.decode(msg)          # dict / list / str / int / float / bool / None
        print(msg.type_name, v)

    msg = juiz_value.encode({"x": 1.0}, type_name="robot.geometry.Point2D")

    schema = juiz_value.get_schema(node, msg.type_name, msg.fingerprint)   # /juiz/get_schema, or None

The value is in the dictionary form of juiz: bytes are base64 strings, NaN and infinities are the strings
"NaN", "Infinity" and "-Infinity".

SPDX-License-Identifier: MIT OR Apache-2.0
"""

import json
import math
import struct

__all__ = [
    "DecodeError",
    "decode",
    "decode_msgpack",
    "encode",
    "encode_msgpack",
    "get_schema",
    "SERVICE_NAME",
]

#: The service of juiz_ros2_broker that gives the schema of a juiz type (juiz_msgs/srv/GetSchema)
SERVICE_NAME = "/juiz/get_schema"

_MAX_DEPTH = 512


class DecodeError(ValueError):
    """The data can not be read."""


class _Reader:
    def __init__(self, data):
        self.data = bytes(data)
        self.pos = 0

    def take(self, n):
        if self.pos + n > len(self.data):
            raise DecodeError("the data ends too early")
        b = self.data[self.pos:self.pos + n]
        self.pos += n
        return b

    def uint(self, n):
        return int.from_bytes(self.take(n), "big")

    def sint(self, n):
        return int.from_bytes(self.take(n), "big", signed=True)

    def string(self, n):
        try:
            return self.take(n).decode("utf-8")
        except UnicodeDecodeError as e:
            raise DecodeError("a string is not UTF-8") from e

    def array(self, n, depth):
        return [self.read(depth + 1) for _ in range(n)]

    def map(self, n, depth):
        out = {}
        for _ in range(n):
            k = self.read(depth + 1)
            if not isinstance(k, str):
                raise DecodeError("a key of a map is not a string")
            out[k] = self.read(depth + 1)
        return out

    def read(self, depth=0):
        if depth > _MAX_DEPTH:
            raise DecodeError("too deep")
        t = self.take(1)[0]
        if t <= 0x7F:
            return t
        if t >= 0xE0:
            return t - 0x100
        if t & 0xF0 == 0x80:
            return self.map(t & 0x0F, depth)
        if t & 0xF0 == 0x90:
            return self.array(t & 0x0F, depth)
        if t & 0xE0 == 0xA0:
            return self.string(t & 0x1F)
        if t == 0xC0:
            return None
        if t == 0xC2:
            return False
        if t == 0xC3:
            return True
        if t in (0xC4, 0xC5, 0xC6):
            return self.take(self.uint({0xC4: 1, 0xC5: 2, 0xC6: 4}[t]))
        if t == 0xCA:
            return struct.unpack(">f", self.take(4))[0]
        if t == 0xCB:
            return struct.unpack(">d", self.take(8))[0]
        if 0xCC <= t <= 0xCF:
            return self.uint(1 << (t - 0xCC))
        if 0xD0 <= t <= 0xD3:
            return self.sint(1 << (t - 0xD0))
        if t in (0xD9, 0xDA, 0xDB):
            return self.string(self.uint({0xD9: 1, 0xDA: 2, 0xDB: 4}[t]))
        if t in (0xDC, 0xDD):
            return self.array(self.uint(2 if t == 0xDC else 4), depth)
        if t in (0xDE, 0xDF):
            return self.map(self.uint(2 if t == 0xDE else 4), depth)
        raise DecodeError("unsupported MessagePack type 0x%02x" % t)


def decode_msgpack(data):
    """Reads one MessagePack value. The whole data must be the value."""
    r = _Reader(data)
    v = r.read()
    if r.pos != len(r.data):
        raise DecodeError("extra bytes after the value")
    return v


def _write(out, v, depth=0):
    if depth > _MAX_DEPTH:
        raise ValueError("too deep")
    if v is None:
        out.append(0xC0)
    elif v is True:
        out.append(0xC3)
    elif v is False:
        out.append(0xC2)
    elif isinstance(v, int):
        if 0 <= v <= 0x7F:
            out.append(v)
        elif -32 <= v < 0:
            out.append(v + 0x100)
        elif 0 <= v <= 0xFFFFFFFFFFFFFFFF:
            if v <= 0xFF:
                out += b"\xcc" + v.to_bytes(1, "big")
            elif v <= 0xFFFF:
                out += b"\xcd" + v.to_bytes(2, "big")
            elif v <= 0xFFFFFFFF:
                out += b"\xce" + v.to_bytes(4, "big")
            else:
                out += b"\xcf" + v.to_bytes(8, "big")
        elif -(1 << 63) <= v < 0:
            out += b"\xd3" + v.to_bytes(8, "big", signed=True)
        else:
            raise ValueError("the integer %d does not fit in 64 bits" % v)
    elif isinstance(v, float):
        # NaN and infinities are strings in juiz
        if math.isnan(v):
            _write(out, "NaN")
        elif math.isinf(v):
            _write(out, "Infinity" if v > 0 else "-Infinity")
        else:
            out += b"\xcb" + struct.pack(">d", v)
    elif isinstance(v, str):
        b = v.encode("utf-8")
        n = len(b)
        if n <= 31:
            out.append(0xA0 | n)
        elif n <= 0xFF:
            out += b"\xd9" + n.to_bytes(1, "big")
        elif n <= 0xFFFF:
            out += b"\xda" + n.to_bytes(2, "big")
        else:
            out += b"\xdb" + n.to_bytes(4, "big")
        out += b
    elif isinstance(v, (bytes, bytearray)):
        n = len(v)
        if n <= 0xFF:
            out += b"\xc4" + n.to_bytes(1, "big")
        elif n <= 0xFFFF:
            out += b"\xc5" + n.to_bytes(2, "big")
        else:
            out += b"\xc6" + n.to_bytes(4, "big")
        out += bytes(v)
    elif isinstance(v, dict):
        n = len(v)
        if n <= 15:
            out.append(0x80 | n)
        elif n <= 0xFFFF:
            out += b"\xde" + n.to_bytes(2, "big")
        else:
            out += b"\xdf" + n.to_bytes(4, "big")
        for k, x in v.items():
            if not isinstance(k, str):
                raise ValueError("a key of a map must be a string (%r)" % (k,))
            _write(out, k, depth + 1)
            _write(out, x, depth + 1)
    elif isinstance(v, (list, tuple)):
        n = len(v)
        if n <= 15:
            out.append(0x90 | n)
        elif n <= 0xFFFF:
            out += b"\xdc" + n.to_bytes(2, "big")
        else:
            out += b"\xdd" + n.to_bytes(4, "big")
        for x in v:
            _write(out, x, depth + 1)
    else:
        raise ValueError("%r can not be a juiz value" % (v,))


def encode_msgpack(value):
    """Writes a value (dict, list, str, int, float, bool, None, bytes) as MessagePack."""
    out = bytearray()
    _write(out, value)
    return bytes(out)


def decode(msg, encoding=None):
    """Reads a juiz_msgs.msg.Value (or its data, with `encoding`) into dict / list / str / int / float / bool / None."""
    if hasattr(msg, "data") and hasattr(msg, "encoding"):
        data, encoding = msg.data, msg.encoding
    else:
        data = msg
    encoding = encoding or "msgpack"
    data = bytes(data)
    if encoding == "msgpack":
        return decode_msgpack(data)
    if encoding == "json":
        try:
            return json.loads(data.decode("utf-8"))
        except (UnicodeDecodeError, ValueError) as e:
            raise DecodeError("the data is not JSON (%s)" % e) from e
    raise DecodeError("unknown encoding '%s' (msgpack or json)" % encoding)


def encode(value, type_name="", fingerprint="", encoding="msgpack"):
    """Makes a juiz_msgs.msg.Value of `value` (needs the built juiz_msgs package)."""
    from juiz_msgs.msg import Value  # noqa: PLC0415 (the generated package is needed only here)

    if encoding == "msgpack":
        data = encode_msgpack(value)
    elif encoding == "json":
        data = json.dumps(value, ensure_ascii=False).encode("utf-8")
    else:
        raise ValueError("unknown encoding '%s' (msgpack or json)" % encoding)
    msg = Value()
    msg.type_name = type_name
    msg.fingerprint = fingerprint
    msg.encoding = encoding
    msg.data = list(data) if isinstance(msg.data, list) else data
    return msg


def get_schema(node, type_name, fingerprint="", timeout_sec=2.0):
    """Asks /juiz/get_schema (of the juiz_ros2_broker that knows the type) for the schema of a juiz type.

    `node` is an rclpy node. Returns a dict with "identifier", "schema" (the schema JSON read into a dict)
    and "jidl", or None when no juiz answers within `timeout_sec`.
    """
    import rclpy  # noqa: PLC0415
    from juiz_msgs.srv import GetSchema  # noqa: PLC0415

    client = node.create_client(GetSchema, SERVICE_NAME)
    try:
        if not client.wait_for_service(timeout_sec=timeout_sec):
            return None
        req = GetSchema.Request()
        req.type_name = type_name
        req.fingerprint = fingerprint
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_sec)
        if not future.done() or future.result() is None:
            return None
        r = future.result()
        return {"identifier": r.identifier, "schema": json.loads(r.schema), "jidl": r.jidl}
    finally:
        node.destroy_client(client)
