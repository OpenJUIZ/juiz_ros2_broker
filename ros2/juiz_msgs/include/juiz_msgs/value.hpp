// juiz_value: reads the data of juiz_msgs/msg/Value (docs/spec/ros2-broker.md 8.4 in OpenJUIZ/juiz).
//
// Header-only, C++17, no dependencies. It turns the data (MessagePack) into a tree of juiz_value::Value:
//
//   #include "juiz_msgs/msg/value.hpp"
//   #include "juiz_msgs/value.hpp"
//
//   void on_message(const juiz_msgs::msg::Value& msg) {
//     juiz_value::Value v = juiz_value::decode(msg);       // throws juiz_value::DecodeError
//     double x = v["position"]["x"].as_double();
//     std::cout << msg.type_name << " " << juiz_value::to_json(v) << std::endl;
//   }
//
// The value is in the dictionary form of juiz: bytes are base64 strings, NaN and infinities are the strings
// "NaN", "Infinity" and "-Infinity". The encoding "json" is not read (juiz_ros2_broker writes "msgpack" only):
// decode throws DecodeError for it.
//
// SPDX-License-Identifier: MIT OR Apache-2.0
#ifndef JUIZ_MSGS__VALUE_HPP_
#define JUIZ_MSGS__VALUE_HPP_

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace juiz_value
{

/// The data can not be read.
class DecodeError : public std::runtime_error
{
public:
  explicit DecodeError(const std::string & what)
  : std::runtime_error("juiz_value: " + what) {}
};

/// A juiz value: null, a bool, an integer, a real number, a string, bytes, an array or a map (in order).
class Value
{
public:
  enum class Kind { Null, Bool, Int, UInt, Float, String, Bytes, Array, Map };
  using Array = std::vector<Value>;
  using Map = std::vector<std::pair<std::string, Value>>;

  Value() = default;
  static Value null() {return Value();}
  static Value of_bool(bool b) {Value v; v.kind_ = Kind::Bool; v.b_ = b; return v;}
  static Value of_int(int64_t i) {Value v; v.kind_ = Kind::Int; v.i_ = i; return v;}
  static Value of_uint(uint64_t u) {Value v; v.kind_ = Kind::UInt; v.u_ = u; return v;}
  static Value of_double(double f) {Value v; v.kind_ = Kind::Float; v.f_ = f; return v;}
  static Value of_string(std::string s) {Value v; v.kind_ = Kind::String; v.s_ = std::move(s); return v;}
  static Value of_bytes(std::vector<uint8_t> b)
  {
    Value v; v.kind_ = Kind::Bytes; v.bytes_ = std::move(b); return v;
  }
  static Value of_array(Array a) {Value v; v.kind_ = Kind::Array; v.array_ = std::move(a); return v;}
  static Value of_map(Map m) {Value v; v.kind_ = Kind::Map; v.map_ = std::move(m); return v;}

  Kind kind() const {return kind_;}
  bool is_null() const {return kind_ == Kind::Null;}
  bool is_bool() const {return kind_ == Kind::Bool;}
  /// An integer (Int or UInt)
  bool is_integer() const {return kind_ == Kind::Int || kind_ == Kind::UInt;}
  /// A number (an integer or Float)
  bool is_number() const {return is_integer() || kind_ == Kind::Float;}
  bool is_string() const {return kind_ == Kind::String;}
  bool is_bytes() const {return kind_ == Kind::Bytes;}
  bool is_array() const {return kind_ == Kind::Array;}
  bool is_map() const {return kind_ == Kind::Map;}

  bool as_bool() const {expect(Kind::Bool, "a bool"); return b_;}
  int64_t as_int() const
  {
    if (kind_ == Kind::Int) {return i_;}
    if (kind_ == Kind::UInt && u_ <= static_cast<uint64_t>(INT64_MAX)) {return static_cast<int64_t>(u_);}
    throw std::logic_error("juiz_value: not an int64");
  }
  uint64_t as_uint() const
  {
    if (kind_ == Kind::UInt) {return u_;}
    if (kind_ == Kind::Int && i_ >= 0) {return static_cast<uint64_t>(i_);}
    throw std::logic_error("juiz_value: not a uint64");
  }
  /// A number as double. The strings "NaN", "Infinity" and "-Infinity" are NaN and the infinities
  double as_double() const
  {
    switch (kind_) {
      case Kind::Float: return f_;
      case Kind::Int: return static_cast<double>(i_);
      case Kind::UInt: return static_cast<double>(u_);
      case Kind::String:
        if (s_ == "NaN") {return std::nan("");}
        if (s_ == "Infinity") {return HUGE_VAL;}
        if (s_ == "-Infinity") {return -HUGE_VAL;}
        break;
      default: break;
    }
    throw std::logic_error("juiz_value: not a number");
  }
  const std::string & as_string() const {expect(Kind::String, "a string"); return s_;}
  const std::vector<uint8_t> & as_bytes() const {expect(Kind::Bytes, "bytes"); return bytes_;}
  const Array & as_array() const {expect(Kind::Array, "an array"); return array_;}
  const Map & as_map() const {expect(Kind::Map, "a map"); return map_;}

  /// The number of the elements of an array or a map (0 for the others)
  size_t size() const
  {
    return kind_ == Kind::Array ? array_.size() : kind_ == Kind::Map ? map_.size() : 0;
  }
  /// The value of `key` of a map, or nullptr
  const Value * find(const std::string & key) const
  {
    if (kind_ != Kind::Map) {return nullptr;}
    for (const auto & kv : map_) {
      if (kv.first == key) {return &kv.second;}
    }
    return nullptr;
  }
  bool contains(const std::string & key) const {return find(key) != nullptr;}
  /// The value of `key` of a map. Throws std::out_of_range if there is none
  const Value & operator[](const std::string & key) const
  {
    const Value * v = find(key);
    if (!v) {throw std::out_of_range("juiz_value: no key '" + key + "'");}
    return *v;
  }
  const Value & operator[](const char * key) const {return (*this)[std::string(key)];}
  /// The element `i` of an array (any integer type, so that v[0] is not taken for a null char pointer)
  template<class I, typename std::enable_if<std::is_integral<I>::value, int>::type = 0>
  const Value & operator[](I i) const
  {
    if constexpr (std::is_signed<I>::value) {
      if (i < 0) {throw std::out_of_range("juiz_value: a negative index");}
    }
    return as_array().at(static_cast<size_t>(i));
  }

  bool operator==(const Value & o) const
  {
    if (kind_ != o.kind_) {
      if (is_integer() && o.is_integer()) {
        return (kind_ == Kind::Int ? i_ >= 0 && static_cast<uint64_t>(i_) == o.u_ :
               o.i_ >= 0 && static_cast<uint64_t>(o.i_) == u_);
      }
      return false;
    }
    switch (kind_) {
      case Kind::Null: return true;
      case Kind::Bool: return b_ == o.b_;
      case Kind::Int: return i_ == o.i_;
      case Kind::UInt: return u_ == o.u_;
      case Kind::Float: return f_ == o.f_;
      case Kind::String: return s_ == o.s_;
      case Kind::Bytes: return bytes_ == o.bytes_;
      case Kind::Array: return array_ == o.array_;
      case Kind::Map: return map_ == o.map_;
    }
    return false;
  }
  bool operator!=(const Value & o) const {return !(*this == o);}

private:
  void expect(Kind k, const char * what) const
  {
    if (kind_ != k) {throw std::logic_error(std::string("juiz_value: not ") + what);}
  }

  Kind kind_ = Kind::Null;
  bool b_ = false;
  int64_t i_ = 0;
  uint64_t u_ = 0;
  double f_ = 0.0;
  std::string s_;
  std::vector<uint8_t> bytes_;
  Array array_;
  Map map_;
};

namespace detail
{

class Reader
{
public:
  Reader(const uint8_t * data, size_t size)
  : p_(data), end_(data + size) {}

  bool done() const {return p_ == end_;}

  Value read(int depth = 0)
  {
    if (depth > 512) {throw DecodeError("too deep");}
    const uint8_t t = byte();
    if (t <= 0x7f) {return Value::of_int(t);}
    if (t >= 0xe0) {return Value::of_int(static_cast<int8_t>(t));}
    if ((t & 0xf0) == 0x80) {return map(t & 0x0f, depth);}
    if ((t & 0xf0) == 0x90) {return array(t & 0x0f, depth);}
    if ((t & 0xe0) == 0xa0) {return Value::of_string(str(t & 0x1f));}
    switch (t) {
      case 0xc0: return Value::null();
      case 0xc2: return Value::of_bool(false);
      case 0xc3: return Value::of_bool(true);
      case 0xc4: return Value::of_bytes(bin(static_cast<size_t>(uint(1))));
      case 0xc5: return Value::of_bytes(bin(static_cast<size_t>(uint(2))));
      case 0xc6: return Value::of_bytes(bin(static_cast<size_t>(uint(4))));
      case 0xca: {
          uint32_t bits = static_cast<uint32_t>(uint(4));
          float f;
          std::memcpy(&f, &bits, 4);
          return Value::of_double(f);
        }
      case 0xcb: {
          uint64_t bits = uint(8);
          double f;
          std::memcpy(&f, &bits, 8);
          return Value::of_double(f);
        }
      case 0xcc: return Value::of_int(static_cast<int64_t>(uint(1)));
      case 0xcd: return Value::of_int(static_cast<int64_t>(uint(2)));
      case 0xce: return Value::of_int(static_cast<int64_t>(uint(4)));
      case 0xcf: {
          uint64_t u = uint(8);
          return u <= static_cast<uint64_t>(INT64_MAX) ? Value::of_int(static_cast<int64_t>(u)) :
                 Value::of_uint(u);
        }
      case 0xd0: return Value::of_int(static_cast<int8_t>(uint(1)));
      case 0xd1: return Value::of_int(static_cast<int16_t>(uint(2)));
      case 0xd2: return Value::of_int(static_cast<int32_t>(uint(4)));
      case 0xd3: return Value::of_int(static_cast<int64_t>(uint(8)));
      case 0xd9: return Value::of_string(str(static_cast<size_t>(uint(1))));
      case 0xda: return Value::of_string(str(static_cast<size_t>(uint(2))));
      case 0xdb: return Value::of_string(str(static_cast<size_t>(uint(4))));
      case 0xdc: return array(static_cast<size_t>(uint(2)), depth);
      case 0xdd: return array(static_cast<size_t>(uint(4)), depth);
      case 0xde: return map(static_cast<size_t>(uint(2)), depth);
      case 0xdf: return map(static_cast<size_t>(uint(4)), depth);
      default: break;
    }
    char buf[64];
    std::snprintf(buf, sizeof(buf), "unsupported MessagePack type 0x%02x", t);
    throw DecodeError(buf);
  }

private:
  void need(size_t n) const
  {
    if (static_cast<size_t>(end_ - p_) < n) {throw DecodeError("the data ends too early");}
  }
  uint8_t byte()
  {
    need(1);
    return *p_++;
  }
  uint64_t uint(size_t n)
  {
    need(n);
    uint64_t u = 0;
    for (size_t i = 0; i < n; ++i) {u = (u << 8) | p_[i];}
    p_ += n;
    return u;
  }
  std::string str(size_t n)
  {
    need(n);
    std::string s(reinterpret_cast<const char *>(p_), n);
    p_ += n;
    return s;
  }
  std::vector<uint8_t> bin(size_t n)
  {
    need(n);
    std::vector<uint8_t> b(p_, p_ + n);
    p_ += n;
    return b;
  }
  Value array(size_t n, int depth)
  {
    // Every element takes at least 1 byte: do not reserve more than the data can hold
    need(n);
    Value::Array a;
    a.reserve(n);
    for (size_t i = 0; i < n; ++i) {a.push_back(read(depth + 1));}
    return Value::of_array(std::move(a));
  }
  Value map(size_t n, int depth)
  {
    need(n);
    Value::Map m;
    m.reserve(n);
    for (size_t i = 0; i < n; ++i) {
      Value k = read(depth + 1);
      if (!k.is_string()) {throw DecodeError("a key of a map is not a string");}
      std::string key = k.as_string();
      m.emplace_back(std::move(key), read(depth + 1));
    }
    return Value::of_map(std::move(m));
  }

  const uint8_t * p_;
  const uint8_t * end_;
};

inline void json_string(std::string & out, const std::string & s)
{
  out += '"';
  for (unsigned char c : s) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (c < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof(buf), "\\u%04x", c);
          out += buf;
        } else {
          out += static_cast<char>(c);
        }
    }
  }
  out += '"';
}

inline void to_json(std::string & out, const Value & v)
{
  switch (v.kind()) {
    case Value::Kind::Null: out += "null"; break;
    case Value::Kind::Bool: out += v.as_bool() ? "true" : "false"; break;
    case Value::Kind::Int: out += std::to_string(v.as_int()); break;
    case Value::Kind::UInt: out += std::to_string(v.as_uint()); break;
    case Value::Kind::Float: {
        double f = v.as_double();
        if (std::isnan(f)) {out += "\"NaN\"";} else if (std::isinf(f)) {
          out += f > 0 ? "\"Infinity\"" : "\"-Infinity\"";
        } else {
          char buf[32];
          std::snprintf(buf, sizeof(buf), "%.17g", f);
          out += buf;
          if (std::strpbrk(buf, ".eEn") == nullptr) {out += ".0";}
        }
        break;
      }
    case Value::Kind::String: json_string(out, v.as_string()); break;
    case Value::Kind::Bytes: {
        static const char * digits = "0123456789abcdef";
        std::string hex;
        for (uint8_t b : v.as_bytes()) {
          hex += digits[b >> 4];
          hex += digits[b & 0x0f];
        }
        json_string(out, hex);
        break;
      }
    case Value::Kind::Array: {
        out += '[';
        bool first = true;
        for (const auto & e : v.as_array()) {
          if (!first) {out += ',';}
          first = false;
          to_json(out, e);
        }
        out += ']';
        break;
      }
    case Value::Kind::Map: {
        out += '{';
        bool first = true;
        for (const auto & kv : v.as_map()) {
          if (!first) {out += ',';}
          first = false;
          json_string(out, kv.first);
          out += ':';
          to_json(out, kv.second);
        }
        out += '}';
        break;
      }
  }
}

}  // namespace detail

/// Reads one MessagePack value. The whole data must be the value
inline Value decode_msgpack(const uint8_t * data, size_t size)
{
  detail::Reader r(data, size);
  Value v = r.read();
  if (!r.done()) {throw DecodeError("extra bytes after the value");}
  return v;
}

/// Reads the data of a Value message by its encoding ("msgpack", or empty for msgpack)
inline Value decode(const std::vector<uint8_t> & data, const std::string & encoding = "msgpack")
{
  if (!encoding.empty() && encoding != "msgpack") {
    throw DecodeError("the encoding '" + encoding + "' is not read (only msgpack)");
  }
  return decode_msgpack(data.data(), data.size());
}

/// Reads a juiz_msgs::msg::Value (or anything with the fields `data` and `encoding`)
template<class Msg>
auto decode(const Msg & msg) -> decltype(msg.data, msg.encoding, Value())
{
  return decode(std::vector<uint8_t>(msg.data.begin(), msg.data.end()), std::string(msg.encoding));
}

/// The value as JSON (bytes as a hex string, NaN and infinities as the strings of juiz)
inline std::string to_json(const Value & v)
{
  std::string out;
  detail::to_json(out, v);
  return out;
}

}  // namespace juiz_value

#endif  // JUIZ_MSGS__VALUE_HPP_
