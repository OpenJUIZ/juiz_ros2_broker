// Tests of juiz_msgs/value.hpp without ROS 2:
//   g++ -std=c++17 -Wall -Wextra -I ros2/juiz_msgs/include ros2/juiz_msgs/test/test_value.cpp -o test_value && ./test_value
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "juiz_msgs/value.hpp"

static int failures = 0;

#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++failures; \
    } \
  } while (0)

static std::vector<uint8_t> hex(const std::string & h)
{
  std::vector<uint8_t> out;
  for (size_t i = 0; i + 1 < h.size(); i += 2) {
    out.push_back(static_cast<uint8_t>(std::strtoul(h.substr(i, 2).c_str(), nullptr, 16)));
  }
  return out;
}

template<class F>
static bool throws(F f)
{
  try {
    f();
  } catch (const juiz_value::DecodeError &) {
    return true;
  }
  return false;
}

struct FakeMsg
{
  std::string type_name;
  std::string encoding;
  std::vector<uint8_t> data;
};

int main()
{
  // {"x": 1.5, "n": -3, "big": 2**40, "s": "hi", "ok": true, "none": null, "list": [1, 2]} (test_juiz_value.py)
  const auto sample = hex(
    "87a178cb3ff8000000000000a16efda3626967cf0000010000000000a173a26869a26f6bc3a46e6f6e65c0a46c697374920102");
  auto v = juiz_value::decode(sample);
  CHECK(v.is_map());
  CHECK(v.size() == 7);
  CHECK(v["x"].as_double() == 1.5);
  CHECK(v["n"].as_int() == -3);
  CHECK(v["big"].as_int() == (int64_t(1) << 40));
  CHECK(v["s"].as_string() == "hi");
  CHECK(v["ok"].as_bool());
  CHECK(v["none"].is_null());
  CHECK(v["list"][1].as_int() == 2);
  CHECK(!v.contains("y"));
  CHECK(juiz_value::to_json(v) ==
    "{\"x\":1.5,\"n\":-3,\"big\":1099511627776,\"s\":\"hi\",\"ok\":true,\"none\":null,\"list\":[1,2]}");

  // the message overload, and the encoding
  FakeMsg m{"robot.X", "msgpack", sample};
  CHECK(juiz_value::decode(m) == v);
  m.encoding = "";
  CHECK(juiz_value::decode(m) == v);
  m.encoding = "json";
  CHECK(throws([&] {juiz_value::decode(m);}));

  // numbers: uint64 above int64, int8..int64, float32, NaN and infinities as juiz strings
  auto n = juiz_value::decode(hex("97cfffffffffffffffffd0ced1fc18d2fffe7960d3800000000000000"
                                  "0ca3fc00000a3" "4e614e"));
  CHECK(n[0].kind() == juiz_value::Value::Kind::UInt);
  CHECK(n[0].as_uint() == UINT64_MAX);
  CHECK(n[1].as_int() == -50);
  CHECK(n[2].as_int() == -1000);
  CHECK(n[3].as_int() == -100000);
  CHECK(n[4].as_int() == INT64_MIN);
  CHECK(n[5].as_double() == 1.5);
  CHECK(std::isnan(n[6].as_double()));
  CHECK(std::isnan(juiz_value::Value::of_string("NaN").as_double()));
  CHECK(std::isinf(juiz_value::Value::of_string("-Infinity").as_double()));
  CHECK(juiz_value::to_json(juiz_value::Value::of_double(2.0)) == "2.0");

  // bytes (bin 8), str 8, map 16, array 16
  auto b = juiz_value::decode(hex("94c403010203d920" "6161616161616161616161616161616161616161616161616161616161616161"
                                  "de0001a16b01dc000102"));
  CHECK(b[0].as_bytes() == (std::vector<uint8_t>{1, 2, 3}));
  CHECK(b[1].as_string() == std::string(32, 'a'));
  CHECK(b[2]["k"].as_int() == 1);
  CHECK(b[3][0].as_int() == 2);

  // broken data
  for (const char * bad : {"", "c1", "9201", "0102", "810102", "a261", "c40501"}) {
    CHECK(throws([&] {juiz_value::decode(hex(bad));}));
  }

  if (failures) {
    std::fprintf(stderr, "%d failures\n", failures);
    return 1;
  }
  std::puts("test_juiz_value: all passed");
  return 0;
}
