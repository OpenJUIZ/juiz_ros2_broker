# A juiz value of any type (docs/spec/ros2-broker.md 8 in OpenJUIZ/juiz).
# juiz_ros2_broker writes juiz topics of no type (or of types that are not ROS 2 messages) as this,
# when ros2.generic_value is true. Read data with juiz_value.decode (Python) or juiz_value::decode (C++).

# The display name of the juiz type (robot.geometry.Pose2D, array<double>, ...). Empty for no type
string type_name
# The fingerprint of the juiz type (sha256:...). Empty for no type
string fingerprint
# "msgpack" (what juiz_ros2_broker writes) or "json"
string encoding
# The value in the dictionary form of juiz (bytes are base64 strings, NaN and infinities are the strings
# "NaN", "Infinity" and "-Infinity"), encoded by encoding
uint8[] data
