"""Use the native Python typesupport as an independent wire oracle."""
import dataclasses
import json
import math
import os
import struct
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message, get_service, get_action

from auto_ros2 import schema
from auto_ros2.cdr import Package

ADD = "example_interfaces/srv/AddTwoInts"
IMAGE = "sensor_msgs/msg/Image"
CLOUD = "sensor_msgs/msg/PointCloud2"
FIB = "example_interfaces/action/Fibonacci"
OTHER = "action_tutorials_interfaces/action/Fibonacci"
SAMPLE = "lab_interfaces/msg/Sample"
ROOTS = [ADD, IMAGE, CLOUD, FIB, OTHER, SAMPLE, "lab_interfaces/srv/Scale",
         "lab_interfaces/action/Measure", "sensor_msgs/msg/Imu", "geometry_msgs/msg/Twist",
         "std_msgs/msg/String", "std_srvs/srv/Empty", "turtlesim/msg/Pose",
         "turtlesim/srv/Spawn", "turtlesim/srv/Kill", "turtlesim/srv/SetPen",
         "turtlesim/action/RotateAbsolute"]


def fixture(records, key, part):
    def scalar(t):
        if "/" in t:
            return fixture(records, t, "")
        if t == "string":
            return "温度"
        if t == "bool":
            return True
        return 1.25 if t.startswith("float") else 3

    fields = {}
    for f in records[key]["parts"][part]["fields"]:
        val = scalar(f["type"])
        if f["representation"] == "view":
            val = (struct.pack("<ff", 1.25, -2.0) if f["type"] == "float32"
                   else b"\x01\x02\xaa\x03\x04\xbb")
        elif f["shape"] != "value":
            val = [val] * (f["size"] or 2)
        fields[f["name"]] = val
    return fields


class Interfaces(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.path = Path(os.environ["SCHEMA"])
        cls.records = json.loads((cls.path / "schema.json").read_bytes())

    def bind(self, key, part=""):
        if not hasattr(self, "package"):
            self.package = Package(self.path, {k: self.records[k]["identity"] for k in ROOTS})
        return self.package.bind(key, part)

    def roundtrip(self, key, part, fields):
        native = {"srv": get_service, "action": get_action, "msg": get_message}[key.split("/")[1]](key)
        if part:
            native = getattr(native, part)
        binding = self.bind(key, part)
        packet = binding.encode(fields)
        msg = deserialize_message(packet.data, native)
        wire = serialize_message(msg)
        def check(value, expected):
            if isinstance(expected, dict):
                for name, item in expected.items():
                    check(getattr(value, name), item)
            elif isinstance(expected, bytes):
                self.assertEqual(memoryview(value).tobytes(), expected)
            elif isinstance(expected, list):
                self.assertEqual(len(value), len(expected))
                for actual, item in zip(value, expected):
                    check(actual, item)
            else:
                self.assertEqual(value, expected)

        check(msg, fields)
        decoded = binding.decode(dataclasses.replace(packet, data=wire))
        self.assertEqual(decoded, fields)
        self.assertEqual(binding.encode(decoded), packet)
        return msg

    def test_all_interfaces(self):
        for key in ROOTS:
            for part in self.records[key]["parts"]:
                with self.subTest(key=key, part=part):
                    fields = fixture(self.records, key, part)
                    if key == IMAGE:
                        fields.update(width=2, height=2, step=3, encoding="mono8", is_bigendian=0)
                    if key == CLOUD:
                        fields.update(width=1, height=1, point_step=6, row_step=6,
                                      fields=[dict(name="x", offset=1, count=1, datatype=7)])
                    msg = self.roundtrip(key, part, fields)
                    if key == IMAGE:
                        self.assertEqual(bytes(msg.data[msg.step:msg.step + msg.width]), bytes([3, 4]))
                    if key == CLOUD:
                        self.assertEqual(struct.unpack_from(">f", msg.data, 1),
                                         struct.unpack(">f", fields["data"][1:5]))

    def test_cpp_wire(self):
        request = self.bind(ADD, "Request")
        response = self.bind(ADD, "Response")
        for a, b in ((2147483648, 1), (-2147483649, -1), (2**63 - 1, 0), (-2**63, 0)):
            sent = request.encode(dict(a=a, b=b))
            out = subprocess.run([os.environ["ROS_WIRE_ORACLE"]], input=sent.data,
                                 capture_output=True, check=True, timeout=2)
            received = dataclasses.replace(sent, part="Response", data=out.stdout)
            self.assertEqual(response.decode(received), {"sum": a + b})

    def test_av_values(self):
        src = (self.path / "interfaces.at").read_text()
        req = self.roundtrip(ADD, "Request", dict(a=2147483648, b=1))
        imu = self.roundtrip("sensor_msgs/msg/Imu", "", fixture(self.records, "sensor_msgs/msg/Imu", ""))
        axis = ", ".join(f"{x}f64" for x in imu.orientation_covariance)
        body = f"""
fn main() i64 {{
    if ros_i16(RosI16(0u8, -127i8)) != -32512 {{ return 0i64 }}
    if ros_u16(RosU16(255u8, 255u8)) != 65535 {{ return 0i64 }}
    if Ros_lab_interfaces_msg_Sample_LIMIT() != 4u8 {{ return 0i64 }}
    let r = Ros_example_interfaces_srv_AddTwoInts_Request({req.a}i64, {req.b}i64)
    let s = Ros_example_interfaces_srv_AddTwoInts_Response(r.a + r.b)
    let t = Ros_geometry_msgs_msg_Twist(Ros_geometry_msgs_msg_Vector3(1.25f64, 0.0f64, 0.0f64), Ros_geometry_msgs_msg_Vector3(0.0f64, 0.0f64, 0.0f64))
    if t.linear.x != 1.25f64 {{ return 0i64 }}
    var orientation = [{axis}]
    var velocity = [{axis}]
    var acceleration = [{axis}]
    let imu = Ros_sensor_msgs_msg_Imu(
        Ros_std_msgs_msg_Header(Ros_builtin_interfaces_msg_Time(3, 3u32), "frame"),
        Ros_geometry_msgs_msg_Quaternion(0.0f64, 0.0f64, 0.0f64, 1.0f64),
        orientation.move,
        Ros_geometry_msgs_msg_Vector3(1.25f64, 0.0f64, 0.0f64),
        velocity.move,
        Ros_geometry_msgs_msg_Vector3(1.25f64, 0.0f64, 0.0f64),
        acceleration.move)
    if imu.orientation_covariance.get(8) != {imu.orientation_covariance[8]}f64 {{ return 0i64 }}
    if imu.angular_velocity.x != {imu.angular_velocity.x}f64 {{ return 0i64 }}
    let pose = Ros_turtlesim_msg_Pose(1.25f32, 0.0f32, 0.0f32, 0.0f32, 0.0f32)
    if pose.x != 1.25f32 {{ return 0i64 }}
    return s.sum
}}
"""
        result = subprocess.run([os.environ["ROS_SCHEMA_AV"]], input=src + body,
                                text=True, capture_output=True, timeout=8)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.roundtrip(ADD, "Response", {"sum": int(result.stdout)}).sum,
                         2147483649)

    def test_width_defaults(self):
        fields = fixture(self.records, SAMPLE, "")
        fields.update(offset=-(2**63), magnitude=2**64-1, low=-128, medium=-32768,
                      index=2**32-1, channel=65535, flags=[], samples=[], reading=-0.0)
        msg = self.roundtrip(SAMPLE, "", fields)
        self.assertEqual(math.copysign(1, msg.reading), -1)
        self.assertEqual(msg.LIMIT, self.records[SAMPLE]["parts"][""]["constants"][0]["value"])
        b = self.bind(SAMPLE)
        for key in ["axis", "label", "low", "active"]:
            del fields[key]
        fields["reading"] = float("nan")
        fields["axis"] = [float("inf"), float("-inf"), -0.0]
        packet = b.encode(fields)
        native = deserialize_message(packet.data, get_message(SAMPLE))
        self.assertTrue(native.active and native.low == -7 and native.label == "auto")
        self.assertTrue(math.isnan(native.reading))
        self.assertEqual(list(native.axis[:2]), [math.inf, -math.inf])
        decoded = b.decode(dataclasses.replace(packet, data=serialize_message(native)))
        self.assertTrue(math.isnan(decoded["reading"]))
        self.assertEqual(decoded["axis"][:2], [math.inf, -math.inf])
        self.assertEqual(math.copysign(1, decoded["axis"][2]), -1)

    def test_limits(self):
        b = self.bind(SAMPLE)
        fields = fixture(self.records, SAMPLE, "")
        for key, val in [("axis", []), ("spectrum", b"x"), ("spectrum", bytes(65537*4)), ("label", "温"*6), ("flags", [1]*5),
                         ("low", -129), ("samples", [0]*65537), ("label", "\ud800"),
                         ("reading", True), ("typo", 1)]:
            with self.subTest(key=key), self.assertRaises(ValueError):
                b.encode({**fields, key: val})
        b = self.bind("std_msgs/msg/String")
        p = b.encode({"data": "a"})
        for bad in (p.data[:-1], p.data + b"x", p.data[:-2] + b"\xff\x00",
                    p.data[:4] + bytes([255])*4, p.data[:-1] + b"z"):
            with self.assertRaises(ValueError):
                b.decode(dataclasses.replace(p, data=bad))
        with self.assertRaisesRegex(ValueError, "representation"):
            b.decode(p.data)
        with self.assertRaisesRegex(ValueError, "encoding"):
            b.decode(dataclasses.replace(p, encoding="cdr-be"))
        with self.assertRaisesRegex(ValueError, "wrong-type"):
            self.bind(FIB, "Feedback").decode(self.bind(OTHER, "Feedback").encode(
                {"partial_sequence": [1, 2]}))

    def test_declaration_drift(self):
        original = schema.read
        for source, replacement, diagnostic in [
                (b"LIMIT=4", b"LIMIT=6", "constant"),
                (b"uint8 LIMIT=4", b"", "constant"),
                (b"low -7", b"low -9", "default"),
                (b"low -7", b"low", "default"),
                (b"0.0, 1.0", b"0.0, 3.0", "default")]:
            def changed(path, *args):
                data = original(path, *args)
                return data.replace(source, replacement) if path.name == "Sample.msg" else data

            with tempfile.TemporaryDirectory() as tmp:
                out = Path(tmp) / "out"
                with patch.object(schema, "read", changed), self.assertRaisesRegex(
                        ValueError, f"idl-{diagnostic}-mismatch"):
                    schema.generate([SAMPLE], out)
                self.assertFalse(out.exists())
        b = self.bind(SAMPLE)
        self.assertEqual(b.records[SAMPLE]["parts"][""]["constants"][0]["value"], 4)
        self.assertEqual(get_message(SAMPLE)().low, -7)

    def test_malformed_sources(self):
        original = schema.read
        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / "out"
            for raw, diagnostic in [(b"wstring name", "unsupported-type"),
                                    (b"int32 a\nint64 b", "idl-field-mismatch"),
                                    (b"uint8[67108865] data", "resource-limit"),
                                    (b"string name # \xff", "utf-8")]:
                def changed(path, *args):
                    return raw if path.name == "String.msg" else original(path, *args)

                with patch.object(schema, "read", changed), self.assertRaisesRegex(ValueError, diagnostic):
                    schema.generate(["std_msgs/msg/String"], out)
                self.assertFalse(out.exists())

    def test_identity(self):
        good = self.records[ADD]["identity"]
        self.assertEqual(schema.generate(ROOTS[::-1], self.path.parent), self.path)
        with self.assertRaisesRegex(ValueError, "stale-identity"):
            schema.admit(self.path, ADD, "old")
        with patch.object(schema, "RULES", "v2"), self.assertRaisesRegex(ValueError, "stale"):
            schema.admit(self.path, ADD, good)
        with tempfile.TemporaryDirectory() as td:
            tmp = Path(td)
            for name in ["type_support", "generator", "target", "abi", "source", "parts"]:
                data = {**self.records, ADD: {**self.records[ADD], name: "old"}}
                (tmp/"schema.json").write_bytes(schema.canonical(data))
                with self.assertRaisesRegex(ValueError, "stale"):
                    schema.admit(tmp, ADD, good)
            dep = "geometry_msgs/msg/Vector3"
            data = {**self.records, dep: {**self.records[dep], "idl": "old"}}
            (tmp/"schema.json").write_bytes(schema.canonical(data))
            key = "geometry_msgs/msg/Twist"
            with self.assertRaisesRegex(ValueError, "stale"):
                schema.admit(tmp, key, self.records[key]["identity"])
            # Simulate a real dependency change while preserving the old bundle.
            original = schema.read

            def changed(path, *args):
                raw = original(path, *args)
                return raw + b"# revision" if path.name == "Vector3.msg" else raw

            with patch.object(schema, "read", changed):
                schema.admit(self.path, ADD, good)
                with self.assertRaisesRegex(ValueError, "stale"):
                    schema.admit(self.path, key, self.records[key]["identity"])
            unit = schema.generate(ROOTS, tmp)
            for artifact in ("interfaces.at", "bindings.rs"):
                path = unit / artifact
                saved = path.read_bytes()
                path.write_bytes(saved + b"unsafe edit")
                with self.assertRaisesRegex(ValueError, "stale-artifact"):
                    schema.admit(unit, ADD, good)
                path.write_bytes(saved)
            with self.assertRaisesRegex(ValueError, "missing"):
                schema.generate(["no_such_pkg/msg/Sample"], tmp/"bad")
            self.assertFalse((tmp/"bad").exists())
