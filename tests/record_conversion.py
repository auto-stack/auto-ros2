"""Check field values against native ROSIDL objects, independently of SDK codecs."""
import array
import hashlib
import math
from pathlib import Path
import subprocess
import os

from geometry_msgs.msg import Twist, Vector3
from record_interfaces.msg import Batch, Envelope, Row, Widths
from std_msgs.msg import Empty

from project_peer import BACKENDS, peer


def exchange(app, channels):
    outputs = {}
    with peer(os.environ["RECORD_INSTALL"], "auto_records", app, "records") as (node, launch, spin):
        pubs = []
        for b in BACKENDS:
            names = []
            for src, dst, messages, count in channels:
                typ = type(messages[0])
                names.extend((src, dst))
                pubs.append((node.create_publisher(typ, f"/records/{src}_{b}", 10), messages))
                received = outputs[b, dst] = []
                node.create_subscription(typ, f"/records/{dst}_{b}", received.append, 10)
            launch(b, *names)
        def dispatch():
            for p, messages in pubs.copy():
                if p.get_subscription_count() == 1:
                    pubs.remove((p, messages))
                    for m in messages:
                        p.publish(m)
            return not pubs

        spin(dispatch)
        spin(lambda: all(len(outputs[b, dst]) >= count for _, dst, _, count in channels
                         for b in BACKENDS))
    for b in BACKENDS:
        for _, dst, _, count in channels:
            assert len(outputs[b, dst]) == count, (b, dst)
    return outputs


def scalars():
    v = Widths(enabled=False, small=-128, octet_value=254, signed_short=-32768,
               unsigned_short=65535, signed_word=-(1 << 31), unsigned_word=(1 << 32) - 1,
               signed_long=-(1 << 63), unsigned_long=(1 << 64) - 1,
               single=-0.0, real=float("nan"), label="温度")
    t = Twist(linear=Vector3(x=math.inf, y=-math.inf, z=-0.0),
              angular=Vector3(x=1.0, y=-2.0, z=3.5))
    out = exchange("scalars", [("values", "echo", [Envelope(payload=v, motion=t)], 2),
                               ("motion", "vector", [t], 1), ("signal", "ack", [Empty()], 1)])
    for b in BACKENDS:
        initial, echoed = out[b, "echo"]
        assert initial == Envelope() and initial.payload.signed_short == Widths.CALIBRATION
        assert not out[b, "ack"][0].get_fields_and_field_types()
        for motion in (echoed.motion, out[b, "vector"][0]):
            assert motion == t and math.copysign(1.0, motion.linear.z) == -1
        w = echoed.payload
        for name in v.get_fields_and_field_types():
            if name == "real":
                assert math.isnan(w.real)
            else:
                assert getattr(w, name) == getattr(v, name), (b, name)
        assert math.copysign(1.0, w.single) == -1
    print("AV A2R Envelope=2 Twist=1 Empty=1 signed/unsigned 8..64 f32=-0 f64=NaN +/-Inf")


def controls(label, required):
    root = Path(os.environ["RECORD_CONTROLS"])
    contract = Path(os.environ["RECORD_INSTALL"]) / "share/auto_records/auto/endpoints.json"
    assert (root / "ports.id").read_text().strip() == hashlib.sha256(contract.read_bytes()).hexdigest()
    assert (root / "record_ports.rs").read_bytes() == Path(__file__).with_name("record_ports.rs").read_bytes()
    child = subprocess.run([root / "test-ports", "--exact", f"record_ports::{label}",
                            "--test-threads=1", "--nocapture"], cwd=root, timeout=5,
                           capture_output=True, text=True)
    if child.returncode:
        print(child.stdout, child.stderr)
        child.check_returncode()
    assert "1 passed; 0 failed; 0 ignored" in child.stdout
    for diagnostic in required:
        assert diagnostic in child.stderr, child.stderr
    print(child.stdout.strip())


def collections():
    def sample(total):
        # Two fixed, three bounded, three labels, three rows and their cells.
        values = array.array("i", range(total - 13))
        return Batch(pair=[65535, 256], limited=[42, -3, -2147483648],
                     labels=["", "水温", "0123456789abcdef"],
                     rows=[Row(cells=[3, -7]), Row(), Row(cells=values)])

    edge, over, empty = sample(65536), sample(65537), Batch()
    out = exchange("collections", [("batch", "checked", [edge, over, empty], 2)])
    for b in BACKENDS:
        assert out[b, "checked"] == [edge, empty], b
    controls("bad_offsets", ["record_interfaces/msg/Batch.pair: offset count or origin",
                             "terminal offset does not match column length",
                             "non-contiguous block", "decreasing or overflowing offset",
                             "exceeds 64 MiB"])
    print("AV A2R fixed 1/2/3 bounded 3/4 nested rows=3 labels=3 rejected=17/18bytes total=65536/65537 sent=2")


def residency():
    from auto_ros2 import endpoints, schema
    key = "record_interfaces/msg/Blob"
    records = schema.resolve([key])
    for role in ("publisher", "subscription"):
        root = {"type": key, "as": "Blob", "roles": [role]}
        try:
            endpoints.operations({"interfaces": [root]}, records)
        except ValueError as error:
            assert "record_interfaces/msg/Blob.msg.values view" in str(error)
        else:
            raise AssertionError("numeric view became an ordinary sequence")
    runtime = Path(os.environ["RECORD_INSTALL"]) / "share/auto_records/auto"
    for name in ("provider.rs", "endpoints.rs", "endpoints.at"):
        source = (runtime / name).read_text().lower()
        for forbidden in ("deserialize_message", "serialize_message", "cdr::", "serde_json"):
            assert forbidden not in source
    controls("residency", [])
    prefix = Path(os.environ["RECORD_INSTALL"])
    assert (runtime / "early.at").read_bytes().endswith(
        (Path(__file__).resolve().parents[1] / "fixtures/auto_records/src/early.at").read_bytes())
    for backend in BACKENDS:
        # Exercise independent process teardown without an explicit close.
        result = subprocess.run([prefix / "lib/auto_records" / ("early_" + backend)],
                                cwd=prefix, capture_output=True, text=True, timeout=5)
        assert result.returncode == 77, (backend, result.returncode, result.stderr)
    print("two drafts 64 MiB next=-34 partial reads released live=0 view declined")
