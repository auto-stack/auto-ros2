"""Check field values against native ROSIDL objects, independently of SDK codecs."""
import math
import os

from geometry_msgs.msg import Twist, Vector3
from record_interfaces.msg import Envelope, Widths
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
        spin(lambda: all(p.get_subscription_count() == 1 for p, _ in pubs))
        for p, messages in pubs:
            for m in messages:
                p.publish(m)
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
