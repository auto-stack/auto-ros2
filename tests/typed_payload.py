"""Independent typed payload checks on a prepared local installation."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time

from auto_ros2 import endpoints, schema
from project_peer import BACKENDS, SDK, peer

PACKAGE = "auto_payloads"
INSTALL = Path(os.environ["PAYLOAD_INSTALL"])
CONTROLS = Path(os.environ["PAYLOAD_CONTROLS"])
APP = INSTALL / "share" / PACKAGE / "auto"


def layout():
    from sensor_msgs.msg import Image, PointCloud2
    from payload_interfaces.msg import Nested, Packet
    rows = json.loads((APP / "endpoints.json").read_text())["rows"]
    assert len(rows) == 12
    definitions = (APP / "interfaces.at").read_text()
    assert "values List<f32>" in definitions and "values RosNumericView" in definitions
    schemas = json.loads((APP / "schema.json").read_text())
    for name, size, rep in (("Packet", 65536, "view"), ("Small", 65535, "value")):
        f = schemas["payload_interfaces/msg/" + name]["parts"][""]["fields"][0]
        assert (f["size"], f["representation"]) == (size, rep)
    packet = schemas["payload_interfaces/msg/Packet"]["parts"][""]["fields"][0]
    packet["shape"] = "fixed"
    try:
        endpoints.operations({"interfaces": []}, schemas)
    except ValueError as e:
        assert "values inline fixed view" in str(e)
    else:
        raise AssertionError("inline payload silently moved during handoff")
    packet["shape"] = "sequence"
    unsupported = {"shape": "sequence", "type": "payload_interfaces/msg/Packet",
                   "name": "samples", "representation": "value"}
    schemas["payload_interfaces/msg/Small"]["parts"][""]["fields"] = [unsupported]
    try:
        endpoints.operations({"interfaces": []}, schemas)
    except ValueError as e:
        assert "samples.values view" in str(e)
    else:
        raise AssertionError("view in repeated record lowered as ordinary list")
    with peer(INSTALL, PACKAGE, "layout", "pay", isolate_namespace=True) as (node, launch, spin):
        received = {b: [] for b in BACKENDS}
        bad = []
        sources = {}
        for b in BACKENDS:
            node.create_subscription(Image, f"/pay/{b}/images", received[b].append, 10)
            node.create_subscription(PointCloud2, f"/pay/{b}/points", bad.append, 10)
            sources[b] = node.create_publisher(Nested, f"/pay/{b}/numbers", 10)
            launch(b)
        for b in reversed(BACKENDS):
            spin(lambda: len(received[b]) and sources[b].get_subscription_count() > 0)
            for length in (1, 65536):
                sources[b].publish(Nested(packet=Packet(values=[1.0] * length)))
    for images in received.values():
        assert len(images) == 1
        m = images[0]
        assert (m.height, m.width, m.step, m.encoding) == (2, 2, 3, "mono8")
        assert bytes(m.data) == bytes([0, 0, 0, 42, 0, 0])
    assert not bad
    print("AV A2R length=1/65536, stride + field + size rejected, corrected once")


def roles():
    from rclpy.action import ActionServer, ActionClient
    from payload_interfaces.msg import Nested, Packet
    from payload_interfaces.srv import Exchange
    from payload_interfaces.action import Observe

    def packet(x):
        return Packet(values=[float(x)])

    def read(msg):
        return list(msg.packet.values)

    with peer(INSTALL, PACKAGE, "roles", "pay", isolate_namespace=True) as (node, launch, spin):
        def answer(request, response):
            assert read(request) == [2]
            response.packet = packet(3)
            return response

        def execute(handle):
            assert read(handle.request) == [6]
            handle.succeed()
            return Observe.Result(packet=packet(8))

        channels = {}
        for b in BACKENDS:
            root = "/pay/" + b
            active, output = [], []
            node.create_service(Exchange, root + "/external", answer)
            node.create_subscription(Nested, root + "/output", output.append, 10)
            server = ActionServer(node, Observe, root + "/native", execute,
                                  handle_accepted_callback=active.append)
            channels[b] = (node.create_publisher(Nested, root + "/input", 10),
                           node.create_client(Exchange, root + "/internal"),
                           ActionClient(node, Observe, root + "/local"), active, output, server)
            launch(b)
        for b in reversed(BACKENDS):
            pub, svc, act, active, output, server = channels[b]
            spin(lambda: pub.get_subscription_count() and svc.service_is_ready() and act.server_is_ready())
            pub.publish(Nested(packet=packet(1)))
            spin(lambda: len(output) == 1)
            assert read(output[0]) == [1]
            f = svc.call_async(Exchange.Request(packet=packet(4)))
            spin(f.done)
            assert read(f.result()) == [5]
            spin(lambda: len(active) == 1)
            ready = time.monotonic() + 0.05
            spin(lambda: time.monotonic() >= ready)
            active[0].publish_feedback(Observe.Feedback(packet=packet(7)))
            ready = time.monotonic() + 0.03
            spin(lambda: time.monotonic() >= ready)
            active[0].execute()
            updates = []
            goal = act.send_goal_async(Observe.Goal(packet=packet(9)),
                                       feedback_callback=lambda msg: updates.append(read(msg.feedback)))
            spin(goal.done)
            assert goal.result().accepted
            result = goal.result().get_result_async()
            spin(lambda: bool(updates) and result.done())
            assert updates == [[10]] and result.result().status == 4 and read(result.result().result) == [11]
            pub.publish(Nested(packet=packet(12)))
    print("AV A2R 6 roles each, 12 distinct payloads, owner across wait, retired view rejected")


def lifetime():
    root = Path(os.environ["PAYLOAD_CONTROLS"])
    app = Path(os.environ["PAYLOAD_INSTALL"]) / "share/auto_payloads/auto"
    assert (root / "ports.id").read_text().strip() == hashlib.sha256(
        (app / "endpoints.json").read_bytes()).hexdigest()
    subprocess.run(["sha256sum", "-c", "--quiet", root / "ports.sha256"], cwd=SDK,
                   check=True, timeout=2)
    result = subprocess.run([root / "test-ports", "--exact", "payload_ports::lifetime"],
                            timeout=6, capture_output=True, text=True)
    assert result.returncode == 0, (result.stdout, result.stderr)
    assert "1 passed" in result.stdout and "payload_ports::lifetime ... ok" in result.stdout
    print(result.stdout)

def matrix():
    import resource
    import struct
    from sensor_msgs.msg import Image, PointCloud2, PointField

    samples = [Image(width=n // 2 - 4, height=2, step=n // 2, encoding="mono8",
                     data=bytes(range(256)) * (n // 256))
               for n in (65536, 1048576, 4194304)]
    samples.append(PointCloud2(width=3, height=2, point_step=2, row_step=8, is_bigendian=True,
                               fields=[PointField(name="intensity", offset=0, datatype=4, count=1)],
                               data=struct.pack(">8H", *range(8)), is_dense=True))
    channels = {}
    before = resource.getrusage(resource.RUSAGE_CHILDREN)
    with peer(INSTALL, PACKAGE, "matrix", "pay", isolate_namespace=True, meter=True) as (node, launch, spin):
        for b in BACKENDS:
            root = "/pay/" + b
            out = []
            node.create_subscription(Image, root + "/echo", out.append, 3)
            node.create_subscription(PointCloud2, root + "/echo_clouds", out.append, 3)
            channels[b] = (node.create_publisher(Image, root + "/images", 3),
                           node.create_publisher(PointCloud2, root + "/clouds", 3), out)
            launch(b)
        for b in reversed(BACKENDS):
            image, cloud, out = channels[b]
            spin(lambda: image.get_subscription_count() and cloud.get_subscription_count())
            for i, msg in enumerate(samples):
                start = time.monotonic()
                (image if i < 3 else cloud).publish(msg)
                spin(lambda: len(out) == i + 1)
                elapsed = time.monotonic() - start
                got = out[-1]
                # Check all semantic fields. CDR alignment bytes have no value.
                assert msg == got, (b, i)
                assert bytes(got.data) == bytes(msg.data)
                print(b, len(msg.data), hashlib.sha256(got.data).hexdigest(), round(elapsed * 1000, 3))
            image.publish(samples[0])
    after = resource.getrusage(resource.RUSAGE_CHILDREN)
    print("children CPU ms", round(1000 * (after.ru_utime + after.ru_stime -
                                          before.ru_utime - before.ru_stime), 2),
          "peak RSS KiB", after.ru_maxrss)
