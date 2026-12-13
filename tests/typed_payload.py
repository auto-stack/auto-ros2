"""Independent typed payload checks on a prepared local installation."""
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
