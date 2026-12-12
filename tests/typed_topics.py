"""Real relocated executables, independent DDS peer and strict child outcomes."""
import contextlib
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import time

import rclpy
from std_msgs.msg import String

BACKENDS = ("av", "a2r")
MAX = "x" * 65536
REL = "share/auto_minimal/auto"


@contextlib.contextmanager
def peer():
    with tempfile.TemporaryDirectory(dir=os.environ["TMPDIR"]) as tmp:
        prefix = Path(tmp) / "moved"
        shutil.copytree(os.environ["TOPIC_INSTALL"], prefix)
        root = prefix / REL
        contract = json.loads((root / "endpoints.json").read_bytes())
        assert [(r["type"], r["role"]) for r in contract["rows"]] == [
            ("std_msgs/msg/String", "publisher"), ("std_msgs/msg/String", "subscription")]
        assert "lab_interfaces" not in contract["native"]["rust"]
        procs = []
        rclpy.init(args=[])
        node = rclpy.create_node("native_text")

        def launch(app, backend, *topics):
            args = ["ros2", "run", "auto_minimal", f"{app}_{backend}", "--ros-args",
                    "-r", f"__node:={app}_{backend}"]
            for topic in topics:
                args.extend(["-r", f"{topic}:=/typed/{topic}_{backend}"])
            env = {k: v for k, v in os.environ.items()
                   if k.startswith(("ROS_", "RMW_", "LANG", "LD_", "HOME", "TMPDIR"))}
            env.update(PATH="/opt/ros/humble/bin:/usr/bin:/bin",
                       AMENT_PREFIX_PATH=f"{prefix}:/opt/ros/humble",
                       PYTHONNOUSERSITE="1", PYTHONDONTWRITEBYTECODE="1",
                       PYTHONPATH=os.pathsep.join(p for p in os.environ["PYTHONPATH"].split(":")
                                                  if p.startswith("/opt/ros/humble/")))
            procs.append(subprocess.Popen(args, env=env, cwd=prefix, start_new_session=True))

        def spin(done, seconds=5):
            end = time.monotonic() + seconds
            while not done():
                for p in procs:
                    assert p.poll() in (None, 0), (p.args, p.returncode)
                assert time.monotonic() < end, "DDS peer timeout"
                rclpy.spin_once(node, timeout_sec=0.01)

        try:
            yield root, node, launch, spin
            assert len(procs) == 2
            spin(lambda: all(p.poll() is not None for p in procs), 2)
            assert [p.wait() for p in procs] == [0, 0]
        finally:
            for p in procs:
                if p.poll() is None:
                    os.killpg(p.pid, signal.SIGKILL)
                    p.wait()
            node.destroy_node()
            rclpy.shutdown()


def publish():
    values = {b: [] for b in BACKENDS}
    with peer() as (root, node, launch, spin):
        controls = json.loads((Path(os.environ["TOPIC_CONTROLS"]) / "errors.json").read_bytes())
        assert controls["source"] == hashlib.sha256((root / "send.at").read_bytes()).hexdigest()
        for label in ("role", "package"):
            assert "source.type-mismatch" in controls[label]
        for b in BACKENDS:
            node.create_subscription(String, f"/typed/out_{b}",
                                     lambda msg, k=b: values[k].append(msg.data), 10)
            launch("send", b, "out")
        spin(lambda: all(len(v) >= 4 for v in values.values()))
    for v in values.values():
        assert v == ["", "新消息", MAX, "done"], [len(s) for s in v]
    print("AV A2R sent bytes=[0,9,65536,4] rejected=NUL,65537,forged,package,role")
