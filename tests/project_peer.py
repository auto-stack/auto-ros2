"""Drive installed applications from a separate rclpy process."""
import contextlib
import hashlib
import json
import os
import re
from pathlib import Path
import signal
import subprocess
import time

import rclpy

BACKENDS = ("av", "a2r")
SDK = Path(__file__).resolve().parents[1]


@contextlib.contextmanager
def peer(prefix, package, app, namespace, *, exit_timeout=2, isolate_namespace=False, meter=False):
    prefix = Path(prefix).resolve(strict=True)
    root = prefix / "share" / package / "auto"
    contract = json.loads((root / "endpoints.json").read_bytes())
    for name, digest in contract["inputs"].items():
        assert hashlib.sha256((SDK / name).read_bytes()).hexdigest() == digest, name
    src = SDK / "fixtures" / package / "src" / (app + ".at")
    assert (root / src.name).read_bytes().endswith(src.read_bytes())
    procs = {}
    rclpy.init(args=[])
    node = rclpy.create_node("native_" + app)

    def launch(b, *topics):
        assert b in BACKENDS and b not in procs
        args = ["ros2", "run", package, f"{app}_{b}", "--ros-args", "-r", f"__node:={app}_{b}"]
        if isolate_namespace:
            args.extend(["-r", f"__ns:=/{namespace}/{b}"])
        for topic in topics:
            args.extend(["-r", f"{topic}:=/{namespace}/{topic}_{b}"])
        env = {k: v for k, v in os.environ.items() if k.startswith(
            ("ROS_", "RMW_", "LD_", "LANG", "HOME", "TMPDIR", "PYTHON", "AMENT_"))}
        env.update(PATH="/opt/ros/humble/bin:/usr/bin:/bin",
                   AMENT_PREFIX_PATH=f"{prefix}:" + env["AMENT_PREFIX_PATH"])
        if meter:
            env['AUTO_ROS_METER'] = '1'
        procs[b] = subprocess.Popen(args, env=env, cwd=prefix, start_new_session=True,
                                    stderr=subprocess.PIPE if meter else None)

    def spin(done, timeout=5):
        end = time.monotonic() + timeout
        while not done():
            for b, p in procs.items():
                assert p.poll() in (None, 0), (b, p.returncode)
            assert time.monotonic() < end, "DDS peer timeout"
            rclpy.spin_once(node, timeout_sec=0.01)

    try:
        yield node, launch, spin
        assert set(procs) == set(BACKENDS)
        spin(lambda: all(p.poll() is not None for p in procs.values()), exit_timeout)
        assert [p.wait() for p in procs.values()] == [0, 0]
        if meter:
            for backend, child in procs.items():
                report = child.stderr.read().decode()
                print(backend, report, flush=True)
                assert re.search(r"host_allocs=[1-9]\d* host_large=0 host_bytes=0", report), report
    finally:
        for p in procs.values():
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait()
        node.destroy_node()
        rclpy.shutdown()
