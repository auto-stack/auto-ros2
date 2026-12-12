"""Native service clients and servers independent of generated adapters."""
import os
from pathlib import Path
import select
import subprocess
import time

import rclpy
from example_interfaces.srv import AddTwoInts as Add

SDK = Path(__file__).resolve().parents[1]


def capacity():
    controls = Path(os.environ["SERVICE_CONTROLS"])
    subprocess.run(["sha256sum", "-c", "--quiet", controls / "capacity.sha256"],
                   check=True, cwd=SDK, timeout=2)
    rclpy.init()
    node = rclpy.create_node("observer", namespace="/limit")
    client = node.create_client(Add, "add")
    p = subprocess.Popen([controls / "capacity"], stdin=subprocess.PIPE,
                         stdout=subprocess.PIPE, bufsize=0)

    def line(prefix):
        assert select.select([p.stdout], [], [], 2)[0], prefix
        actual = p.stdout.readline().decode().strip()
        assert actual.startswith(prefix), (prefix, actual)
        print(actual)

    def until(predicate):
        end = time.monotonic() + 1
        while not predicate():
            assert time.monotonic() < end
            rclpy.spin_once(node, timeout_sec=0.005)

    try:
        for mode in ("full", "abandon", "restart"):
            line(f"ready {mode}")
            until(client.service_is_ready)
            n = 4 if mode == "full" else 1
            waiting = [client.call_async(Add.Request(a=41 + i, b=1)) for i in range(n)]
            line(f"processing {n}")
            if mode == "full":
                waiting.append(client.call_async(Add.Request(a=999, b=2)))
            line(f"drained {len(waiting)}")
            if mode == "restart":
                until(waiting[0].done)
                assert waiting[0].result().sum == 42
            else:
                until(lambda: not client.service_is_ready())
                end = time.monotonic() + 0.12
                while time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=0.01)
                assert not any(f.done() for f in waiting)
                for f in waiting:
                    client.remove_pending_request(f)
            p.stdin.write(b"\n")
            line(f"closed {mode} ")
            until(lambda: not client.service_is_ready())
            p.stdin.write(b"\n")
        assert p.wait(timeout=1) == 0
    finally:
        if p.poll() is None:
            p.kill()
        p.wait(timeout=1)
        p.stdin.close()
        p.stdout.close()
        node.destroy_node()
        rclpy.shutdown()
