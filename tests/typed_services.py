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

def client():
    from project_peer import BACKENDS, peer
    with peer(os.environ["SERVICE_INSTALL"], "auto_services", "client", "svc") as (_, launch, spin):
        # Keep this native node outside spin so we can use the real headers
        # and choose a response order independently of arrival.
        server = rclpy.create_node("disordered")
        groups = {b: [] for b in BACKENDS}
        endpoints = {b: server.create_service(Add, f"/svc/add_{b}", lambda req, res: res)
                     for b in BACKENDS}

        def collect():
            for b, srv in endpoints.items():
                with srv.handle:
                    pair = srv.handle.service_take_request(Add.Request)
                if not pair or not pair[0]:
                    continue
                group = groups[b]
                group.append(pair)
                if len(group) == 4:
                    assert sorted((q.a, q.b) for q, _ in group) == [
                        (-17, 5), (41, 1), (41, 1), (4294967295, 1)]
                    for q, header in reversed(group):
                        srv.send_response(Add.Response(sum=q.a + q.b), header)
                if len(group) == 6:
                    assert [(q.a, q.b) for q, _ in group[4:]] == [(77, 1), (81, 3)]
                    for q, header in group[4:]:
                        srv.send_response(Add.Response(sum=q.a + q.b), header)
                assert len(group) <= 6
            return all(len(g) == 6 for g in groups.values())

        try:
            for b in BACKENDS:
                launch(b, "add")
            spin(collect)
            end = time.monotonic() + 0.1
            while time.monotonic() < end:
                assert collect()
                time.sleep(0.002)
            print("AV A2R 6 calls each, reverse four, late before fresh, no retry")
        finally:
            server.destroy_node()
