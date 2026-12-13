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

def server():
    import hashlib
    import json
    from project_peer import BACKENDS, peer
    from record_interfaces.srv import Describe
    from record_interfaces.msg import Row
    from std_srvs.srv import Empty

    controls = Path(os.environ["SERVICE_CONTROLS"])
    source = Path(os.environ["SERVICE_INSTALL"]) / "share/auto_services/auto/server.at"
    errors = json.loads((controls / "errors.json").read_text())
    assert hashlib.sha256(source.read_bytes()).hexdigest() == errors.pop("source")
    assert set(errors) == {"segment", "service"}
    assert all("source.type-mismatch" in reason for reason in errors.values())
    with peer(os.environ["SERVICE_INSTALL"], "auto_services", "server", "svc") as (node, launch, spin):
        for b in BACKENDS:
            launch(b, "calculate", "ping", "describe", "other")
        for name, kind, samples in [
            ("calculate", Add, [Add.Request(a=a, b=b)
                               for a, b in [(41, 1), (-17, 5), (4294967295, 1)]]),
            ("ping", Empty, [Empty.Request()]),
            ("describe", Describe, [Describe.Request(label="原生", row=Row(cells=[0, -1, 42]))]),
        ]:
            clients = [node.create_client(kind, f"/svc/{name}_{b}") for b in BACKENDS]
            spin(lambda: all(c.service_is_ready() for c in clients))
            for request in samples:
                jobs = [c.call_async(request) for c in clients]
                spin(lambda: all(job.done() for job in jobs))
                for job in jobs:
                    response = job.result()
                    assert type(response) is kind.Response
                    if kind is Add:
                        assert response.sum == request.a + request.b
                    if kind is Describe:
                        assert (response.text, list(response.echoed.cells)) == ("原生!", [0, -1, 42])
        print("AV A2R sum=42,-12,4294967296 Empty=1 Describe=1")

def isolation():
    import hashlib
    root = Path(os.environ["SERVICE_CONTROLS"])
    app = Path(os.environ["SERVICE_INSTALL"]) / "share/auto_services/auto"
    assert (root / "ports.id").read_text().strip() == hashlib.sha256(
        (app / "endpoints.json").read_bytes()).hexdigest()
    subprocess.run(["sha256sum", "-c", "--quiet", root / "ports.sha256"], cwd=SDK,
                   check=True, timeout=2)
    result = subprocess.run([root / "test-ports", "--exact", "service_ports::isolation"],
                            timeout=6, check=True, capture_output=True, text=True)
    assert "1 passed" in result.stdout and "service_ports::isolation ... ok" in result.stdout
    print(result.stdout)
