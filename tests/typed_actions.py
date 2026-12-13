"""Installed typed Action roles against an independent rclpy peer."""
import hashlib
import json
import os
import subprocess
from pathlib import Path
import tempfile
import time

from auto_ros2 import endpoints
from project_peer import BACKENDS, SDK, peer

PACKAGE = "auto_actions"
INSTALL = Path(os.environ["ACTION_INSTALL"])
CONTROLS = Path(os.environ["ACTION_CONTROLS"])


def identity():
    base = INSTALL / "share" / PACKAGE / "auto"
    errors = json.loads((CONTROLS / "errors.json").read_text())
    assert errors.pop("source") == hashlib.sha256((base / "identity.at").read_bytes()).hexdigest()
    assert sorted(errors) == ["feedback", "goal", "result", "segment"]
    for key, output in errors.items():
        assert "source.type-mismatch" in output
        assert "Fib_" in (CONTROLS / (key + ".at")).read_text()
    spec = json.loads((SDK / "fixtures" / PACKAGE / "ros2.bindings.json").read_text())
    with tempfile.TemporaryDirectory() as tmp:
        (Path(tmp) / "package.xml").write_bytes((SDK / "fixtures" / PACKAGE / "package.xml").read_bytes())
        first = spec["interfaces"][0]
        alias = first.pop("as")
        (Path(tmp) / "ros2.bindings.json").write_text(json.dumps(spec))
        lock, records, _ = endpoints.describe(Path(tmp))
        _, auto, _ = endpoints.operations(lock, records)
        assert "type Ros_example_interfaces_action_Fibonacci_GoalHandle " in auto
        first["as"] = alias
        for alias in ("Fib", "Fib_start", "Fib_Right"):
            spec["interfaces"][1]["as"] = alias
            (Path(tmp) / "ros2.bindings.json").write_text(json.dumps(spec))
            try:
                endpoints.selection(Path(tmp))
            except ValueError as e:
                assert "conflicting name" in str(e)
            else:
                raise AssertionError(alias)
    rows = json.loads((base / "endpoints.json").read_bytes())["rows"]
    assert len(rows) == 4 and len({row["identity"] for row in rows}) == 2
    for row in rows:
        expected = "sequence" if row["alias"] == "Fib" else "partial_sequence"
        assert row["parts"]["Feedback"]["fields"][0]["name"] == expected
    with peer(INSTALL, PACKAGE, "identity", "act", exit_timeout=6) as (_, launch, _):
        for backend in BACKENDS:
            launch(backend, "example", "tutorial")
    print("AV A2R dual Fibonacci; 4 wrong segment/package types and 3 aliases rejected")


def client():
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from example_interfaces.action import Fibonacci as Example
    from action_tutorials_interfaces.action import Fibonacci as Tutorial

    with peer(INSTALL, PACKAGE, "client", "act", isolate_namespace=True) as (node, launch, spin):
        servers, ids, active, completed, cancelled, rejected = {}, set(), {}, set(), set(), set()

        def install(b, name, kind):
            def goal(req):
                if req.order == -1:
                    assert b not in rejected
                    rejected.add(b)
                    return GoalResponse.REJECT
                return GoalResponse.ACCEPT

            def accepted(h):
                uid = bytes(h.goal_id.uuid)
                key = b, h.request.order
                assert any(uid) and uid not in ids and key not in active
                ids.add(uid)
                active[key] = h

            def cancel(h):
                k = b, h.request.order
                assert k not in cancelled and active[k] is h
                cancelled.add(k)
                return CancelResponse.ACCEPT if k[1] == 6 else CancelResponse.REJECT

            def execute(h):
                k = b, h.request.order
                assert k not in completed
                completed.add(k)
                if k[1] == 6:
                    assert h.is_cancel_requested
                    h.canceled()
                elif k[1] == 3:
                    h.abort()
                else:
                    h.succeed()
                data = {4: [0, 1, 1, 2, 3], 3: [31]}.get(k[1], [10 * k[1]])
                return kind.Result(sequence=data)

            servers[b, name] = ActionServer(node, kind, f"/act/{b}/{name}", execute,
                                        goal_callback=goal, handle_accepted_callback=accepted,
                                        cancel_callback=cancel, callback_group=ReentrantCallbackGroup())

        def pause():
            until = time.monotonic() + 0.025
            spin(lambda: time.monotonic() >= until)

        for b in BACKENDS:
            install(b, "example", Example)
            install(b, "tutorial", Tutorial)
            launch(b)

        for b in reversed(BACKENDS):
            spin(lambda: (b, 3) in active and (b, 4) in active)
            pause()
            for i in range(2, 6):
                active[b, 4].publish_feedback(Example.Feedback(sequence=[0, 1, 1, 2, 3][:i]))
                if i == 3:
                    active[b, 3].publish_feedback(Example.Feedback(sequence=[33]))
                pause()
            active[b, 3].execute()
            spin(lambda: (b, 3) in completed)
            active[b, 4].execute()
            for order in (7, 6):
                spin(lambda: (b, order) in cancelled)
                pause()
                active[b, order].execute()
            spin(lambda: (b, 8) in active)
            active[b, 77].execute()
            pause()
            active[b, 8].publish_feedback(Tutorial.Feedback(partial_sequence=[81]))
            pause()
            active[b, 8].execute()
            spin(lambda: (b, 55) in active)
            pause()
            servers[b, "tutorial"].destroy()
        spin(lambda: len(completed) == 12)
        assert len(active) == len(ids) == 14 and len(cancelled) == 4 and len(rejected) == 2
    print("14 unique UUIDs, 2 disconnected, interleaved prefixes, abort, reject, cancel accepted and denied, late + fresh")


def server():
    from rclpy.action import ActionClient
    from example_interfaces.action import Fibonacci as Example
    from action_tutorials_interfaces.action import Fibonacci as Tutorial

    with peer(INSTALL, PACKAGE, "server", "act", isolate_namespace=True) as (node, launch, spin):
        clients = {}
        for b in BACKENDS:
            clients[b] = (ActionClient(node, Example, f"/act/{b}/example"),
                          ActionClient(node, Tutorial, f"/act/{b}/tutorial"))
            launch(b)

        def get(f):
            spin(f.done)
            return f.result()

        for b in reversed(BACKENDS):
            a, t = clients[b]
            spin(lambda: a.server_is_ready() and t.server_is_ready())
            updates = []

            def request(x):
                return get(a.send_goal_async(Example.Goal(order=x),
                                             feedback_callback=lambda m: updates.append(
                                                 (bytes(m.goal_id.uuid), list(m.feedback.sequence)))))

            assert not request(-1).accepted
            running = request(4)
            assert running.accepted
            spin(lambda: len(updates) == 1)
            assert not request(5).accepted
            last = running.get_result_async()
            second = get(t.send_goal_async(Tutorial.Goal(order=6),
                         feedback_callback=lambda m: updates.append(
                             (bytes(m.goal_id.uuid), list(m.feedback.partial_sequence)))))
            assert second.accepted
            spin(lambda: len(updates) == 2)
            done = get(last)
            assert done.status == 4 and list(done.result.sequence) == [0, 40]
            stop = second.get_result_async()
            ack = get(second.cancel_goal_async())
            assert ack.return_code == 0
            assert [bytes(i.goal_id.uuid) for i in ack.goals_canceling] == [bytes(second.goal_id.uuid)]
            third = request(9)
            assert third.accepted
            fail = get(third.get_result_async())
            cancelled = get(stop)
            assert fail.status == 6 and list(fail.result.sequence) == [0, 90]
            assert cancelled.status == 5 and list(cancelled.result.sequence) == [0, 60]
            assert not request(-2).accepted
            assert updates == [(bytes(running.goal_id.uuid), [0, 4]), (bytes(second.goal_id.uuid), [0, 6])]
            a.destroy()
            t.destroy()
    print("AV A2R policy rejection, busy, 4/5/6 once, feedback UUIDs, stale rights")


def isolation():
    root = Path(os.environ["ACTION_CONTROLS"])
    app = Path(os.environ["ACTION_INSTALL"]) / "share/auto_actions/auto"
    assert (root / "ports.id").read_text().strip() == hashlib.sha256(
        (app / "endpoints.json").read_bytes()).hexdigest()
    subprocess.run(["sha256sum", "-c", "--quiet", root / "ports.sha256"], cwd=SDK,
                   check=True, timeout=2)
    result = subprocess.run([root / "test-ports", "--exact", "action_ports::isolation"],
                            timeout=6, capture_output=True, text=True)
    assert result.returncode == 0, (result.stdout, result.stderr)
    assert "1 passed" in result.stdout and "action_ports::isolation ... ok" in result.stdout
    print(result.stdout)
