"""Installed typed Action roles against an independent rclpy peer."""
import hashlib
import json
import os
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
        servers, ids, active, completed, cancelled, rejected = [], set(), {}, set(), set(), set()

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

            servers.append(ActionServer(node, kind, f"/act/{b}/{name}", execute,
                                        goal_callback=goal, handle_accepted_callback=accepted,
                                        cancel_callback=cancel, callback_group=ReentrantCallbackGroup()))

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
        spin(lambda: len(completed) == 12)
        assert len(active) == len(ids) == 12 and len(cancelled) == 4 and len(rejected) == 2
    print("12 unique UUIDs, interleaved prefixes, abort, reject, cancel accepted and denied, late + fresh")
