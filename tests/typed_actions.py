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
